"""Validate intent, same-run inventory, AMCL and complete Nav2 route costs."""
from dataclasses import asdict
import hashlib
import json
from math import atan2, cos, dist, isfinite, sin
import os
from pathlib import Path
import re
import socket
from time import monotonic, time
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile

from runtime09 import PROJECT, W260
from console import Console
from motion import Run
from planning import NoPath, PlanningError, Pose, order_stations
from task_handoff import normalize_instruction, resolve_live_task
from w266_map_contract import MapInfo, compute_map_id, validate_goal

CHECKS = {"occupancy", "identity", "anomaly"}


def digest(value):
    wire = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(wire.encode()).hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def current(console, run):
    live = console.state("auto")
    active, inventory = live["run"], live.get("inventory") or {}
    if not (active.get("id") == inventory.get("run_id") == run.name and active.get("active")
            and active.get("phase") == "HOLDING" and inventory.get("scenario") == "SCN-A"):
        raise PlanningError("等待当前正式巡检运行回到 HOME，并生成同次运行的库存。")
    if (run / "control/stop_state.json").exists():
        raise PlanningError("当前运行已锁存 STOP。")
    rows = inventory.get("slots")
    if not isinstance(rows, list) or not rows:
        raise PlanningError("实时库存尚未可用。")
    observable = [{key: row.get(key) for key in ("slot_id", "state", "object_id", "sku_id", "unknown_reason")}
                  for row in rows]
    inventory_version = "sha256:" + digest(sorted(observable, key=lambda row: row["slot_id"]))
    latest_pose = W260 / "runs" / run.name / "amcl_path.jsonl"
    if not latest_pose.is_file() or time() - latest_pose.stat().st_mtime > 4:
        raise PlanningError("AMCL 位姿已过期。")
    return live, inventory_version, Pose.read((live.get("robot") or {}).get("map"))


def model_candidate(instruction):
    try:
        with socket.socket(socket.AF_UNIX) as conn:
            conn.settimeout(17)
            conn.connect(str(Path(os.environ["W09_SOCKET_DIR"]) / "model.sock"))
            conn.sendall(json.dumps({"instruction": instruction}, ensure_ascii=False).encode() + b"\n")
            with conn.makefile("rb") as reader:
                result = json.loads(reader.readline(16384))
        return result.get("candidate") if result.get("ok") else None
    except (OSError, ValueError, TypeError):
        return None


def validate_intent(candidate):
    expected = {"task_type", "targets", "return_home", "require_confirmation", "order"}
    if not isinstance(candidate, dict) or set(candidate) - expected - {"checks"}:
        raise PlanningError("模型输出字段超出任务协议。")
    checks = candidate.get("checks", sorted(CHECKS))
    if (not isinstance(checks, list) or not checks or any(type(x) is not str or x not in CHECKS for x in checks)
            or len(set(checks)) != len(checks)):
        raise PlanningError("检查项目不完整或无效。")
    return {k: v for k, v in candidate.items() if k != "checks"}, checks


def resolve_intent(console, live, run, instruction, use_model, selection):
    if not isinstance(instruction, str) or not 1 <= len(instruction.strip()) <= 200:
        raise PlanningError("请输入 1 到 200 字的巡检任务。")
    normalized = re.sub(r"完成后回到", "返回", normalize_instruction(instruction), flags=re.I)
    candidate = model_candidate(instruction) if use_model else None
    # W2.60 inventory uses uppercase states at its HTTP boundary.
    inventory = {**live["inventory"], "slots": [{**row, "state": str(row.get("state", "")).lower()}
                                              for row in live["inventory"]["slots"]]}
    live_for_resolver = {**live, "inventory": inventory}
    parser = "MODEL" if candidate is not None else "RULES"
    if candidate is not None:
        try:
            task, checks = validate_intent(candidate)
            resolved = resolve_live_task(console.warehouse, task, live_for_resolver, Run(8808, run.name))
        except (PlanningError, RuntimeError, ValueError):
            candidate = None
            parser = "RULES"
    if candidate is None:
        terms = re.sub(r"(?:检查|核查|核验)(?:库存|异常|占用|身份|SKU)(?:状态)?", "", normalized, flags=re.I)
        task = console.warehouse.interpret(terms)
        checks = sorted(CHECKS)
        resolved = resolve_live_task(console.warehouse, task, live_for_resolver, Run(8808, run.name))
    if task["return_home"] is not True:
        raise PlanningError("请明确同意完成后返回 HOME，再生成可执行的完整路线。")
    catalog = {row["slot_id"]: row for row in resolved["slots"]}
    if selection is not None:
        if (not isinstance(selection, list) or not selection or any(type(s) is not str or s not in catalog for s in selection)
                or len(set(selection)) != len(selection)):
            raise PlanningError("所选货位超出已验证的任务目标。")
        resolved["slots"] = [catalog[name] for name in selection]
        accepted_stations = {row["station"] for row in resolved["slots"]}
        resolved["stations"] = [name for name in resolved["stations"] if name in accepted_stations]
    return resolved, checks, parser, list(catalog)


class NavSnapshot:
    """Actual map and planner on the isolated process graph."""
    def __enter__(self):
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("w26709_mission_planner", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.grids = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, "/map", self.grids.append, qos)
        self.client = ActionClient(self.node, ComputePathToPose, "/compute_path_to_pose")
        try:
            until = monotonic() + 7
            while not self.grids and monotonic() < until:
                self.executor.spin_once(timeout_sec=.15)
            if (not self.grids or self.grids[-1].header.frame_id != "map"
                    or [x.node_name for x in self.node.get_publishers_info_by_topic("/map")] != ["map_server"]):
                raise PlanningError("当前正式地图未就绪。")
            self.grid = self.grids[-1]
            info = self.grid.info
            origin = info.origin
            q = origin.orientation
            self.info = MapInfo(info.width, info.height, info.resolution, origin.position.x, origin.position.y,
                                atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))
            self.version = compute_map_id(self.info, self.grid.data)
            return self
        except Exception:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, *_exc):
        self.executor.shutdown()
        self.client.destroy()
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)

    def result(self, future, timeout=5):
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        if not future.done():
            raise PlanningError("Nav2 路径计算超时。")
        return future.result()

    @staticmethod
    def stamped(pose):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y = pose.xy()
        msg.pose.orientation.z, msg.pose.orientation.w = sin(pose.yaw / 2), cos(pose.yaw / 2)
        return msg

    def leg(self, source, target):
        if not self.client.wait_for_server(timeout_sec=2):
            raise PlanningError("Nav2 规划 Action 不可用。")
        goal = ComputePathToPose.Goal(start=self.stamped(source), goal=self.stamped(target),
                                     planner_id="GridBased", use_start=True)
        handle = self.result(self.client.send_goal_async(goal))
        if not handle.accepted:
            raise NoPath("Nav2 拒绝这一段路径。")
        result = self.result(handle.get_result_async())
        path = result.result.path
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if (result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code or path.header.frame_id != "map"
                or not points or len(points) > 5000 or not all(isfinite(x) for pt in points for x in pt)
                or dist(points[0], source.xy()) > .25 or dist(points[-1], target.xy()) > .25):
            raise NoPath("该段 Nav2 路线不可达。")
        return points


def plan(console, run, body):
    live, stock, start = current(console, run)
    text = body.get("instruction")
    resolved, checks, parser, catalog = resolve_intent(
        console, live, run, text, body.get("parser", "MODEL") != "RULES", body.get("slots")
    )
    route = console.warehouse.route
    rows = {s["name"]: s for s in route["stations"]}
    home_row = route["home"]
    home = Pose(*home_row["map"], home_row["yaw"])
    stations = {name: Pose(*rows[name]["map"], rows[name]["yaw"]) for name in resolved["stations"]}
    with NavSnapshot() as planner:
        for target in (*stations.values(), home):
            validated = validate_goal(planner.info, planner.grid.data, target.x, target.y, target.yaw,
                                      current_map_id=planner.version)
            if not validated.ok:
                raise PlanningError("观察位或 HOME 不满足当前地图净空。")
        poses = {**stations, "HOME": home}
        cache = {}
        def compute(origin, goals):
            key = (origin, goals[0])
            if key not in cache:
                cache[key] = planner.leg(origin, goals[0])
            return cache[key]
        order, length_m = order_stations(start, stations, home, compute, resolved["task"].get("order", "shortest"))
        legs = []
        for first, second in zip(["START", *order], order):
            origin = start if first == "START" else poses[first]
            legs.append({"from": first, "to": second, "points": compute(origin, [poses[second]])})
        map_version = planner.version
        raster = {"origin": list(planner.info.origin), "width": planner.info.width, "height": planner.info.height,
                  "resolution": planner.info.resolution}
    _, latest_stock, latest_pose = current(console, run)
    if latest_stock != stock or dist(latest_pose.xy(), start.xy()) > .15:
        raise PlanningError("规划期间库存或机器人位置改变，请重新规划。")
    mission_id, confirmation_id = uuid4().hex, uuid4().hex
    data = {"mission_id": mission_id, "run_id": run.name,
            "area": sorted({s["slot_id"][0] for s in resolved["slots"]}),
            "target_slots": resolved["slots"], "target_observation_poses": [rows[x] for x in order if x != "HOME"],
            "inspection_requirements": checks, "route": {"order": order, "legs": legs, "length_m": length_m},
            "home_pose": asdict(home), "start_pose": asdict(start), "map": raster,
            "map_version": map_version, "inventory_version": stock, "confirmation_id": confirmation_id}
    ticket = {**data, "plan_hash": digest(data), "resolved": resolved, "parser": parser, "instruction": text,
              "slot_options": catalog, "status": "PREVIEW", "source": "LIVE",
              "expires_monotonic": monotonic() + 420}
    return ticket
