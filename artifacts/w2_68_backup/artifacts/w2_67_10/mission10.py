"""Keep mission revisions and checkpoints around the original W2.60 executor."""
from datetime import datetime, timezone
import json
from math import dist
import os
from pathlib import Path
import signal
import subprocess
import sys
from threading import Thread
from time import monotonic, sleep

from runtime10 import CLOSEOUT, DATA, MISSIONS, W257, W260
from mission09 import BINDING, Missions as PreviousMissions, motion, stop_formal, write_record
from planner10 import Catalog, NavSnapshot, build, current, legal, plan_hash, read
from planning import NoPath, PlanningError, Pose, length
from w266_map_contract import MapInfo, compute_map_id

from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile


FINAL = {"COMPLETED", "FAILED", "STOPPED", "REPLAN_REQUIRED"}


class MissionService(PreviousMissions):
    def __init__(self, run):
        super().__init__(run)
        self.root = MISSIONS
        self.closing = False

    def historical(self):
        result = []
        for f in sorted(self.root.glob("*/outcome.json"), key=lambda p: p.stat().st_mtime, reverse=True)[:60]:
            item = read(f.parent / "mission.json", {})
            if item.get("status") in FINAL:
                result.append({**{k: item[k] for k in ("mission_id", "run_id", "instruction", "status")}, "source": "ARCHIVE"})
        return result[:30]

    def status(self, mid=None):
        if mid:
            ticket = self.ticket(mid)
            saved = read(ticket / "mission.json")
            if saved["run_id"] != self.run.name:
                state = self.public(saved)
                state.update(source="ARCHIVE", result=read(ticket / "outcome.json"),
                             progress=read(ticket / "results/manager/mission_state.json"))
                if saved["status"] == "PREVIEW":
                    state["status"] = "STALE"
                return state
        state = super().status(mid)
        if mid is None:
            state["can_plan"] = state["can_plan"] and not self.active and not self.closing
            state["active_mission_id"] = self.active
        if mid and state["status"] in FINAL:
            state["source"] = "ARCHIVE"
        if mid:
            ticket = self.ticket(mid)
            state["revision_request"] = read(ticket / "revision-request.json")
            state["stop_request"] = read(self.run / "control/stop_progress.json") if state["run_id"] == self.run.name else None
        return state

    def prepare(self, body):
        with self.lock:
            if self.active or self.closing:
                raise PlanningError("先暂停并确认停稳，再生成新任务。")
            if body.get("parser", "RULES") not in {"RULES", "MODEL"}:
                raise PlanningError("任务解析模式无效。")
            parent = None
            if body.get("parent_mission_id"):
                path = self.ticket(body["parent_mission_id"])
                prior = read(path / "mission.json")
                outcome = read(path / "outcome.json")
                if not outcome or prior["status"] not in {"REPLAN_REQUIRED", "FAILED"}:
                    raise PlanningError("只有已停稳且待调整的任务才能续跑。")
                if prior["run_id"] != self.run.name:
                    raise PlanningError("当前运行已改变，请创建新任务。")
                if (path / "superseded.json").exists():
                    raise PlanningError("已确认更新版本，请在更新版本继续。")
                parent = prior, outcome
            elif body.get("defer"):
                raise PlanningError("仅续跑可延期上版目标。")
            item = build(self.console, self.run, body, parent)
            ticket = self.root / item["mission_id"]
            ticket.mkdir(parents=True)
            write_record(ticket / "mission.json", item)
            return self.public(item)

    def confirm(self, body, requester):
        with self.lock:
            ticket = self.ticket(body.get("mission_id"))
            item = read(ticket / "mission.json")
            if self.active or self.closing:
                raise PlanningError("运行正在执行或收栈，暂不能开始。")
            if item["status"] != "PREVIEW" or (ticket / "confirmed.json").exists():
                raise PlanningError("确认已使用。")
            if set(body) != {*BINDING, "confirmed"} or body["confirmed"] is not True:
                raise PlanningError("必须明确确认完整的当前路线。")
            if item["run_id"] != self.run.name or any(body[k] != item[k] for k in BINDING):
                raise PlanningError("确认与当前任务、运行或版本不一致。")
            if item["expires_monotonic"] <= monotonic() or plan_hash(item) != item["plan_hash"]:
                raise PlanningError("规划已失效，请重新计算。")
            if Catalog(self.run).version != item["catalog_version"]:
                raise PlanningError("观察位登记改变，请重新规划。")
            parent = self.ticket(item["parent_mission_id"]) if item["parent_mission_id"] else None
            if parent is not None and (parent / "superseded.json").exists():
                raise PlanningError("有更新版本已经确认。")
            _, _, _, version, position = current(self.console, self.run)
            if version != item["inventory_version"] or dist(position.xy(), Pose.read(item["start_pose"]).xy()) > .15:
                raise PlanningError("库存或起点变化，请重新规划。")
            # Check path availability again against the costmap before acquiring a lease.
            with NavSnapshot() as nav:
                if nav.version != item["map_version"]:
                    raise PlanningError("地图版本改变，请重新规划。")
                poses = {"START": position, "HOME": Pose.read(item["home_pose"])}
                poses.update({row["name"]: Catalog.pose(row) for row in item["target_observation_poses"]})
                try:
                    for leg in item["route"]["legs"]:
                        a, b = poses[leg["from"]], poses[leg["to"]]
                        if not legal(nav, b):
                            raise NoPath("规划目标净空改变。")
                        new_cost = length(nav.leg(a, b))
                        if abs(new_cost - leg["length_m"]) > max(.45, leg["length_m"] * .25):
                            raise NoPath("路段成本明显变化。")
                except NoPath as error:
                    raise PlanningError("Nav2 路径已变化，请重新规划并确认。") from error
            if current(self.console, self.run)[3] != version or not self.restful():
                raise PlanningError("版本或运动控制权已变，请重新检查。")
            with (ticket / "confirmed.json").open("x", encoding="utf-8") as receipt:
                json.dump({**body, "operator_surface": requester, "monotonic": monotonic(),
                           "utc": datetime.now(timezone.utc).isoformat()}, receipt)
                receipt.flush()
                os.fsync(receipt.fileno())
            if parent:
                write_record(parent / "superseded.json", {"mission_id": ticket.name, "monotonic": monotonic()})
            self.active = ticket.name
            item["status"] = "EXECUTING"
            write_record(ticket / "mission.json", item)
            Thread(target=self.execute, args=(ticket, item), daemon=True).start()
            return self.public(item)

    def restful(self):
        try:
            owner = motion(self.run, {"op": "state", "run_id": self.run.name})
        except (OSError, ValueError):
            return False
        return owner.get("ready") and owner.get("restful") and not owner.get("owner")

    def request_revision(self, ticket, reason, **info):
        with self.lock:
            flag = ticket / "revision-request.json"
            if not flag.exists():
                write_record(flag, {"reason": reason, "monotonic": monotonic(), **info})
            (ticket / "pause").touch()

    def control(self, operation, body):
        if operation != "revise":
            if operation == "resume" and (self.ticket(body.get("mission_id")) / "revision-request.json").exists():
                raise PlanningError("当前路线待重规划，需确认新路线。")
            return super().control(operation, body)
        with self.lock:
            ticket = self.ticket(body.get("mission_id"))
            if body.get("run_id") != self.run.name or self.active != ticket.name:
                raise PlanningError("请求不属于当前执行中的任务。")
            self.request_revision(ticket, "operator_edit")
            return {"ok": True, "operation": "revise", "run_id": self.run.name}

    def execute(self, ticket, item):
        catalog = Catalog(self.run)
        planned = set(item["selected_targets"])
        outcome = {"source": "ARCHIVE", "mission_id": ticket.name, "run_id": self.run.name,
                   "map_version": item["map_version"], "target_slot_results": [], "failed_targets": [],
                   "completed_targets": list(item["completed_targets"])}
        try:
            route = {**catalog.route, "stations": [{**row, "slots": sorted(planned & set(row["slots"]))}
                                                  for row in item["target_observation_poses"]]}
            write_record(ticket / "route.json", route)
            env = {**os.environ, "CLOSEOUT_FORMAL_RUN": str(self.run), "W266_RUN_TOKEN": self.run.name,
                   "W260_RUN_TOKEN": self.run.name, "CLOSEOUT_MOTION_MODE": "AI_MISSION"}
            command = [sys.executable, "-B", str(CLOSEOUT / "formal_patrol.py"),
                       "--route", str(ticket / "route.json"), "--out", str(ticket / "results"),
                       "--policy", str(W260 / "config/w260_manager.yaml"),
                       "--pause-flag", str(ticket / "pause"), "--stop-flag", str(ticket / "retire")]
            with (ticket / "executor.log").open("ab") as log:
                code = self.run_worker(ticket, item, command, env, log)
            outcome["executor_exit"] = code
            summary = read(ticket / "results/patrol/summary.json", {})
            outcome["w260"] = summary
            latch = self.run / "control/stop_state.json"
            if latch.is_file():
                outcome["stop"] = self.stop_evidence(latch)
            result = self.capture(ticket, planned)
            outcome.update(result)
            stations = summary.get("manager") or {}
            done = set(stations.get("completed", []))
            observed = {row["slot_id"] for row in outcome["target_slot_results"] if row["state"] != "UNKNOWN"}
            archive_done = {s for s in planned & observed if catalog.slots[s] in done}
            outcome["completed_targets"] = sorted(archive_done | set(item["completed_targets"]))
            failed_stations = set(stations.get("failed", []))
            outcome["failed_targets"] = sorted({s for s in planned if catalog.slots[s] in failed_stations}
                                                | (planned - archive_done if summary.get("state") == "COMPLETED" else set()))
            revision = read(ticket / "revision-request.json")
            stop = outcome.get("stop")
            if stop:
                item["status"] = "STOPPED" if stop["phase"] == "STOPPED_SETTLED" else "FAILED"
            elif revision or summary.get("state") in {"INCOMPLETE", "ABORTED_SAFE_HOME"}:
                retired = read(ticket / "worker-termination.json", {})
                outcome["revision_reason"] = revision or {"reason": "station_unreachable_or_observation_failed"}
                safe_pause = retired.get("reason") == "settled_revision" and self.restful()
                item["status"] = "REPLAN_REQUIRED" if safe_pause or stations.get("safe_home") else "FAILED"
            elif code == 0 and summary.get("state") == "COMPLETED" and stations.get("safe_home") and archive_done == planned:
                item["status"] = "COMPLETED"
            else:
                item["status"] = "FAILED"
        except Exception as error:
            item["status"] = "FAILED"
            outcome["processing_error"] = type(error).__name__
            with (ticket / "executor.log").open("a", encoding="utf-8") as log:
                log.write(f"\nmission finalization: {error}\n")
        finally:
            outcome["status"] = item["status"]
            outcome["finished_monotonic"] = monotonic()
            write_record(ticket / "outcome.json", outcome)
            with self.lock:
                write_record(ticket / "mission.json", item)
                self.active = None

    def run_worker(self, ticket, item, command, env, log):
        progress_path = ticket / "results/manager/mission_state.json"
        done = ticket / "results/patrol/DONE"
        proof = self.run / "control/cancel_result.json"
        latch = self.run / "control/stop_state.json"
        deadline = monotonic() + 720
        with ExecutionWatch(self, ticket, item) as watch:
            child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
            retired = None
            brake_since = None
            stop_sent = False
            try:
                while child.poll() is None:
                    if latch.exists() and (proof.exists()
                                           or monotonic() - read(latch)["request_monotonic"] >= 35):
                        (ticket / "retire").touch()
                        retired = "formal_stop_result"
                        break
                    if done.exists():
                        retired = "w260_done"
                        break
                    progress = read(progress_path, {})
                    if not latch.exists() and (ticket / "revision-request.json").exists():
                        if progress.get("phase") == "PAUSED" and self.restful():
                            (ticket / "retire").touch()
                            retired = "settled_revision"
                            break
                    if monotonic() >= deadline:
                        self.request_revision(ticket, "execution_time_limit")
                    if not stop_sent and not latch.exists() and watch.checked_motion:
                        state = watch.checked_motion
                        if state.get("state") == "STOPPING":
                            brake_since = brake_since or monotonic()
                        else:
                            brake_since = None
                    if (monotonic() >= deadline + 30 or self.closing
                            or brake_since is not None and monotonic() - brake_since >= 6):
                        if not stop_sent and not latch.exists():
                            watch.event("escalate_to_formal_stop", reason="arbiter_brake_or_runtime_deadline")
                            Thread(target=stop_formal, args=(self.run,), daemon=True).start()
                            stop_sent = True
                    watch.poll(progress)
                if retired == "w260_done" and child.poll() is None:
                    child.send_signal(signal.SIGINT)
                elif retired and child.poll() is None:
                    try:
                        child.wait(timeout=7)
                    except subprocess.TimeoutExpired:
                        child.send_signal(signal.SIGINT)
                code = child.wait(timeout=28)
                write_record(ticket / "worker-termination.json", {"pid": child.pid, "reason": retired or "process_exit",
                             "exit_code": code, "monotonic": monotonic()})
                return code
            finally:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    child.wait(timeout=35)

    def capture(self, ticket, selected):
        events = ticket / "results/patrol/events.jsonl"
        if not events.exists():
            return {}
        windows = [{k: row[k] for k in ("station", "t0", "t1", "frames")}
                   for line in events.read_text().splitlines() if (row := json.loads(line)).get("event") == "observation window"
                   and row.get("ok") is True]
        if not windows:
            return {}
        source = DATA / self.run.name
        output = ticket / "vision-records.jsonl"
        saved = 0
        with (source / "vision/records.jsonl").open(encoding="utf-8") as camera, output.open("w", encoding="utf-8") as out:
            for line in camera:
                if not line.endswith("\n"):
                    break
                stamp = json.loads(line).get("sim_stamp")
                if isinstance(stamp, (float, int)) and any(row["t0"] <= stamp <= row["t1"] for row in windows):
                    out.write(line)
                    saved += 1
        inventory = ticket / "inventory.json"
        result = {"observation_windows": windows, "vision_frames": saved}
        if not saved:
            return result
        scenario = (source / "scenario.txt").read_text().strip()
        with (ticket / "inventory.log").open("ab") as log:
            code = subprocess.run([sys.executable, "-B", str(W257 / "src/w257_inventory.py"), "--records",
                                   str(output), "--out", str(inventory), "--scenario", scenario],
                                  stdout=log, stderr=subprocess.STDOUT, timeout=75).returncode
        result["inventory_exit"] = code
        if code == 0:
            inventory = read(inventory)
            result["target_slot_results"] = [row for row in inventory["slots"] if row["slot_id"] in selected]
            result["anomalies"] = inventory.get("anomalies", [])
        return result


class ExecutionWatch(NavSnapshot):
    """Observe live map, Nav2 path publications and blocked station endpoints."""
    require_path_server = False

    def __init__(self, service, ticket, item):
        self.service, self.ticket, self.item = service, ticket, item
        self.start = monotonic()
        self.check_at = 0
        self.stock_version = item["inventory_version"]
        self.checked_motion = None
        self.data_stale_at = None
        self.current_goal = None
        self.blocked = None
        self.costmap = None
        self.path = None
        self.last_path = None
        self.map_seen = None
        self.stations = {r["name"]: Catalog.pose(r) for r in item["target_observation_poses"]}
        self.stations["HOME"] = Pose.read(item["home_pose"])

    def __enter__(self):
        super().__enter__()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_costmap, qos)
        self.node.create_subscription(RosPath, "/plan", self.on_path, 10)
        return self

    def event(self, name, **fields):
        with (self.ticket / "adaptive.jsonl").open("a", encoding="utf-8") as log:
            log.write(json.dumps({"event": name, "monotonic": monotonic(), **fields}, ensure_ascii=False) + "\n")

    @staticmethod
    def info_for(grid):
        a = grid.info
        from math import atan2
        q = a.origin.orientation
        return MapInfo(a.width, a.height, a.resolution, a.origin.position.x, a.origin.position.y,
                       atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))

    def on_costmap(self, msg):
        self.costmap = msg

    def on_path(self, msg):
        self.path = (msg.header.frame_id, [(r.pose.position.x, r.pose.position.y) for r in msg.poses])

    def poll(self, progress):
        self.executor.spin_once(timeout_sec=.13)
        if self.grids and self.map_seen is not self.grids[-1]:
            self.map_seen = self.grids[-1]
            actual = compute_map_id(self.info_for(self.map_seen), self.map_seen.data)
            if actual != self.item["map_version"]:
                self.service.request_revision(self.ticket, "map_changed", map_version=actual)
        rows = progress.get("stations") or {}
        target = next((s for s, r in rows.items() if r["state"] in {"NAVIGATING", "NAV_RETRY", "OBSERVING"}), None)
        if progress.get("phase") in {"RETURNING_HOME", "RETURN_HOME", "RETURNING"}:
            target = "HOME"
        if target != self.current_goal:
            self.current_goal, self.blocked, self.last_path = target, None, None
        if self.path and target and self.path[0] == "map":
            points = self.path[1]
            if points and dist(points[-1], self.stations[target].xy()) < .35:
                cost = length(points)
                if self.last_path is None or abs(cost - self.last_path) > .45:
                    self.event("nav2_plan_topic", target=target, points=len(points), cost_m=cost)
                    self.last_path = cost
        now = monotonic()
        if now >= self.check_at:
            self.check_at = now + 2.5
            self.inspect_costmap(target, now)
            if Catalog(self.service.run).version != self.item["catalog_version"]:
                self.service.request_revision(self.ticket, "observation_registration_changed")
            try:
                self.checked_motion = motion(self.service.run, {"op": "state", "run_id": self.service.run.name})
            except (OSError, ValueError):
                self.checked_motion = None
            try:
                _, live_rows, _, version, _ = current(self.service.console, self.service.run)
            except PlanningError as error:
                self.data_stale_at = self.data_stale_at or now
                if now - self.data_stale_at >= 7 and not (self.service.run / "control/stop_state.json").exists():
                    self.service.request_revision(self.ticket, "live_input_unavailable", detail=str(error))
            else:
                self.data_stale_at = None
                if version != self.stock_version:
                    self.event("live_stock_changed", inventory_version=version)
                    self.stock_version = version
                    needs_stock = self.item["intent"]["anomaly_only"] or self.item["priority"] != "shortest"
                    if needs_stock or set(self.item["selected_targets"]) - live_rows.keys():
                        self.service.request_revision(self.ticket, "remaining_inventory_scope_changed",
                                                      inventory_version=version)

    def inspect_costmap(self, target, now):
        if not target or self.costmap is None or self.costmap.header.frame_id != "map":
            return
        grid = self.costmap
        info = self.info_for(grid)
        from w266_map_contract import validate_goal
        p = self.stations[target]
        test = validate_goal(info, grid.data, p.x, p.y, p.yaw, current_map_id=None)
        if test.ok:
            self.blocked = None
            return
        if self.blocked is None:
            self.blocked = now
        elif now - self.blocked >= 6:
            self.event("observation_endpoint_blocked", target=target)
            self.service.request_revision(self.ticket, "observation_endpoint_blocked", target=target)
