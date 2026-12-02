"""Build a run-bound candidate set and optimize its directed Nav2 path graph."""
from dataclasses import asdict
from datetime import datetime
from itertools import permutations
import math
from pathlib import Path
from random import Random
import re
from time import monotonic, time
from uuid import uuid4

from runtime10 import DATA, MISSIONS, W257
from intent10 import parse
from planner09 import NavSnapshot as BaseNavSnapshot, digest, load, model_candidate, validate_intent
from planning import NoPath, PlanningError, Pose, length
from w266_map_contract import validate_goal

PLAN_FIELDS = ("mission_id", "run_id", "intent", "area", "target_slots", "target_observation_poses",
               "inspection_requirements", "priority", "random_seed", "candidate_set", "selected_targets",
               "route_cost", "rejected_candidates", "planning_reason", "route", "home_pose", "start_pose", "map",
               "map_version", "inventory_version", "confirmation_id", "parent_mission_id",
               "completed_targets", "removed_targets", "deferred_targets", "catalog_version")
SLOT_FACTS = ("slot_id", "state", "sku_id", "object_id", "unknown_reason")


def read(path, default=None):
    try:
        return load(path)
    except FileNotFoundError:
        return default


class Catalog:
    def __init__(self, run):
        meta = read(run / "catalog.json", {})
        self.route = load(Path(meta.get("route", W257 / "routes/w257_patrol_slam.json")))
        scene = load(Path(meta.get("scene", W257 / "config/scene_resolved.json")))
        self.version = "sha256:" + digest([self.route, scene["slots"]])
        self.stations = {row["name"]: row for row in self.route["stations"]}
        self.slots = {}
        for st, station in self.stations.items():
            for slot in station["slots"]:
                if slot in self.slots:
                    raise PlanningError("货位对应多个观察位，请核对仓库资产。")
                self.slots[slot] = st
        self.layout = {row["slot_id"]: row for row in scene["slots"]}
        if self.layout.keys() != self.slots.keys():
            raise PlanningError("货位登记与观察位登记不匹配。")
        self.racks = {row["rack_id"] for row in self.layout.values()}
        self.areas = {self.area(rack) for rack in self.racks}
        self.home = self.pose(self.route["home"])

    @staticmethod
    def area(rack):
        return re.sub(r"[0-9]+$", "", rack)

    @staticmethod
    def pose(row):
        return Pose(*row["map"], row["yaw"])


def current(console, run):
    live = console.state("auto")
    active, inv = live["run"], live.get("inventory") or {}
    if not (active.get("id") == inv.get("run_id") == run.name and active.get("active")
            and active.get("phase") == "HOLDING" and inv.get("slots") and inv.get("source") != "last_run"):
        raise PlanningError("等待当前运行的 Nav2、相机库存及定位就绪。")
    if (run / "control/stop_state.json").exists():
        raise PlanningError("当前运行已锁存 STOP。")
    root = DATA / run.name
    pose = root / "amcl_path.jsonl"
    frames = root / "vision/records.jsonl"
    if not pose.is_file() or time() - pose.stat().st_mtime > 5:
        raise PlanningError("实时定位已过期。")
    if not frames.is_file() or time() - frames.stat().st_mtime > 12:
        raise PlanningError("同次运行的视觉输入已过期。")
    received = (inv.get("_refresh") or {}).get("records_mtime")
    if received is None:
        try:
            received = datetime.fromisoformat(inv["generated_at"]).timestamp()
        except (ValueError, TypeError, KeyError):
            received = 0
    if not isinstance(received, (int, float)) or not 0 <= time() - received <= 90:
        raise PlanningError("库存快照已过期，请等待当前运行刷新。")
    rows = {row["slot_id"]: {k: row.get(k) for k in SLOT_FACTS} for row in inv["slots"]}
    anomalies = sorted(inv.get("anomalies") or [], key=digest)
    version = "sha256:" + digest({"slots": [rows[k] for k in sorted(rows)], "anomalies": anomalies})
    return live, rows, anomalies, version, Pose.read((live.get("robot") or {}).get("map"))


def anomaly_slots(anomalies):
    return {row[key] for row in anomalies for key in ("slot_id", "observed_slot", "plan_slot", "expected_slot")
            if isinstance(row.get(key), str)}


def plan_hash(item):
    return digest({key: item[key] for key in PLAN_FIELDS})


def history(run_id, map_version):
    completed, failed = set(), set()
    paths = sorted(MISSIONS.glob("*/outcome.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    latest = False
    for path in paths:
        report = read(path, {})
        if report.get("map_version") != map_version:
            continue
        if not latest:
            failed.update(report.get("failed_targets", []))
            latest = True
        if report.get("run_id") == run_id:
            completed.update(report.get("completed_targets", []))
    return completed, failed


def legal(nav, pose):
    return validate_goal(nav.info, nav.grid.data, pose.x, pose.y, pose.yaw, current_map_id=nav.version).ok


class NavSnapshot(BaseNavSnapshot):
    """Allow DDS discovery to settle before checking a candidate path."""
    require_path_server = True

    def __enter__(self):
        super().__enter__()
        if self.require_path_server and not self.client.wait_for_server(timeout_sec=7):
            self.__exit__(None, None, None)
            raise PlanningError("Nav2 规划 Action 不可用。")
        return self


class PathGraph:
    def __init__(self, nav, poses):
        self.nav = nav
        self.poses = poses
        self.edges = {}

    def edge(self, a, b):
        key = (a, b)
        if key not in self.edges:
            try:
                points = self.nav.leg(self.poses[a], self.poses[b])
                self.edges[key] = {"from": a, "to": b, "points": points, "length_m": length(points)}
            except NoPath:
                self.edges[key] = None
        return self.edges[key]

    def route(self, order):
        legs = [self.edge(a, b) for a, b in zip(("START", *order), order)]
        if any(leg is None for leg in legs):
            return None
        return {"order": [*order], "legs": legs, "length_m": math.fsum(x["length_m"] for x in legs)}


def station_orders(names, ranks, precedence):
    # Current warehouse has four stations. The exact optimizer is bounded for other layouts.
    if len(names) > 8:
        raise PlanningError("当前单条路线最多包含 8 个观察位，请分区规划。")
    for order in permutations(sorted(names)):
        position = {name: i for i, name in enumerate(order)}
        if any(a in position and b in position and position[a] >= position[b] for a, b in precedence):
            continue
        # Explicit operator order and priority tiers are both hard constraints.
        if any(ranks[a] > ranks[b] for a, b in zip(order, order[1:])):
            continue
        yield order


def local_scope(intent, layout, area):
    rack = layout["rack_id"]
    return ((not intent.areas or Catalog.area(rack) in intent.areas)
            and (area is None or Catalog.area(rack) == area)
            and (not intent.racks or rack in intent.racks)
            and (not intent.levels or int(layout["level"][1:]) in intent.levels)
            and (not intent.columns or int(layout["column"][1:]) in intent.columns)
            and (not intent.slots or layout["slot_id"] in intent.slots))


def model_agrees(text, original, catalog, options):
    candidate = model_candidate(text)
    if candidate is None:
        return False
    if isinstance(candidate, dict) and set(candidate) == {"instruction"}:
        try:
            revised = parse(candidate["instruction"], options)
        except PlanningError:
            return False
        a, b = original.wire(), revised.wire()
        explicit_seed = (options or {}).get("random_seed") is not None or bool(re.search(r"种子\s*(?:为|=|:)?\s*[0-9]+", text))
        if not explicit_seed:
            a.pop("random_seed")
            b.pop("random_seed")
        return a == b
    try:
        task, checks = validate_intent(candidate)
        if (task.get("task_type") != "inspect_inventory" or task.get("return_home") is not True
                or task.get("require_confirmation") is not True or set(checks) != set(original.checks)):
            return False
        scopes = task["targets"]
        if not isinstance(scopes, list) or not scopes:
            return False
        included = set()
        for scope in scopes:
            matchers = {"rack": lambda row: row["rack_id"], "zone": lambda row: Catalog.area(row["rack_id"]),
                        "level": lambda row: int(row["level"][1:]), "slot_id": lambda row: row["slot_id"]}
            if not isinstance(scope, dict) or not scope or scope.keys() - matchers.keys():
                return False
            included.update(s for s, row in catalog.layout.items() if all(matchers[k](row) == v for k, v in scope.items()))
        return bool(included) and included == {s for s, row in catalog.layout.items() if local_scope(original, row, None)}
    except (PlanningError, ValueError, KeyError, TypeError):
        return False


def build(console, run, body, parent=None):
    text = body.get("instruction")
    intent = parse(text, body.get("options"))
    catalog = Catalog(run)
    if (set(intent.areas) - catalog.areas or set((*intent.racks, *intent.visit_order)) - catalog.racks
            or set(intent.slots) - catalog.slots.keys()):
        raise PlanningError("指令包含当前仓库中不存在的区域、货架或货位。")
    selection = body.get("slots")
    if selection is not None and (not isinstance(selection, list) or not selection
                                  or any(type(s) is not str for s in selection) or len(set(selection)) != len(selection)):
        raise PlanningError("选择的货位列表无效。")
    source = "RULES"
    if body.get("parser") == "MODEL" and model_agrees(text, intent, catalog, body.get("options")):
        source = "MODEL"
    live, rows, anomalies, version, start = current(console, run)
    rng = Random(intent.random_seed)
    anomalous = anomaly_slots(anomalies)
    prev_plan, prev_outcome = parent or ({}, {})
    prev_done = set(prev_outcome.get("completed_targets", []))
    prior_selected = set(prev_plan.get("selected_targets", []))
    deferred = body.get("defer", [])
    if (not isinstance(deferred, list) or any(type(s) is not str for s in deferred)
            or set(deferred) - (prior_selected - prev_done)):
        raise PlanningError("延期只能用于上版未完成的货位。")
    with NavSnapshot() as nav:
        map_version = nav.version
        if not legal(nav, catalog.home):
            raise PlanningError("当前地图中 HOME 净空不足，不能执行巡检。")
        completed, failed = history(run.name, map_version)
        poses = {"START": start, "HOME": catalog.home, **{s: catalog.pose(r) for s, r in catalog.stations.items()}}
        graph = PathGraph(nav, poses)
        area = None
        if intent.current_area:
            near = sorted((edge["length_m"], name) for name in catalog.stations if legal(nav, poses[name])
                          if (edge := graph.edge("START", name)) is not None)
            if not near:
                raise PlanningError("无法从当前位姿确定仓库区域。")
            area = catalog.area(catalog.stations[near[0][1]]["target"])
            if any(cost - near[0][0] < .10 and catalog.area(catalog.stations[name]["target"]) != area
                   for cost, name in near[1:]):
                raise PlanningError("当前位置邻近两个区域，请指定要巡检的区域。")

        order_scope = set(intent.visit_order) if not any((intent.areas, intent.racks, intent.slots, intent.current_area,
                                                          intent.full_coverage, intent.levels, intent.quantity)) else set()
        eligible = {s for s, layout in catalog.layout.items() if local_scope(intent, layout, area)
                    and (not order_scope or layout["rack_id"] in order_scope)
                    and (not intent.anomaly_only or s in anomalous)}
        if selection is not None and set(selection) - eligible:
            raise PlanningError("所选货位超出本次指令范围。")
        omitted = (completed if intent.skip_completed else set()) | prev_done | set(deferred)
        candidate = sorted((eligible if selection is None else set(selection)) - omitted)
        if not candidate and not prev_plan:
            raise PlanningError("当前库存和历史记录中没有符合条件的待巡货位。")

        required_racks = set(intent.visit_order)
        rejected = [{"slot_id": s, "reason": "already_completed" if s not in deferred else "deferred_by_operator"}
                    for s in sorted(eligible & omitted)]
        available, costs = [], {}
        for s in candidate:
            station = catalog.slots[s]
            if s not in rows:
                rejected.append({"slot_id": s, "reason": "no_same_run_inventory"})
                continue
            if station not in costs:
                edge = graph.edge("START", station) if legal(nav, poses[station]) else None
                costs[station] = edge["length_m"] if edge else None
            if costs[station] is None:
                rejected.append({"slot_id": s, "reason": "observation_pose_unreachable"})
            else:
                available.append(s)
        by_rack = {r["target"]: name for name, r in catalog.stations.items()}
        ordered_stations = [by_rack[s] for s in intent.visit_order]
        precedence = [(a, b) for i, a in enumerate(ordered_stations) for b in ordered_stations[i+1:]]
        if required_racks - {catalog.layout[s]["rack_id"] for s in available} - {catalog.layout[s]["rack_id"] for s in prev_done}:
            raise PlanningError("指定访问顺序中的站点不可用。")

        requested = intent.quantity
        if prev_plan and requested is not None:
            requested = max(0, requested - len(prev_done & eligible))
        count = len(candidate) if requested is None else requested
        if selection is not None and len(selection) != count:
            raise PlanningError("所选货位数量与指令不一致。")
        if len(available) < count or intent.full_coverage and not prev_plan and len(available) != len(candidate):
            raise PlanningError("符合条件且可达的货位不足，无法保持请求的覆盖要求。")

        def rank(s):
            if intent.priority == "nearest":
                return costs[catalog.slots[s]]
            return (0 if s in anomalous or s in failed else 1) if intent.priority == "anomaly_failed" else (
                0 if intent.priority == "anomaly" and s in anomalous or intent.priority == "failed" and s in failed else 1)

        def selection_key(s):
            return rank(s), costs[catalog.slots[s]], s

        attempts = 50 if intent.random_targets and count < len(available) else 1
        chosen, route, min_length = None, None, None
        for _ in range(attempts):
            if intent.random_targets and intent.priority != "nearest":
                pool = list(available)
                rng.shuffle(pool)
                pool.sort(key=rank)
            else:
                pool = sorted(available, key=selection_key)
            targets = pool[:count]
            stations = {catalog.slots[s] for s in targets}
            if required_racks - {catalog.layout[s]["rack_id"] for s in [*targets, *prev_done]}:
                continue
            station_rank = {st: min(rank(s) for s in targets if catalog.slots[s] == st) for st in stations}
            routed = [r for seq in station_orders(stations, station_rank, precedence)
                      if (r := graph.route((*seq, "HOME"))) is not None]
            if not routed:
                continue
            routed.sort(key=lambda r: (round(r["length_m"], 6), r["order"]))
            min_length = routed[0]["length_m"]
            near = [r for r in routed if r["length_m"] <= min_length + max(.35, min_length * .30)]
            route = rng.choice(near) if intent.random_order else routed[0]
            chosen = sorted(targets)
            break
        if chosen is None:
            raise PlanningError("无法在当前限制下生成含 HOME 的 Nav2 完整路线。")
        map_info = {"origin": list(nav.info.origin), "width": nav.info.width, "height": nav.info.height,
                    "resolution": nav.info.resolution}
    _, _, _, latest, after = current(console, run)
    if latest != version or math.dist(start.xy(), after.xy()) > .15:
        raise PlanningError("规划过程中库存或位姿改变，请重新规划。")
    mission_id, confirmation_id = uuid4().hex, uuid4().hex
    data = {"mission_id": mission_id, "run_id": run.name, "intent": intent.wire(), "map_version": map_version,
            "inventory_version": version, "confirmation_id": confirmation_id, "catalog_version": catalog.version,
            "area": sorted({catalog.area(catalog.layout[s]["rack_id"]) for s in chosen}),
            "target_slots": [{**rows[s], "station": catalog.slots[s]} for s in chosen],
            "target_observation_poses": [catalog.stations[s] for s in route["order"] if s != "HOME"],
            "priority": intent.priority, "random_seed": intent.random_seed, "candidate_set": candidate,
            "selected_targets": chosen, "route_cost": route["length_m"], "rejected_candidates": rejected,
            "planning_reason": {"selection": "seeded_sample" if intent.random_targets else intent.priority,
                                "route": "seeded_near_optimal" if intent.random_order else "min_nav2_round_trip",
                                "best_route_m": min_length, "cost_source": "Nav2 ComputePathToPose"},
            "route": route, "home_pose": asdict(catalog.home), "start_pose": asdict(start), "map": map_info,
            "inspection_requirements": list(intent.checks), "parent_mission_id": prev_plan.get("mission_id"),
            "completed_targets": sorted(prev_done), "deferred_targets": sorted(set(deferred)),
            "removed_targets": sorted(prior_selected - prev_done - set(chosen) - set(deferred))}
    return {**data, "plan_hash": plan_hash(data), "instruction": text, "parser": source,
            "slot_options": sorted(eligible - omitted), "status": "PREVIEW", "source": "LIVE",
            "expires_monotonic": monotonic() + 450}
