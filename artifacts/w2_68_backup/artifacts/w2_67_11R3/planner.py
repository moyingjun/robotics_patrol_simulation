"""Bind geometry, inventory and directed Nav2 routes to one AI_MISSION preview."""
from collections import defaultdict
from dataclasses import asdict
from functools import lru_cache
import gzip
import json
from math import cos, dist, pi, sin
from pathlib import Path
from random import Random
from time import monotonic
from uuid import uuid4

from runtime12 import HERE, runtime10
from intent10 import parse
from authorization import establish, options
import mission10
import planner10 as frozen
from planning import NoPath, PlanningError, Pose
from viewpoints import Geometry, MIN_ALTERNATE_DISTANCE, Snapshot

DATA, W257 = runtime10.DATA, runtime10.W257
frozen.PLAN_FIELDS = (*frozen.PLAN_FIELDS, "navigation_authority")


class Catalog(frozen.Catalog):
    def __init__(self, run):
        super().__init__(run)
        paths = frozen.read(run / "catalog.json", {})
        self.scene = frozen.read(Path(paths.get("scene", W257 / "config/scene_resolved.json")))
        self.scenario = (DATA / run.name / "scenario.txt").read_text().strip()
        self.version = "sha256:" + frozen.digest([self.version, self.scene, self.scenario])


# The inherited admission method checks the exact signed route again with live costmap.
def legal(nav, pose):
    return nav.check(pose) is None


mission10.Catalog = Catalog
mission10.NavSnapshot = Snapshot
mission10.legal = legal


def spatial_choices(rows, limit):
    choices = []
    for row in rows:
        if all(dist(row["map"], other["map"]) >= MIN_ALTERNATE_DISTANCE for other in choices):
            choices.append(row)
            if len(choices) == limit:
                break
    return choices


def covers(records, slots):
    return [row for row in records if slots <= row["coverage"].keys()]


def quality(row, slots):
    return min(row["coverage"][slot]["quality"] for slot in slots)


def candidates_for(start, groups, row_rules, graph):
    """Choose geometry-ranked alternatives for each covering group."""
    choices = []
    for rack, all_slots in sorted(row_rules.items()):
        pending = set(all_slots)
        while pending:
            fitted = covers(groups[rack], pending)
            slots = pending.copy()
            if not fitted:
                row = max(groups[rack], key=lambda r: (len(pending & r["coverage"].keys()), r["name"]))
                slots = pending & row["coverage"].keys()
                fitted = covers(groups[rack], slots) if slots else []
            scored = sorted(fitted, key=lambda r: (-quality(r, slots), dist(r["map"], start.xy()), r["name"]))
            confirmed = []

            def keep(candidate):
                key = candidate["name"]
                if graph.edge("START", key) is None or graph.edge(key, "HOME") is None:
                    candidate["nav_reject"] = "unreachable_from_start_or_home"
                    return
                confirmed.append({**candidate, "slots": sorted(slots)})

            for candidate in spatial_choices(scored, 12):
                keep(candidate)
                if len(confirmed) == 2:
                    break
            if not confirmed:
                raise PlanningError(f"Nav2 found no observation pose for {', '.join(sorted(slots))}")

            # Keep recovery views at a different bearing, lateral offset and range.
            # A stack of collinear poses may share the same physical occlusion.
            anchor = confirmed[0]
            ax, ay = anchor["map"]
            yaw = anchor["yaw"]
            for direction in (1, -1):
                def recovery_score(r):
                    x, y = r["map"]
                    lateral = -(x - ax) * sin(yaw) + (y - ay) * cos(yaw)
                    turn = abs((r["yaw"] - yaw + pi) % (2 * pi) - pi)
                    return quality(r, slots) + .38 * min(.70, direction * lateral) + .55 * min(.32, turn)

                ranked = sorted(scored, key=lambda r: (-recovery_score(r), r["name"]))
                for candidate in ranked:
                    if any(dist(candidate["map"], prev["map"]) < .40 for prev in confirmed):
                        continue
                    initial_size = len(confirmed)
                    keep(candidate)
                    if len(confirmed) > initial_size:
                        break
            choices.append((rack, confirmed))
            pending -= slots
    return choices


def choose_route(graph, choices, ranks, visit_order, random_order, rng):
    """Search the directed path graph over two distinct pose choices per group."""
    before = {rack: set(visit_order[:i]) for i, rack in enumerate(visit_order)}
    complete = (1 << len(choices)) - 1
    finalists = []

    @lru_cache(None)
    def search(mask, previous):
        if mask == complete:
            tail = graph.edge(previous, "HOME")
            return (tail["length_m"], ()) if tail else (float("inf"), ())
        active = [i for i in range(len(choices)) if not mask & (1 << i)]
        first_rank = min(ranks[i] for i in active)
        racks = {choices[i][0] for i in active}
        result = (float("inf"), ())
        for i in active:
            rack, rows = choices[i]
            if ranks[i] != first_rank or before.get(rack, set()) & racks:
                continue
            for row in rows[:2]:
                key = row["name"]
                edge = graph.edge(previous, key)
                if edge is None:
                    continue
                tail_cost, rest = search(mask | (1 << i), key)
                score = edge["length_m"] + .65 * (1 - quality(row, row["slots"])) + tail_cost
                possible = score, ((i, key), *rest)
                if possible < result:
                    result = possible
        return result

    best, order = search(0, "START")
    if best == float("inf"):
        raise PlanningError("无法满足访问顺序并生成含 HOME 的 Nav2 路径")
    if random_order and len(choices) > 1:
        # Retain reproducible choice only among orders feasible under the same hard constraints.
        for i, (rack, rows) in enumerate(choices):
            if ranks[i] != min(ranks) or before.get(rack, set()) & {entry[0] for entry in choices}:
                continue
            for row in rows[:2]:
                edge = graph.edge("START", row["name"])
                if edge:
                    tail, following = search(1 << i, row["name"])
                    score = edge["length_m"] + .65 * (1 - quality(row, row["slots"])) + tail
                    if score <= best + max(.35, best * .3):
                        finalists.append(((i, row["name"]), *following))
        if finalists:
            order = rng.choice(finalists)
    selected = []
    for i, key in order:
        rows = choices[i][1]
        row = next(r for r in rows if r["name"] == key)
        alternatives = [{k: v for k, v in candidate.items() if k != "alternates"}
                        for candidate in rows if candidate["name"] != key
                        and dist(candidate["map"], row["map"]) >= MIN_ALTERNATE_DISTANCE]
        selected.append({**row, "alternates": alternatives})
    return selected, graph.route(tuple(row["name"] for row in selected) + ("HOME",)), best


def build(console, run, body, parent=None):
    body, auto_recovery, strategy = options(body)
    instruction = body.get("instruction")
    intent = parse(instruction, body.get("options"))
    catalog = Catalog(run)
    if (set(intent.areas) - catalog.areas or set((*intent.racks, *intent.visit_order)) - catalog.racks
            or set(intent.slots) - catalog.slots.keys()):
        raise PlanningError("目标超出当前场景登记")
    parser = "RULES"
    if body.get("parser") == "MODEL":
        parser = "MODEL" if frozen.model_agrees(instruction, intent, catalog, body.get("options")) else "RULE_FALLBACK"

    _, inventory, anomalies, inventory_version, start = frozen.current(console, run)
    rng = Random(intent.random_seed)
    prior, outcome = parent or ({}, {})
    prior_done = set(outcome.get("completed_targets", []))
    prior_targets = set(prior.get("selected_targets", []))
    deferred = body.get("defer", [])
    if (not isinstance(deferred, list) or any(type(s) is not str for s in deferred)
            or set(deferred) - (prior_targets - prior_done)):
        raise PlanningError("只能延期上一版尚未完成的货位")
    selection = body.get("slots")
    if selection is not None and (not isinstance(selection, list) or any(type(s) is not str for s in selection)
                                  or len(selection) != len(set(selection))):
        raise PlanningError("选择的货位列表无效")
    anomalous = frozen.anomaly_slots(anomalies)
    fixed = {row["target"]: row for row in catalog.stations.values()}
    geometry = Geometry(catalog.scene, catalog.scenario)
    with Snapshot() as nav:
        if nav.check(catalog.home):
            raise PlanningError("HOME footprint is blocked")
        map_version = nav.version
        done, failed = frozen.history(run.name, map_version)
        area = None
        if intent.current_area:
            # Determine the area from observed geometry, independently of historical waypoints.
            nearest = sorted((dist(start.xy(), tuple(row["pose_world_m"][i] + geometry.offset[i] for i in range(2))),
                              catalog.area(row["rack_id"])) for row in catalog.scene["racks"])
            area = nearest[0][1]
            if any(cost - nearest[0][0] < .10 and other != area for cost, other in nearest[1:]):
                raise PlanningError("当前位置邻近两个区域，请指定区域")
        scope = set(intent.visit_order) if not any((intent.areas, intent.racks, intent.slots, intent.current_area,
                                                    intent.full_coverage, intent.levels, intent.quantity)) else set()
        eligible = {s for s, row in catalog.layout.items() if frozen.local_scope(intent, row, area)
                    and (not scope or row["rack_id"] in scope) and (not intent.anomaly_only or s in anomalous)}
        if selection is not None and set(selection) - eligible:
            raise PlanningError("所选货位超出本次指令范围")
        omitted = (done if intent.skip_completed else set()) | prior_done | set(deferred)
        candidate_ids = sorted((eligible if selection is None else set(selection)) - omitted)
        available = [s for s in candidate_ids if s in inventory]

        def rank(s):
            if intent.priority == "nearest":
                ref = catalog.layout[s]["reference_pose_world_m"]
                return dist(start.xy(), tuple(ref[i] + geometry.offset[i] for i in range(2)))
            return 0 if ((intent.priority in {"anomaly", "anomaly_failed"} and s in anomalous)
                         or (intent.priority in {"failed", "anomaly_failed"} and s in failed)) else 1

        if intent.random_targets and intent.priority != "nearest":
            rng.shuffle(available)
        available.sort(key=rank)
        count = len(candidate_ids) if intent.quantity is None else max(0, intent.quantity - len(prior_done & eligible))
        if ((count == 0 and not prior) or count > len(available)
                or selection is not None and count != len(selection)):
            raise PlanningError("同次运行的可巡货位数量不足")
        required = set(intent.visit_order) - {catalog.layout[s]["rack_id"] for s in prior_done}
        targets = []
        for rack in sorted(required):
            try:
                targets.append(next(s for s in available if catalog.layout[s]["rack_id"] == rack))
            except StopIteration:
                raise PlanningError("未找到指定访问顺序中的可巡货位") from None
        if len(targets) > count:
            raise PlanningError("巡检数量无法覆盖指定的访问顺序")
        targets += [s for s in available if s not in targets][:count - len(targets)]
        by_rack = defaultdict(set)
        for sid in targets:
            by_rack[catalog.layout[sid]["rack_id"]].add(sid)
        if strategy == "dynamic":
            groups, evidence = geometry.generate(nav, targets, fixed)
            for rack, slots in by_rack.items():
                if any(not any(sid in row["coverage"] for row in groups[rack]) for sid in slots):
                    raise PlanningError(f"{rack} 没有通过地图与视觉筛选的视点")
        else:
            groups, evidence = {}, []
            for rack, slots in sorted(by_rack.items()):
                row = fixed[rack]
                if nav.check(catalog.pose(row)):
                    raise NoPath(f"{rack} 固定观察点已被代价地图拒绝")
                coverage = geometry.coverage(nav, catalog.pose(row), slots)
                record = {**row, "slots": sorted(slots), "alternates": [],
                          "coverage": {sid: coverage.get(sid, {"quality": 0.0, "predicted": False}) for sid in slots}}
                evidence.append(record)
                groups[rack] = [record]
        poses = {"START": start, "HOME": catalog.home}
        poses.update({row["name"]: catalog.pose(row) for records in groups.values() for row in records})
        graph = frozen.PathGraph(nav, poses)
        if strategy == "fixed":
            choices = sorted(groups.items())
            for _, (row,) in choices:
                if graph.edge("START", row["name"]) is None or graph.edge(row["name"], "HOME") is None:
                    raise NoPath("固定观察点的 Nav2 路径不可达")
        else:
            choices = candidates_for(start, groups, by_rack, graph)
        if len(choices) > 8:
            raise PlanningError("此范围需要超过八个观察位，请分区巡检")
        # 'nearest' ranks from actual planned START legs after reachability screening.
        ranks = [(min(graph.edge("START", row["name"])["length_m"] for row in rows)
                  if intent.priority == "nearest" else min(rank(s) for s in rows[0]["slots"]))
                 for _, rows in choices]
        selected, route, best = choose_route(graph, choices, ranks, intent.visit_order, intent.random_order, rng)
        map_info = {"origin": list(nav.info.origin), "width": nav.info.width, "height": nav.info.height,
                    "resolution": nav.info.resolution}
        snapshots = nav.document()
    _, _, _, latest, after = frozen.current(console, run)
    if latest != inventory_version or dist(start.xy(), after.xy()) > .15:
        raise PlanningError("规划过程中库存或位姿改变，请重新规划")
    mid = uuid4().hex
    filename = HERE / "raw" / f"planning-{mid}.json.gz"
    with gzip.open(filename, "xt", encoding="utf-8") as out:
        json.dump({"run_id": run.name, **snapshots, "candidate_decisions": evidence,
                   "path_edges": [{"from": a, "to": b, "path": edge} for (a, b), edge in graph.edges.items()],
                   "selected": selected}, out, ensure_ascii=False)
    assigned = {s: row["name"] for row in selected for s in row["slots"]}
    data = {"mission_id": mid, "run_id": run.name, "intent": intent.wire(),
            "confirmation_id": uuid4().hex, "catalog_version": catalog.version, "map_version": map_version,
            "inventory_version": inventory_version, "area": sorted({catalog.area(rack) for rack in by_rack}),
            "target_slots": [{**inventory[s], "station": assigned[s]} for s in sorted(targets)],
            "target_observation_poses": selected, "priority": intent.priority, "random_seed": intent.random_seed,
            "candidate_set": candidate_ids, "selected_targets": sorted(targets), "route_cost": route["length_m"],
            "rejected_candidates": [{"slot_id": s, "reason": "no_same_run_inventory"}
                                    for s in candidate_ids if s not in inventory],
            "planning_reason": {"route": strategy + "_directed_nav2", "score_best": best,
                                "cost_source": "Nav2 ComputePathToPose", "evidence": str(filename.relative_to(HERE)),
                                "candidates": len(evidence), "camera_candidates": sum(map(len, groups.values()))},
            "route": route, "home_pose": asdict(catalog.home), "start_pose": asdict(start), "map": map_info,
            "inspection_requirements": list(intent.checks), "parent_mission_id": prior.get("mission_id"),
            "completed_targets": sorted(prior_done), "deferred_targets": sorted(set(deferred)),
            "removed_targets": sorted(prior_targets - prior_done - set(targets) - set(deferred))}
    data["navigation_authority"] = establish(data, auto_recovery, strategy)
    return {**data, "plan_hash": frozen.plan_hash(data), "instruction": instruction, "parser": parser,
            "slot_options": sorted(eligible - omitted), "status": "PREVIEW", "source": "LIVE",
            "expires_monotonic": monotonic() + 450}
