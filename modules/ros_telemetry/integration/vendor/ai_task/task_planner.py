"""Deterministic task planner for the C5 AI task module.

Three capabilities, one contract shape:

* ``region_goals``  — rectangle / polygon selection, compiled by the **existing**
  P3 ``REGION_PATROL`` compiler.  No geometry, occupancy or reachability rule is
  re-implemented here; the only preprocessing is turning a rectangle into its
  four corners and clamping a named area to the map bounds.
* ``random_goals``  — seeded slot sampling, reproducible byte-for-byte.
* ``order_goals``   — ordering on **measured** Nav2 path costs taken from the
  C0-R2 cost matrix; straight-line distance is only ever reported as a
  reference estimate and never labelled as navigation cost.

Hard rules enforced by this module:

1. No motion authority.  Every result carries ``require_confirmation=True`` and
   ``may_execute=False``.  Nothing publishes ROS messages, calls Nav2, or writes
   a control file.
2. No invented goals.  A target that P3/the catalog cannot resolve produces
   ``ok=False`` with a structured reason; the goal list stays empty.
3. No faked cost evidence.  ``method`` is ``NAV2_MEASURED`` only when every leg
   consumed a ``SUCCEEDED`` matrix edge from a single ``cost_epoch``; otherwise
   the result degrades to ``REFERENCE`` with ``estimated=True``.
"""

from __future__ import annotations

import hashlib
import json
import math
import random
import secrets
import sys
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

from task_parser import (TASK_INSPECT, TASK_PATROL, TASK_RANDOM, TASK_REGION,
                         TASK_RETURN_HOME, parse_instruction)

PLANNER_VERSION = "w26715.c5.ai.planner.1"
PLAN_SCHEMA = "w26715.c5.ai.plan.1"
REGION_SCHEMA = "w26715.c5.ai.region.1"

MODULE_DIR = Path(__file__).resolve().parent
# C5 integration patch: the module was delivered under
# .../w2_67_15_s2_c5/workstreams/ai_task and is vendored at
# .../w2_67_15_s2_c5/core/vendor/ai_task, so a fixed parents[2] would point
# one level too deep.  Resolve the artifacts root by locating the frozen P3
# candidate directory; the planner itself is otherwise unchanged.
ARTIFACTS = MODULE_DIR.parents[2]
if not (ARTIFACTS / "w2_67_15_p3_offline_candidate").is_dir():
    for _parent in MODULE_DIR.parents:
        if (_parent / "w2_67_15_p3_offline_candidate").is_dir():
            ARTIFACTS = _parent
            break
P3_CANDIDATE = ARTIFACTS / "w2_67_15_p3_offline_candidate"
SCENE_DEFAULT = ARTIFACTS / "inventory_mapping" / "config" / "scene_resolved.json"

DEFAULT_REGION_POLICY = {
    "profile": "phase-b-v1",
    "on_nav_failure": "REVIEW_REQUIRED",
    "on_observation_exhausted": "REVIEW_REQUIRED",
    "on_end_failure": "REVIEW_REQUIRED",
    "max_motion_attempts": 2,
    "max_observation_attempts": 2,
    "max_consecutive_failures": 2,
}

AREA_MARGIN_MM = 400
GRID_MM = 50
MAX_EXACT_STOPS = 10

_REGION_CACHE: dict[str, dict] = {}
_P3_CACHE: dict[str, Any] = {}


# --------------------------------------------------------------- utilities --
def digest_integer(document: Any) -> str:
    payload = json.dumps(document, ensure_ascii=False, allow_nan=False,
                         sort_keys=True, separators=(",", ":")).encode("utf-8")
    return "sha256:" + hashlib.sha256(payload).hexdigest()


def _goal_key(goal: Mapping[str, Any]) -> str:
    kind = goal.get("kind")
    if kind == "point":
        return f"point:{int(goal.get('x_mm'))}:{int(goal.get('y_mm'))}"
    return f"{kind}:{goal.get('id')}"


def _clean_goals(goals: Iterable[Mapping[str, Any]]) -> list[dict]:
    rows: list[dict] = []
    for goal in goals or []:
        if not isinstance(goal, Mapping):
            continue
        kind = goal.get("kind")
        if kind in ("station", "inspection") and isinstance(goal.get("id"), str):
            rows.append({"kind": kind, "id": goal["id"]})
        elif kind == "point" and all(isinstance(goal.get(k), (int, float))
                                     for k in ("x_mm", "y_mm")):
            rows.append({"kind": "point", "x_mm": int(goal["x_mm"]),
                         "y_mm": int(goal["y_mm"]),
                         "yaw_urad": int(goal.get("yaw_urad") or 0)})
    return rows


def _catalog(context: Mapping[str, Any] | None) -> dict:
    context = context or {}
    stations = {}
    for row in context.get("stations") or []:
        if isinstance(row, Mapping) and row.get("id"):
            stations[str(row["id"])] = row
    slots = {}
    for row in context.get("slots") or []:
        if isinstance(row, Mapping) and row.get("slot_id"):
            slots[str(row["slot_id"])] = row
    racks = {}
    for row in context.get("racks") or []:
        if isinstance(row, Mapping):
            rack_id = str(row.get("rack_id") or row.get("id") or "")
            if rack_id:
                racks[rack_id] = row
    home = context.get("home") or {}
    return {"stations": stations, "slots": slots, "racks": racks, "home": home}


def station_of_slot(slot_id: str, catalog: Mapping[str, Any]) -> str | None:
    row = catalog["slots"].get(slot_id)
    if row and row.get("station_id"):
        return str(row["station_id"])
    return None


def station_of_rack(rack_id: str, catalog: Mapping[str, Any]) -> str | None:
    for station_id, row in catalog["stations"].items():
        if str(row.get("rack_id") or "") == rack_id:
            return station_id
    return None


def stop_of_goal(goal: Mapping[str, Any], catalog: Mapping[str, Any]) -> str | None:
    """The physical stop a goal is served from (a Nav2 node id)."""
    kind = goal.get("kind")
    if kind == "station":
        return str(goal["id"])
    if kind == "inspection":
        ident = str(goal["id"])
        if ident in catalog["slots"]:
            return station_of_slot(ident, catalog)
        return station_of_rack(ident, catalog)
    return None


# ------------------------------------------------------------ P3 boundary --
def _p3():
    """Import the frozen P3 compiler lazily and cache the module handles."""
    if _P3_CACHE:
        return _P3_CACHE
    candidate = str(P3_CANDIDATE)
    if candidate not in sys.path:
        sys.path.insert(0, candidate)
    try:
        from p3_offline import map_input, scene_input           # noqa: PLC0415
        from p3_offline.compiler import compile_region_patrol   # noqa: PLC0415
        from p3_offline.errors import P3Error                   # noqa: PLC0415
    except Exception as error:                                  # pragma: no cover
        raise RegionEngineUnavailable(
            f"P3 offline compiler unavailable: {type(error).__name__}: {error}") from error
    _P3_CACHE.update({"map_input": map_input, "scene_input": scene_input,
                      "compile": compile_region_patrol, "P3Error": P3Error})
    return _P3_CACHE


class RegionEngineUnavailable(RuntimeError):
    """The frozen P3 compiler cannot be imported in this interpreter."""


def map_document_from_context(context: Mapping[str, Any],
                              map_document: Mapping[str, Any] | None = None) -> dict:
    """Build the P3 map document.

    ``map_document`` (the run's ``map.json``) wins when supplied, because it
    carries the exact float64 resolution the live stack published; the context
    only exposes integer millimetres.  Both paths describe the same grid and
    the digest actually used is echoed in the evidence block.
    """
    if isinstance(map_document, Mapping) and map_document.get("cells"):
        document = {
            "frame_id": map_document.get("frame") or map_document.get("frame_id") or "map",
            "width": int(map_document["width"]),
            "height": int(map_document["height"]),
            "resolution": float(map_document["resolution"]),
            "origin": dict(map_document.get("origin_xy") or {
                "x": float(map_document["origin"][0]),
                "y": float(map_document["origin"][1]),
                "yaw": float(map_document["origin"][2]) if len(map_document["origin"]) > 2 else 0.0,
            }),
            "occupancy": [int(value) for value in map_document["cells"]],
        }
        return document
    grid = context.get("map") or {}
    if not grid.get("occupancy"):
        raise ValueError("context has no occupancy grid")
    return {
        "frame_id": str(grid.get("frame_id") or "map"),
        "width": int(grid["width"]),
        "height": int(grid["height"]),
        "resolution": float(grid["resolution_mm"]) / 1000.0,
        "origin": {"x": float(grid["origin_x_mm"]) / 1000.0,
                   "y": float(grid["origin_y_mm"]) / 1000.0,
                   "yaw": 0.0},
        "occupancy": [int(value) for value in grid["occupancy"]],
    }


def _scene_document(scene_path: Path | None = None) -> dict:
    path = Path(scene_path) if scene_path else SCENE_DEFAULT
    if not path.is_file():
        raise FileNotFoundError(f"frozen scene not found: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


def _normalize_polygon(polygon_mm: Any) -> list[list[int]]:
    """Accept ``[[x,y],...]``, ``[{"x_mm","y_mm"},...]`` or a rect mapping."""
    if isinstance(polygon_mm, Mapping):
        if {"x_min_mm", "y_min_mm", "x_max_mm", "y_max_mm"} <= set(polygon_mm):
            x0, y0 = int(polygon_mm["x_min_mm"]), int(polygon_mm["y_min_mm"])
            x1, y1 = int(polygon_mm["x_max_mm"]), int(polygon_mm["y_max_mm"])
            return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
        raise ValueError("polygon mapping is not a rectangle")
    points: list[list[int]] = []
    for point in polygon_mm or []:
        if isinstance(point, Mapping):
            points.append([int(round(point["x_mm"])), int(round(point["y_mm"]))])
        elif isinstance(point, Sequence) and len(point) >= 2:
            points.append([int(round(point[0])), int(round(point[1]))])
        else:
            raise ValueError(f"bad polygon vertex: {point!r}")
    return points


def region_goals(polygon_mm: Any, context: Mapping[str, Any], *,
                 return_home: bool = False,
                 cost_matrix: Mapping[str, Any] | None = None,
                 map_document: Mapping[str, Any] | None = None,
                 scene_path: Path | None = None,
                 task_id: str | None = None,
                 goal_granularity: str = "STATION",
                 source: str = "FORM") -> dict:
    """Compile a region selection through the frozen P3 REGION_PATROL path.

    Returns ``ok=False`` (never a substitute goal list) when P3 rejects the
    region: outside the map, no free space, or an incomplete association.
    """
    notes: list[dict] = []
    try:
        polygon = _normalize_polygon(polygon_mm)
    except (KeyError, TypeError, ValueError) as error:
        return _fail("POLYGON_INVALID", f"选区格式无效：{error}", notes)
    if len(polygon) < 3:
        return _fail("POLYGON_TOO_FEW_VERTICES",
                     f"选区至少需要 3 个顶点，当前 {len(polygon)} 个。", notes)
    if goal_granularity not in ("STATION", "SLOT"):
        return _fail("GRANULARITY_INVALID", "goal_granularity 只能是 STATION 或 SLOT。", notes)

    try:
        engine = _p3()
    except RegionEngineUnavailable as error:
        return _fail("REGION_ENGINE_UNAVAILABLE", str(error), notes,
                     hint="用带 jsonschema 的解释器运行（本项目为 Python 3.11）。")

    try:
        map_doc = map_document_from_context(context, map_document)
        scene_doc = _scene_document(scene_path)
    except (FileNotFoundError, KeyError, TypeError, ValueError) as error:
        return _fail("REGION_INPUT_INVALID", f"{type(error).__name__}: {error}", notes)

    try:
        up = _upstream(engine)
        map_ctx = engine["map_input"].build(up, map_doc)
        scene_ctx = engine["scene_input"].build(up, scene_doc)
    except Exception as error:                                  # pragma: no cover
        return _fail("REGION_INPUT_INVALID", f"{type(error).__name__}: {error}", notes)

    world = {
        "frame_id": "map",
        "mode": "STATIC",
        "map_id": map_ctx.map_id,
        "map_digest": map_ctx.map_digest,
        "scene_id": scene_ctx.scene_id,
        "registration_digest": scene_ctx.registration_digest,
        "catalog_digest": scene_ctx.catalog_digest,
    }
    polygon_payload = [{"x_mm": x, "y_mm": y} for x, y in polygon]
    cache_key = digest_integer({"map": map_ctx.map_digest, "scene": scene_ctx.scene_id,
                                "polygon": polygon_payload, "end": bool(return_home),
                                "granularity": goal_granularity})
    if cache_key in _REGION_CACHE:
        cached = _REGION_CACHE[cache_key]
        return _envelope_from_region(cached, return_home, cost_matrix, context,
                                     goal_granularity, notes, cached_hit=True)

    task_plan = {
        "schema_version": "1.0.0",
        "task_id": task_id or ("c5-ai-region-" + cache_key.split(":", 1)[1][:16]),
        "revision": 1,
        "kind": "REGION_PATROL",
        "source": source,
        "world": world,
        "start": {"kind": "HOME"},
        "end": {"kind": "HOME"} if return_home else {"kind": "STAY"},
        "spec": {"scope": {"polygons": [polygon_payload]},
                 "checks": ["OCCUPANCY", "IDENTITY"],
                 "viewpoint_scope": "INSIDE_ONLY"},
        "visit": {"mode": "OPTIMIZE", "precedence": []},
        "policy": dict(DEFAULT_REGION_POLICY),
    }
    try:
        result = engine["compile"](task_plan, map_doc, scene_doc)
    except Exception as error:
        issues = _issues_of(error, engine)
        return _region_rejected(issues, polygon, notes, world)
    _REGION_CACHE[cache_key] = result
    return _envelope_from_region(result, return_home, cost_matrix, context,
                                 goal_granularity, notes, cached_hit=False)


def _upstream(engine):
    from p3_offline.upstream import load   # noqa: PLC0415
    return load()


def _issues_of(error: Exception, engine) -> list[dict]:
    issues = getattr(error, "issues", None)
    if issues is None:
        return [{"stage": "REGION_ENGINE", "code": type(error).__name__,
                 "message": str(error)}]
    rows = []
    for issue in issues:
        if isinstance(issue, Mapping):
            rows.append({"stage": issue.get("stage"), "code": issue.get("code"),
                         "field": issue.get("field"), "message": issue.get("message"),
                         "upstream": issue.get("upstream")})
        else:                                                   # pragma: no cover
            rows.append({"stage": "REGION_ENGINE", "code": "P3_ISSUE",
                         "message": str(issue)})
    return rows


def _region_rejected(issues: list[dict], polygon: list[list[int]], notes: list[dict],
                     world: Mapping[str, Any]) -> dict:
    primary = issues[0] if issues else {"stage": "REGION_ENGINE", "code": "UNKNOWN",
                                        "message": "区域编译失败"}
    code = str(primary.get("code") or "REGION_REJECTED")
    upstream = primary.get("upstream") or {}
    if code == "REGION_INCOMPLETE":
        failed = upstream.get("failed_conditions") or []
        detail = "、".join(str(item) for item in failed) or "关联未完成"
        message = ("选区无法形成完整巡检：部分货位没有可用观察位或观察位不在选区内。"
                   f"未满足条件：{detail}。")
        coverage = upstream.get("coverage") or {}
        if coverage.get("eligible_slot_ids"):
            message += " 选区内货位：" + "、".join(coverage["eligible_slot_ids"][:8])
    elif code == "POLYGON_OUTSIDE_MAP":
        message = "选区超出地图范围，已拒绝。"
    elif code == "REGION_HAS_NO_FREE_SPACE":
        message = "选区内没有可行驶自由空间，已拒绝。"
    else:
        message = str(primary.get("message") or message_or(code))  # type: ignore[arg-type]
    notes.append({"code": code, "message": message})
    return {
        "schema": REGION_SCHEMA,
        "ok": False,
        "error": code,
        "error_message": message,
        "parser": "P3_REGION_PATROL",
        "polygon_mm": [list(point) for point in polygon],
        "goals": [],
        "return_home": False,
        "require_confirmation": True,
        "may_execute": False,
        "evidence": {"world": dict(world), "issues": issues},
        "notes": notes,
    }


def message_or(code: str) -> str:
    return f"区域编译失败：{code}"


def _envelope_from_region(result: Mapping[str, Any], return_home: bool,
                          cost_matrix: Mapping[str, Any] | None,
                          context: Mapping[str, Any], granularity: str,
                          notes: list[dict], *, cached_hit: bool) -> dict:
    stations = list(result.get("stations") or [])
    eligible = list(result.get("eligible_slot_ids") or [])
    if not stations:
        return _fail("REGION_NO_STATION", "区域编译成功但没有产生观察站，无法生成巡检目标。",
                     notes)

    if granularity == "SLOT":
        goals = [{"kind": "inspection", "id": slot_id} for slot_id in eligible]
    else:
        goals = [{"kind": "station", "id": str(row["id"])} for row in stations]

    task = {
        "task_type": TASK_REGION,
        "goal_granularity": granularity,
        "stations": [{"id": str(row["id"]), "rack_id": row.get("group_id"),
                      "pose": dict(row.get("pose") or {})} for row in stations],
        "eligible_slots": eligible,
        "slot_count": len(eligible),
        "station_count": len(stations),
    }
    route = result.get("route") or {}
    if route.get("order_status") == "REFERENCE_ONLY":
        notes.append({"code": "ORDER_IS_REFERENCE_ONLY",
                      "message": "P3 的站序为欧氏参考序，不是 Nav2 实测代价最优序。"})
    notes.append({"code": "P3_COMPILE_OK",
                  "message": f"区域编译通过：{len(stations)} 个观察站，{len(eligible)} 个货位。"})
    if cached_hit:
        notes.append({"code": "REGION_CACHE_HIT", "message": "同一选区与地图的编译结果已复用。"})

    evidence = {
        "engine": "p3_offline.compile_region_patrol",
        "p3_version": result.get("p3_version"),
        "compile_id": result.get("compile_id"),
        "plan_hash": result.get("plan_hash"),
        "request_digest": result.get("request_digest"),
        "region_status": (result.get("region") or {}).get("plan_status"),
        "association": ((result.get("region") or {}).get("association") or {}).get("status"),
        "region_digest": (result.get("region") or {}).get("result_digest"),
        "map": {"map_id": (result.get("map") or {}).get("map_id"),
                "map_digest": (result.get("map") or {}).get("map_digest"),
                "snapshot_digest": (result.get("region") or {}).get("snapshot_digest")},
        "route": {"order_status": route.get("order_status"),
                  "order_source": route.get("order_source"),
                  "path_status": route.get("path_status"),
                  "total_cost_mm": route.get("total_cost_mm")},
        "diagnostics": [{"code": row.get("code"), "stage": row.get("stage")}
                        for row in result.get("diagnostics") or []][:24],
        "authorization": result.get("authorization"),
        "nav2_invoked": result.get("nav2_invoked"),
    }
    return _finalize(goals, return_home, cost_matrix, context, task, evidence, notes,
                     source="P3_REGION_PATROL")


def _finalize(goals: list[dict], return_home: bool,
              cost_matrix: Mapping[str, Any] | None, context: Mapping[str, Any],
              task: Mapping[str, Any], evidence: dict, notes: list[dict], *,
              source: str) -> dict:
    goals = _clean_goals(goals)
    order_block = None
    if cost_matrix:
        ordered = order_goals(goals, cost_matrix, return_home, context=context)
        if ordered.get("ok"):
            goals = ordered["order"]
            order_block = {key: ordered[key] for key in
                           ("method", "estimated", "navigation_cost", "total_mm",
                            "legs", "degraded", "degraded_reason", "optimal",
                            "order_unit", "order_ids", "evidence")}
            notes.extend(ordered.get("notes") or [])
        else:
            notes.append({"code": ordered.get("error") or "ORDER_FAILED",
                          "message": ordered.get("error_message") or "排序失败，保留原序。"})
    if return_home:
        home = context.get("home") or {}
        if "x_mm" in home:
            notes.append({"code": "HOME_TAIL",
                          "message": f"完成后返回 HOME（{home.get('x_mm')}, {home.get('y_mm')}）。"})
    plan = {
        "schema": PLAN_SCHEMA,
        "ok": True,
        "planner": PLANNER_VERSION,
        "source": source,
        "task": dict(task),
        "goals": goals,
        "goal_count": len(goals),
        "return_home": bool(return_home),
        "require_confirmation": True,
        "may_execute": False,
        "confirm_token": digest_integer({"goals": goals, "return_home": bool(return_home),
                                         "source": source}),
        "order": order_block,
        "evidence": evidence,
        "notes": notes,
    }
    return plan


# ---------------------------------------------------------------- ordering --
def _matrix_index(cost_matrix: Mapping[str, Any]):
    nodes = {}
    for row in cost_matrix.get("nodes") or []:
        if isinstance(row, Mapping) and row.get("id"):
            nodes[str(row["id"])] = row
    edges = {}
    for row in cost_matrix.get("edges") or []:
        if not isinstance(row, Mapping):
            continue
        source, target = row.get("from"), row.get("to")
        if not source or not target:
            continue
        if row.get("state") != "SUCCEEDED":
            continue
        cost = row.get("cost_mm")
        if not isinstance(cost, int) or cost <= 0:
            continue
        edges[(str(source), str(target))] = row
    return nodes, edges


def _matrix_trust(cost_matrix: Mapping[str, Any],
                  context: Mapping[str, Any]) -> list[str]:
    """Return the reasons the matrix cannot be treated as measured evidence."""
    problems: list[str] = []
    meta = cost_matrix.get("context") or {}
    if not meta.get("cost_epoch"):
        problems.append("COST_EPOCH_MISSING")
    if cost_matrix.get("complete") is False:
        problems.append("MATRIX_INCOMPLETE")
    catalog = _catalog(context)
    nodes, _ = _matrix_index(cost_matrix)
    for node_id, row in nodes.items():
        if not node_id.startswith("view:"):
            continue
        station = catalog["stations"].get(node_id)
        if not station:
            problems.append(f"STATION_UNKNOWN:{node_id}")
            continue
        pose = (row or {}).get("pose") or {}
        station_pose = station.get("pose") or {}
        if (pose.get("x_mm") != station_pose.get("x_mm")
                or pose.get("y_mm") != station_pose.get("y_mm")):
            problems.append(f"COST_MATRIX_STALE:{node_id}")
    return sorted(set(problems))


def order_goals(goals: Sequence[Mapping[str, Any]], cost_matrix: Mapping[str, Any],
                return_home: bool, *, context: Mapping[str, Any] | None = None) -> dict:
    """Order goals on measured path cost, or degrade to a labelled reference.

    ``NAV2_MEASURED`` requires: a ``cost_epoch``, no ``complete=false`` flag, a
    catalog-consistent node pose for every station, and a ``SUCCEEDED`` edge for
    every hop (including the terminal HOME hop when ``return_home``).
    """
    catalog = _catalog(context)
    cleaned = _clean_goals(goals)
    if not cleaned:
        return {"ok": False, "error": "GOALS_EMPTY", "error_message": "没有可排序的目标。"}
    nodes, edges = _matrix_index(cost_matrix)
    problems = _matrix_trust(cost_matrix, context or {}) if context else []
    if not nodes:
        problems.append("MATRIX_EMPTY")

    groups: list[dict] = []
    by_stop: dict[str, dict] = {}
    for goal in cleaned:
        stop = stop_of_goal(goal, catalog) if catalog else (
            goal["id"] if goal.get("kind") == "station" else None)
        if stop is None:
            problems.append(f"STOP_UNRESOLVED:{_goal_key(goal)}")
            groups.append({"stop": None, "goals": [goal]})
            continue
        if stop not in nodes:
            problems.append(f"NODE_MISSING:{stop}")
        if stop not in by_stop:
            by_stop[stop] = {"stop": stop, "goals": []}
            groups.append(by_stop[stop])
        by_stop[stop]["goals"].append(goal)

    stops = [group["stop"] for group in groups if group["stop"]]
    if len(stops) != len(set(stops)):
        problems.append("STOP_DUPLICATED")

    if return_home:
        if "HOME" not in nodes:
            problems.append("HOME_NODE_MISSING")

    if problems:
        return _reference_order(groups, cleaned, catalog, return_home, problems,
                                cost_matrix, nodes, edges)

    route = _solve_stops(stops, edges, return_home)
    if route is None:
        return _reference_order(groups, cleaned, catalog, return_home,
                                ["PATH_UNREACHABLE"], cost_matrix, nodes, edges)

    order_ids, total, legs, optimal = route
    flattened: list[dict] = []
    for stop in order_ids:
        # HOME is a terminal leg, not a goal; it carries no inspection goals.
        flattened.extend(by_stop.get(stop, {}).get("goals", []))
    meta = cost_matrix.get("context") or {}
    evidence = {
        "cost_epoch": meta.get("cost_epoch"),
        "cost_grid_digest": meta.get("cost_grid_digest"),
        "map_snapshot_digest": meta.get("map_snapshot_digest"),
        "source_ref": meta.get("source_ref"),
        "matrix_digest": digest_integer(cost_matrix),
        "edge_count": len(legs),
    }
    return {
        "ok": True,
        "order": flattened,
        "order_ids": list(order_ids),
        "method": "NAV2_MEASURED",
        "estimated": False,
        "navigation_cost": True,
        "degraded": False,
        "degraded_reason": [],
        "optimal": optimal,
        "order_unit": "STATION_STOP",
        "total_mm": total,
        "legs": legs,
        "evidence": evidence,
        "notes": [{"code": "COST_FROM_NAV2",
                   "message": f"{len(legs)} 段路径长度均来自 Nav2 ComputePathToPose 实测边。"}]
        + ([] if optimal else [{"code": "HEURISTIC_ORDER",
                                "message": "站点数超过精确求解上限，使用实测代价上的最近邻。"}]),
    }


def _solve_stops(stops: list[str], edges: Mapping[tuple[str, str], Mapping[str, Any]],
                 return_home: bool):
    """Exact Held-Karp for small stop sets, nearest neighbour above the cap."""
    if not stops:
        if return_home:
            edge = edges.get(("START", "HOME"))
            if not edge:
                return None
            legs = [_leg("START", "HOME", edge)]
            return ["HOME"], int(edge["cost_mm"]), legs, True
        return [], 0, [], True
    for index in range(len(stops)):
        if ("START", stops[index]) not in edges:
            return None
    if return_home and any((stops[i], "HOME") not in edges for i in range(len(stops))):
        return None

    if len(stops) <= MAX_EXACT_STOPS:
        return _held_karp(stops, edges, return_home)
    return _nearest_neighbour(stops, edges, return_home)


def _leg(source: str, target: str, edge: Mapping[str, Any]) -> dict:
    return {"from": source, "to": target, "cost_mm": int(edge["cost_mm"]),
            "state": edge.get("state"), "action_uuid": edge.get("action_uuid"),
            "evidence_sha256": edge.get("evidence_sha256"),
            "source_ref": edge.get("source_ref")}


def _held_karp(stops: list[str], edges: Mapping[tuple[str, str], Mapping[str, Any]],
               return_home: bool):
    n = len(stops)
    index = {stop: position for position, stop in enumerate(stops)}
    full = (1 << n) - 1
    INF = float("inf")
    cost = [[INF] * n for _ in range(1 << n)]
    parent = [[-1] * n for _ in range(1 << n)]
    for position, stop in enumerate(stops):
        edge = edges.get(("START", stop))
        if edge:
            cost[1 << position][position] = int(edge["cost_mm"])
    for mask in range(1 << n):
        for last in range(n):
            if cost[mask][last] == INF:
                continue
            for nxt in range(n):
                if mask & (1 << nxt):
                    continue
                edge = edges.get((stops[last], stops[nxt]))
                if not edge:
                    continue
                proposal = cost[mask][last] + int(edge["cost_mm"])
                if proposal < cost[mask | (1 << nxt)][nxt]:
                    cost[mask | (1 << nxt)][nxt] = proposal
                    parent[mask | (1 << nxt)][nxt] = last
    best, best_last = INF, -1
    for last in range(n):
        if cost[full][last] == INF:
            continue
        total = cost[full][last]
        if return_home:
            edge = edges.get((stops[last], "HOME"))
            if not edge:
                continue
            total += int(edge["cost_mm"])
        if total < best:
            best, best_last = total, last
    if best_last < 0:
        return None
    sequence: list[str] = []
    mask, last = full, best_last
    while last >= 0:
        sequence.append(stops[last])
        previous = parent[mask][last]
        mask ^= 1 << last
        last = previous
    sequence.reverse()
    legs = []
    previous = "START"
    for stop in sequence:
        legs.append(_leg(previous, stop, edges[(previous, stop)]))
        previous = stop
    if return_home:
        legs.append(_leg(previous, "HOME", edges[(previous, "HOME")]))
    return sequence + (["HOME"] if return_home else []), int(best), legs, True


def _nearest_neighbour(stops: list[str], edges: Mapping[tuple[str, str], Mapping[str, Any]],
                       return_home: bool):
    remaining = list(stops)
    sequence: list[str] = []
    legs: list[dict] = []
    current = "START"
    total = 0
    while remaining:
        options = [(int(edges[(current, stop)]["cost_mm"]), stop) for stop in remaining
                   if (current, stop) in edges]
        if not options:
            return None
        value, chosen = min(options)
        legs.append(_leg(current, chosen, edges[(current, chosen)]))
        total += value
        sequence.append(chosen)
        remaining.remove(chosen)
        current = chosen
    if return_home:
        edge = edges.get((current, "HOME"))
        if not edge:
            return None
        legs.append(_leg(current, "HOME", edge))
        total += int(edge["cost_mm"])
    return sequence + (["HOME"] if return_home else []), total, legs, False


def _reference_order(groups: list[dict], cleaned: list[dict],
                     catalog: Mapping[str, Any], return_home: bool,
                     reasons: list[str], cost_matrix: Mapping[str, Any],
                     nodes: Mapping[str, Any],
                     edges: Mapping[tuple[str, str], Mapping[str, Any]]) -> dict:
    """Straight-line fallback.  Explicitly not navigation cost."""
    poses = _stop_poses(nodes, catalog)
    start = (0, 0)
    remaining = [group for group in groups if group["stop"] in poses]
    for group in groups:
        if group["stop"] not in poses:
            reasons.append(f"STOP_WITHOUT_POSE:{group['stop']}")
    sequence: list[str] = []
    legs: list[dict] = []
    current, current_pose = "START", start
    total = 0.0
    while remaining:
        options = [(math.dist(current_pose, poses[group["stop"]]), index, group)
                   for index, group in enumerate(remaining)]
        distance, _, group = min(options)
        legs.append({"from": current, "to": group["stop"],
                     "cost_mm": None, "cost_basis": None,
                     "straight_line_mm": int(round(distance)), "state": "REFERENCE"})
        total += distance
        sequence.append(group["stop"])
        current_pose = poses[group["stop"]]
        current = group["stop"]
        remaining.remove(group)
    if return_home:
        distance = math.dist(current_pose, start)
        legs.append({"from": current, "to": "HOME", "cost_mm": None,
                     "cost_basis": None, "straight_line_mm": int(round(distance)),
                     "state": "REFERENCE"})
        total += distance
        sequence.append("HOME")
    ordered: list[dict] = []
    by_stop = {group["stop"]: group["goals"] for group in groups if group["stop"]}
    for stop in sequence:
        ordered.extend(by_stop.get(stop, []))
    for goal in cleaned:
        if goal not in ordered:
            ordered.append(goal)
    return {
        "ok": True,
        "order": ordered,
        "order_ids": sequence,
        "method": "REFERENCE",
        "estimated": True,
        "navigation_cost": False,
        "degraded": True,
        "degraded_reason": sorted(set(reasons)),
        "optimal": False,
        "order_unit": "STATION_STOP",
        "total_mm": int(round(total)),
        "legs": legs,
        "evidence": {"basis": "STRAIGHT_LINE_ESTIMATE",
                     "navigation_cost": False,
                     "matrix_digest": digest_integer(cost_matrix) if cost_matrix else None,
                     "degraded_reason": sorted(set(reasons))},
        "notes": [{"code": "COST_EVIDENCE_UNAVAILABLE",
                   "message": "缺少可信 Nav2 代价证据，排序降级为直线参考，未声称最优。"}],
    }


def _stop_poses(nodes: Mapping[str, Any], catalog: Mapping[str, Any]) -> dict:
    poses: dict[str, tuple[float, float]] = {}
    for node_id, row in nodes.items():
        pose = (row or {}).get("pose") or {}
        if "x_mm" in pose and "y_mm" in pose:
            poses[str(node_id)] = (float(pose["x_mm"]), float(pose["y_mm"]))
    for station_id, row in catalog["stations"].items():
        pose = row.get("pose") or {}
        if "x_mm" in pose and "y_mm" in pose:
            poses.setdefault(station_id, (float(pose["x_mm"]), float(pose["y_mm"])))
    home = catalog.get("home") or {}
    if "x_mm" in home and "y_mm" in home:
        poses["HOME"] = (float(home["x_mm"]), float(home["y_mm"]))
    poses.setdefault("START", (0.0, 0.0))
    return poses


# ---------------------------------------------------------------- sampling --
def _inventory_states(inventory: Mapping[str, Any] | None) -> tuple[dict[str, str], dict[str, dict]]:
    states: dict[str, str] = {}
    rows: dict[str, dict] = {}
    if not isinstance(inventory, Mapping):
        return states, rows
    for row in inventory.get("slots") or []:
        if not isinstance(row, Mapping) or not row.get("slot_id"):
            continue
        states[str(row["slot_id"])] = str(row.get("state") or "UNKNOWN")
        rows[str(row["slot_id"])] = dict(row)
    return states, rows


def random_goals(count: int, include_empty: bool, seed: int | None,
                 slots: Sequence[Mapping[str, Any]],
                 inventory: Mapping[str, Any] | None, *,
                 context: Mapping[str, Any] | None = None,
                 return_home: bool = False,
                 cost_matrix: Mapping[str, Any] | None = None) -> dict:
    """Seeded slot sampling; the returned ``seed`` makes it reproducible."""
    notes: list[dict] = []
    try:
        count = int(count)
    except (TypeError, ValueError):
        return _fail("COUNT_INVALID", "抽检数量必须是整数。", notes)
    if count <= 0:
        return _fail("COUNT_INVALID", "抽检数量必须大于 0。", notes)

    seed_generated = False
    if seed is None:
        seed = secrets.randbelow(2 ** 31 - 1)
        seed_generated = True
    elif not isinstance(seed, int) or isinstance(seed, bool):
        return _fail("SEED_INVALID", "随机种子必须是整数。", notes)

    states, inventory_rows = _inventory_states(inventory)
    if not include_empty and not states:
        return _fail("INVENTORY_REQUIRED",
                     "未提供库存判定，无法排除空货位；请先获取库存或允许包含空货位。", notes)

    catalog_ids = [str(row["slot_id"]) for row in slots or []
                   if isinstance(row, Mapping) and row.get("slot_id")]
    if not catalog_ids:
        return _fail("SLOT_CATALOG_EMPTY", "当前地图目录没有货位。", notes)

    excluded: list[str] = []
    candidates: list[str] = []
    for slot_id in sorted(catalog_ids):
        state = states.get(slot_id, "UNKNOWN")
        if state == "EMPTY" and not include_empty:
            excluded.append(slot_id)
            continue
        candidates.append(slot_id)
    if not candidates:
        return _fail("NO_CANDIDATE_SLOT",
                     "排除空货位后没有可选货位。", notes, excluded=excluded)
    if count > len(candidates):
        return _fail("COUNT_EXCEEDS_CANDIDATES",
                     f"抽检数量 {count} 超过可选货位 {len(candidates)} 个。", notes,
                     excluded=excluded)
    unknown = [slot_id for slot_id in candidates if states.get(slot_id, "UNKNOWN") == "UNKNOWN"]
    if unknown and not include_empty:
        notes.append({"code": "UNKNOWN_KEPT",
                      "message": f"{len(unknown)} 个货位库存未判定，按非空处理（UNKNOWN != EMPTY）。",
                      "slot_ids": unknown})

    rng = random.Random(seed)
    picked = rng.sample(candidates, count)
    if seed_generated:
        notes.append({"code": "SEED_GENERATED",
                      "message": f"未指定种子，已生成并回显 seed={seed}，可复现本次抽检。",
                      "seed": seed})

    catalog = _catalog(context)
    rows = []
    for slot_id in picked:
        slot = catalog["slots"].get(slot_id) or {}
        record = inventory_rows.get(slot_id) or {}
        rows.append({"slot_id": slot_id,
                     "rack_id": slot.get("rack_id") or slot_id.split("-")[0],
                     "level": slot.get("level"), "column": slot.get("column"),
                     "station_id": slot.get("station_id") or station_of_slot(slot_id, catalog),
                     "state": states.get(slot_id, "UNKNOWN"),
                     "sku_id": slot.get("sku_id") or record.get("sku_id") or "",
                     "sku_name": slot.get("sku_name") or ""})

    goals = [{"kind": "inspection", "id": row["slot_id"]} for row in rows]
    task = {"task_type": TASK_RANDOM, "count": count, "include_empty": bool(include_empty),
            "seed": seed, "seed_generated": seed_generated,
            "candidates": len(candidates), "excluded_empty": len(excluded),
            "picked": rows, "sample": [row["slot_id"] for row in rows]}
    evidence = {"method": "SEEDED_SAMPLE_WITHOUT_REPLACEMENT",
                "algorithm": "python-random.Random.sample",
                "seed": seed, "population": len(candidates),
                "population_slot_ids": candidates,
                "excluded_slot_ids": excluded,
                "inventory_counts": _state_counts(states, catalog_ids)}
    notes.append({"code": "SAMPLE_DRAWN",
                  "message": f"从 {len(candidates)} 个候选货位中抽取 {count} 个，seed={seed}。"})
    return _finalize(goals, return_home, cost_matrix, context or {}, task, evidence, notes,
                     source="SEEDED_SAMPLE")


def _state_counts(states: Mapping[str, str], slot_ids: Sequence[str]) -> dict:
    counts = {"OCCUPIED": 0, "EMPTY": 0, "UNKNOWN": 0}
    for slot_id in slot_ids:
        state = states.get(slot_id, "UNKNOWN")
        counts[state] = counts.get(state, 0) + 1
    return counts


# ------------------------------------------------------------ named areas --
def area_polygon(area: str, context: Mapping[str, Any], *,
                 margin_mm: int = AREA_MARGIN_MM) -> dict:
    """Bounding polygon for a named area, clamped to the map.

    The polygon only *proposes* a rectangle; membership, free space and
    reachability are decided by P3, not here.
    """
    catalog = _catalog(context)
    grid = context.get("map") or {}
    if not catalog["racks"]:
        return {"ok": False, "error": "RACKS_MISSING", "message": "地图目录没有货架。"}
    if not grid.get("occupancy"):
        return {"ok": False, "error": "MAP_MISSING", "message": "没有占用栅格。"}

    centers = {rack_id: (float((row.get("center") or {}).get("x_mm", 0)))
               for rack_id, row in catalog["racks"].items()}
    xs = sorted(centers.values())
    if area == "LEFT":
        threshold = (xs[0] + xs[-1]) / 2.0
        chosen = [rack_id for rack_id, x in centers.items() if x < threshold]
    elif area == "RIGHT":
        threshold = (xs[0] + xs[-1]) / 2.0
        chosen = [rack_id for rack_id, x in centers.items() if x >= threshold]
    elif area == "ALL":
        chosen = sorted(centers)
    else:
        return {"ok": False, "error": "AREA_UNKNOWN", "message": f"未知区域：{area}"}
    if not chosen:
        return {"ok": False, "error": "AREA_EMPTY", "message": f"{area} 区域没有货架。"}

    xs_all: list[float] = []
    ys_all: list[float] = []
    for rack_id in chosen:
        footprint = (catalog["racks"][rack_id].get("footprint") or {})
        if footprint:
            xs_all += [footprint["x_min_mm"], footprint["x_max_mm"]]
            ys_all += [footprint["y_min_mm"], footprint["y_max_mm"]]
        for slot_id, slot in catalog["slots"].items():
            if str(slot.get("rack_id")) == rack_id:
                pose = slot.get("pose") or {}
                xs_all.append(float(pose.get("x_mm", 0)))
                ys_all.append(float(pose.get("y_mm", 0)))
        station_id = station_of_rack(rack_id, catalog)
        if station_id:
            pose = (catalog["stations"][station_id].get("pose") or {})
            xs_all.append(float(pose.get("x_mm", 0)))
            ys_all.append(float(pose.get("y_mm", 0)))
    if not xs_all:
        return {"ok": False, "error": "AREA_EMPTY", "message": "该区域没有可用的几何点。"}

    resolution = float(grid.get("resolution_mm") or 50)
    map_x0 = float(grid.get("origin_x_mm") or 0)
    map_y0 = float(grid.get("origin_y_mm") or 0)
    map_x1 = map_x0 + int(grid["width"]) * resolution
    map_y1 = map_y0 + int(grid["height"]) * resolution

    def snap_down(value: float) -> int:
        return int(math.floor(value / GRID_MM) * GRID_MM)

    def snap_up(value: float) -> int:
        return int(math.ceil(value / GRID_MM) * GRID_MM)

    # Stay one cell inside the grid: a ring that touches the outermost cell edge
    # sits on P3's boundary test and would be rejected as outside the map.
    x0 = max(snap_down(min(xs_all) - margin_mm), snap_up(map_x0 + GRID_MM))
    y0 = max(snap_down(min(ys_all) - margin_mm), snap_up(map_y0 + GRID_MM))
    x1 = min(snap_up(max(xs_all) + margin_mm), snap_down(map_x1 - GRID_MM))
    y1 = min(snap_up(max(ys_all) + margin_mm), snap_down(map_y1 - GRID_MM))
    if x1 - x0 < GRID_MM or y1 - y0 < GRID_MM:
        return {"ok": False, "error": "AREA_EMPTY", "message": "区域在裁剪后为空。"}
    polygon = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    return {"ok": True, "area": area, "racks": sorted(chosen), "polygon_mm": polygon,
            "margin_mm": margin_mm,
            "notes": [{"code": "AREA_POLYGON_DERIVED",
                       "message": f"{area} 区域由 {len(chosen)} 个货架的占地外包框推导，"
                                  f"再交给 P3 判定成员与可达性。"}]}


# ------------------------------------------------------------------ entry --
def _fail(code: str, message: str, notes: list[dict], **extra: Any) -> dict:
    payload = {"schema": PLAN_SCHEMA, "ok": False, "error": code,
               "error_message": message, "goals": [], "return_home": False,
               "require_confirmation": True, "may_execute": False,
               "notes": list(notes) + [{"code": code, "message": message}],
               "evidence": {}}
    payload.update(extra)
    return payload


def plan_instruction(text: str, context: Mapping[str, Any], *,
                     cost_matrix: Mapping[str, Any] | None = None,
                     inventory: Mapping[str, Any] | None = None,
                     seed: int | None = None,
                     include_empty: bool | None = None,
                     map_document: Mapping[str, Any] | None = None,
                     scene_path: Path | None = None) -> dict:
    """Parse a sentence and plan it end to end.  Never executes anything."""
    request = parse_instruction(text, context)
    if not request.get("ok"):
        return {"schema": PLAN_SCHEMA, "ok": False, "error": request.get("error"),
                "error_message": request.get("error_message"),
                "request": request, "goals": [], "return_home": request.get("return_home", False),
                "require_confirmation": True, "may_execute": False,
                "notes": request.get("notes") or [], "evidence": {"parser": "RULES"}}

    task_type = request["task_type"]
    notes = list(request.get("notes") or [])
    return_home = bool(request["return_home"])

    if task_type == TASK_RETURN_HOME:
        task = {"task_type": TASK_RETURN_HOME, "targets": []}
        plan = _finalize([], True, None, context, task, {"parser": "RULES"}, notes,
                         source="RETURN_HOME_ONLY")
        plan["request"] = request
        return plan

    if task_type == TASK_REGION:
        derived = area_polygon(str(request["area"]), context)
        if not derived.get("ok"):
            return _fail(derived["error"], derived["message"], notes, request=request)
        plan = region_goals(derived["polygon_mm"], context, return_home=return_home,
                            cost_matrix=cost_matrix, map_document=map_document,
                            scene_path=scene_path, source="NATURAL_LANGUAGE")
        plan["request"] = request
        if not plan.get("ok"):
            plan["task"] = {"task_type": TASK_REGION, "area": derived["area"],
                            "racks": derived.get("racks"), "polygon_mm": derived["polygon_mm"]}
            return plan
        plan["task"]["area"] = derived["area"]
        plan["task"]["racks"] = derived["racks"]
        plan["task"]["polygon_mm"] = derived["polygon_mm"]
        plan["evidence"]["area"] = {"area": derived["area"], "polygon_mm": derived["polygon_mm"],
                                    "derivation": "RACK_FOOTPRINT_BBOX"}
        return plan

    if task_type == TASK_RANDOM:
        count = request.get("count")
        if count is None:
            return _fail("COUNT_MISSING", "未识别出抽检数量。", notes, request=request)
        chosen_include_empty = bool(request.get("include_empty")) if include_empty is None \
            else bool(include_empty)
        plan = random_goals(count, chosen_include_empty, seed, context.get("slots") or [],
                            inventory, context=context, return_home=return_home,
                            cost_matrix=cost_matrix)
        plan["request"] = request
        return plan

    goals = _clean_goals(request["targets"])
    goals = _validate_goals(goals, context)
    if not goals:
        return _fail("TARGET_INVALID", "目标未通过目录校验。", notes, request=request)
    task = {"task_type": task_type, "targets": [dict(g) for g in request["targets"]],
            "target_kinds": sorted({str(g["kind"]) for g in goals})}
    evidence = {"parser": "RULES", "request_digest": digest_integer(request)}
    return _finalize(goals, return_home, cost_matrix, context, task, evidence, notes,
                     source="RULE_TARGETS")


def _validate_goals(goals: Sequence[Mapping[str, Any]],
                    context: Mapping[str, Any]) -> list[dict]:
    catalog = _catalog(context)
    rows = []
    for goal in goals:
        kind = goal.get("kind")
        ident = str(goal.get("id"))
        if kind == "station" and ident in catalog["stations"]:
            rows.append({"kind": "station", "id": ident})
        elif kind == "inspection" and (ident in catalog["slots"] or ident in catalog["racks"]):
            rows.append({"kind": "inspection", "id": ident})
        elif kind == "point":
            rows.append(dict(goal))
    return rows


def handle_request(op: str, payload: Mapping[str, Any] | None,
                   context: Mapping[str, Any], *,
                   inventory: Mapping[str, Any] | None = None,
                   cost_matrix: Mapping[str, Any] | None = None,
                   map_document: Mapping[str, Any] | None = None,
                   scene_path: Path | None = None) -> dict:
    """Single dispatcher for the ``/api/w2/ai`` extension operations.

    Ops: ``parse``, ``plan``, ``region``, ``random``, ``order``, ``catalog``.
    The core adapter only has to forward the JSON body plus the live context.
    """
    payload = dict(payload or {})
    op = str(op or "")
    if op == "parse":
        return parse_instruction(payload.get("text"), context)
    if op == "plan":
        return plan_instruction(payload.get("text") or "", context,
                                cost_matrix=cost_matrix, inventory=inventory,
                                seed=payload.get("seed"),
                                include_empty=payload.get("include_empty"),
                                map_document=map_document, scene_path=scene_path)
    if op == "region":
        polygon = payload.get("polygon_mm") or payload.get("rect_mm")
        return region_goals(polygon, context,
                            return_home=bool(payload.get("return_home")),
                            cost_matrix=cost_matrix, map_document=map_document,
                            scene_path=scene_path,
                            goal_granularity=str(payload.get("goal_granularity") or "STATION"))
    if op == "random":
        return random_goals(payload.get("count"), bool(payload.get("include_empty")),
                            payload.get("seed"), context.get("slots") or [], inventory,
                            context=context, return_home=bool(payload.get("return_home")),
                            cost_matrix=cost_matrix)
    if op == "order":
        return order_goals(payload.get("goals") or [], cost_matrix or {},
                           bool(payload.get("return_home")), context=context)
    if op == "catalog":
        catalog = _catalog(context)
        return {"ok": True, "schema": PLAN_SCHEMA,
                "stations": [{"id": key, "rack_id": row.get("rack_id"),
                              "pose": row.get("pose")}
                             for key, row in sorted(catalog["stations"].items())],
                "racks": sorted(catalog["racks"]),
                "slots": sorted(catalog["slots"]),
                "home": dict(catalog["home"]),
                "examples": ["巡检 A 货架", "检查 A1 货位", "巡检 A1、B1 观察站",
                             "检查仓库左侧区域", "随机抽查 5 个货位", "巡检完成后返回 HOME"]}
    return _fail("OP_UNSUPPORTED", f"不支持的操作：{op}", [])
