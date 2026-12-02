"""W2.67-15-P2 offline region planner — the single entry point ``plan``.

Pipeline (all offline; no ROS, Gazebo, Nav2, no motion of any kind):

    request (schema-validated JSON)
      |  map_source.parse_map_document      P2-A  snapshot -> MapSnapshot
      |  map_source.check_frame             P2-A  request frame == snapshot frame
      |  scene_source.validate_scene        P2-B  shelves/slots/viewpoints
      |  rg.quantize_polygons               P2-A  metres -> integer mm rings
      |  map_source.check_polygons_inside_map     half-open map boundary gate
      |  rg.active_rings / rg.rasterize     P2-A  multi-ring cell mask
      |  rg.clip_free_space                 P2-A  free/safe/reachable clip
      |  rg.project_members                 P2-B  slot reference -> region
      |  rg.eligible_slots                  P2-B  secondary selectors
      |  rg.observation_stations            P2-B  semantic viewpoint association
      |  scene_source.association_report    P2-B  per-slot RESOLVED/UNRESOLVED
      |  sampling.sample                    P2-D  count/proportion, w213b
      |  costing + ordering + route         P2-C/E directed costs, order, HOME
      v
    result document + result_digest (canonical JSON, integer units only)

Reuse discipline: the geometry, canonical and sampling layers are the pinned
upstream modules loaded by ``_upstream``; this file only orchestrates them and
owns the new P2-C/P2-E cost, ordering and route layers.  Errors are raised as
``PlanError``; nothing is ever silently repaired.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Mapping

from jsonschema import Draft202012Validator

from _upstream import region_geometry as rg
from _upstream import provenance
from reused import map_contract as mc
from diagnostics import PlanError, issue, wrap_upstream
from scene_source import association_issues, association_report, validate_scene
from map_source import (check_frame, check_polygons_inside_map, parse_map_document)
from sampling import sample as sample_slots
from costing import (BASIS_ESTIMATE, CostMatrix, HOME_NODE, START_NODE,
                     euclidean_estimate_matrix, matrix_from_document)
from route import build_route, route_issues

PIPELINE_VERSION = "w26715.p2.1.0.0"
RESULT_SCHEMA = "w26715.p2.result.1"

_HERE = Path(__file__).resolve().parent
_REQUEST_SCHEMA = json.loads(
    (_HERE / "schemas" / "region_plan_request.schema.json").read_text(encoding="utf-8"))
_REQUEST_VALIDATOR = Draft202012Validator(_REQUEST_SCHEMA)

MAX_COST_NODES = 256


def _first_error(errors) -> dict:
    ordered = sorted(errors, key=lambda error: (str(error.json_path), error.message))
    error = ordered[0]
    return {"code": "REQUEST_SCHEMA_INVALID", "field": error.json_path,
            "message": error.message}


def _build_safety(spec: Mapping | None) -> rg.SafetyPolicy:
    if spec is None:
        return rg.SafetyPolicy()
    boxes = tuple(tuple(box) for box in spec.get("rack_boxes", ()))
    polygons = []
    for index, ring in enumerate(spec.get("unsafe_polygons", ())):
        try:
            normalised = rg.P1Geometry.read_polygons(
                [[{"x_mm": point[0], "y_mm": point[1]} for point in ring]],
                f"/safety/unsafe_polygons/{index}")
        except rg.P1Geometry.TaskError as error:
            first = error.issues[0]
            raise PlanError(first.code, first.message, first.field) from None
        polygons.append(tuple(normalised[0]))
    return rg.SafetyPolicy(
        footprint_radius_mm=spec.get("footprint_radius_mm", 220),
        clearance_mm=spec.get("clearance_mm", 50),
        rack_margin_mm=spec.get("rack_margin_mm", 60),
        wall_margin_mm=spec.get("wall_margin_mm", 0),
        rack_boxes=boxes,
        unsafe_polygons=tuple(polygons))


def _resolve_costs(costs: Mapping | None) -> tuple:
    """``costs`` request -> ``(mode, matrix_or_None)``.

    Absent costs default to EUCLIDEAN_ESTIMATE (labelled everywhere); mode
    NONE means the caller explicitly wants no cost data at all.
    """
    if costs is None:
        return "EUCLIDEAN_ESTIMATE", None
    mode = costs.get("mode")
    if mode == "NONE":
        return "NONE", None
    if mode == "EUCLIDEAN_ESTIMATE":
        return mode, None          # built later, over the actual plan nodes
    if mode == "MATRIX":
        matrix = matrix_from_document(costs)
        if len(matrix.nodes) > MAX_COST_NODES:
            raise PlanError("COST_NODES_LIMIT",
                            f"at most {MAX_COST_NODES} cost nodes are supported",
                            "/costs/nodes")
        return mode, matrix
    raise PlanError("COSTS_MODE_INVALID",
                    "costs.mode must be EUCLIDEAN_ESTIMATE, MATRIX or NONE", "/costs/mode")


def _matrix_for_request(mode, matrix, stations, start_pose, home_pose, end_policy):
    """Build/complete the matrix over the plan's own node set."""
    station_ids = [station["id"] for station in stations]
    if mode == "MATRIX":
        return matrix
    if mode == "NONE":
        return None
    # EUCLIDEAN_ESTIMATE over exactly the nodes this plan can use.
    pose_by_id = {}
    if start_pose is not None:
        pose_by_id[START_NODE] = start_pose
    for station in stations:
        pose_by_id[station["id"]] = station["pose"]
    if end_policy == "HOME" and home_pose is not None:
        pose_by_id[HOME_NODE] = home_pose
    if not pose_by_id:
        return CostMatrix((), {}, basis=BASIS_ESTIMATE)
    return euclidean_estimate_matrix(pose_by_id)


def _map_identity(snapshot, view) -> dict:
    info = snapshot.info
    return {
        "frame_id": info.frame_id,
        "width": info.width,
        "height": info.height,
        "resolution_um": int(round(info.resolution * 1_000_000)),
        "origin_x_um": int(round(info.origin_x * 1_000_000)),
        "origin_y_um": int(round(info.origin_y * 1_000_000)),
        "origin_yaw_urad": int(round(info.origin_yaw * 1_000_000)),
        "grid_epoch": view.cost_epoch,
        "has_cost_grid": view.cost is not None,
    }


def _input_digest(snapshot, scene, request_core) -> str:
    from reused import P1Canonical
    scene_projection = {"map_offset": None if scene is None else
                        [int(round(scene.document["map_offset"]["x"] * rg.MM)),
                         int(round(scene.document["map_offset"]["y"] * rg.MM))]}
    body = {
        "snapshot_digest": snapshot_digest(snapshot),
        "scene_offset_mm": scene_projection["map_offset"],
        "request": request_core,
    }
    return P1Canonical.sha256_ref(P1Canonical.canonical_json(body))


def snapshot_digest(snapshot) -> str:
    """Bind grid geometry + occupancy + cost bytes + epoch into one digest."""
    info = snapshot.info
    import hashlib
    header = (f"w26715.p2.snapshot.v1|{info.width}x{info.height}"
              f"|{info.resolution:.9f}|{info.origin_x:.9f}"
              f"|{info.origin_y:.9f}|{info.origin_yaw:.9f}|{info.frame_id}")
    digest = hashlib.sha256(header.encode("utf-8"))
    digest.update(bytes((value & 0xFF) for value in snapshot.occupancy))
    if snapshot.cost is not None:
        digest.update(b"|cost|" + bytes(snapshot.cost))
    if snapshot.cost_epoch:
        digest.update(b"|epoch|" + snapshot.cost_epoch.encode("utf-8"))
    return "sha256:" + digest.hexdigest()


def _visit_spec(request: Mapping) -> dict:
    visit = request.get("visit")
    if visit is None:
        return {"mode": "OPTIMIZE", "fixed_order": [], "precedence": []}
    return {"mode": visit["mode"],
            "fixed_order": [str(item) for item in visit.get("fixed_order", ())],
            "precedence": [[str(item) for item in pair]
                           for pair in visit.get("precedence", ())]}


def plan(request: Mapping) -> dict:
    """Plan one region patrol preview from a validated request document."""
    errors = list(_REQUEST_VALIDATOR.iter_errors(request))
    if errors:
        first = _first_error(errors)
        raise PlanError(first["code"], first["message"], first["field"])
    if not isinstance(request, Mapping):
        raise PlanError("REQUEST_SHAPE", "request must be a JSON object", "")

    # --- P2-A: map snapshot and frame -------------------------------------
    snapshot = parse_map_document(request["map"])
    check_frame(request.get("frame", "map"), snapshot)
    view = snapshot.view()

    # --- P2-B: scene -------------------------------------------------------
    scene = validate_scene(request.get("scene"))

    # --- P2-A: polygons ----------------------------------------------------
    try:
        quantized = rg.quantize_polygons(request["polygons"])
    except rg.RegionError as error:
        raise wrap_upstream(error) from None
    check_polygons_inside_map(quantized.rings, snapshot)
    cell_mm2 = int(round((snapshot.info.resolution * rg.MM) ** 2))
    try:
        active = rg.active_rings(tuple(tuple(ring) for ring in quantized.rings),
                                 min_area_mm2=cell_mm2 + 1)
    except rg.RegionError as error:
        raise wrap_upstream(error) from None
    try:
        mask = rg.rasterize(active, snapshot.info, version=1)
    except rg.RegionError as error:
        raise wrap_upstream(error) from None

    start = request.get("start")
    start_mm = (start["x_mm"], start["y_mm"]) if start is not None else None
    try:
        clipped = rg.clip_free_space(mask, view, start_mm=start_mm,
                                     safety=_build_safety(request.get("safety")))
    except rg.RegionError as error:
        raise wrap_upstream(error) from None
    unreachable = any(value == rg.INSIDE_DISCONNECTED for value in clipped.reasons.values())
    if clipped.free_cell_count == 0 and not unreachable:
        raise PlanError("REGION_HAS_NO_FREE_SPACE",
                        "no polygon cell survived the free-space clip",
                        "/polygons")

    # --- P2-B: membership, eligibility, association ------------------------
    issues = []
    if clipped.free_cell_count == 0 and unreachable:
        issues.append(issue("REGION_UNREACHABLE_FROM_START",
                            "every safe free cell of the region is outside the start "
                            "pose's free component", "/start"))
    if clipped.components and len(clipped.components) > 1 and clipped.free_cell_count:
        issues.append(issue("REGION_SPLIT",
                            f"{len(clipped.components)} separated free components", "/polygons"))

    registration = None
    membership = {"member_slot_ids": [], "outside_slot_ids": [],
                  "boundary_hit_slot_ids": [], "member_count": 0}
    eligibility = None
    eligible_slots = []
    if scene is not None:
        registration = rg.Registration.from_scene(scene.document)
        try:
            slots = rg.slots_from_scene(
                scene.document, registration,
                zone_of_rack=scene.document.get("zones_of_racks"))
        except (KeyError, ValueError) as error:
            raise PlanError("SCENE_SLOT_PROJECT_FAILED", str(error), "/scene/slots") from None
        member_report = rg.project_members(slots, mask, active)
        membership = {
            "member_slot_ids": sorted(member_report["member_ids"]),
            "outside_slot_ids": sorted(member_report["outside"]),
            "boundary_hit_slot_ids": sorted(member_report["boundary_hit_slot_ids"]),
            "member_count": len(member_report["member_ids"]),
        }
        selectors = rg.ScopeSelectors.from_scope(request.get("scope") or {})
        try:
            eligibility = rg.eligible_slots(member_report["members"], selectors)
        except rg._ManyRegionErrors as bundle:
            first = bundle.issues[0]
            raise PlanError(first.code, first.message, first.field) from None
        eligible_slots = list(eligibility["eligible"])
        if not eligible_slots:
            issues.append(issue("NO_CATALOG_MEMBER",
                                "region contains free space but no eligible catalog slot "
                                "reference point", "/scope"))
    else:
        issues.append(issue("NO_CATALOG_MEMBER",
                            "no scene was supplied; only the geometry result is available",
                            "/scene"))

    reliable_rows, association = [], None
    stations_result = {"stations": [], "uncovered_slot_ids": [],
                       "rejected_viewpoints": [], "assigned_slot_ids": frozenset()}
    if scene is not None and eligible_slots:
        unreliable_ids = {pose_id for pose_id, _ in scene.unreliable_viewpoints}
        reliable_rows = [row for row in scene.document["observation_poses"]
                         if row["pose_id"] not in unreliable_ids]
        viewpoints_source = {"map_offset": scene.document["map_offset"],
                             "slots": scene.document["slots"],
                             "observation_poses": reliable_rows}
        viewpoints = rg.viewpoints_from_scene(viewpoints_source, registration)
        try:
            stations_result = rg.observation_stations(
                eligible_slots, viewpoints, clipped,
                viewpoint_scope=request.get("viewpoint_scope", "INSIDE_ONLY"),
                checks=tuple(request.get("checks", ())))
        except rg.RegionError as error:
            raise wrap_upstream(error) from None
        association = association_report(eligible_slots, stations_result, scene)
        issues.extend(association_issues(association, [slot.slot_id for slot in eligible_slots]))

    stations = [dict(station) for station in stations_result["stations"]]

    # --- P2-D: deterministic sampling --------------------------------------
    sampling = None
    occurrences = [{"id": "slot:" + slot.slot_id, "slot_id": slot.slot_id}
                   for slot in eligible_slots]
    sample_spec = request.get("sample")
    if sample_spec is not None:
        if not eligible_slots:
            raise PlanError("EMPTY_POPULATION",
                            "no eligible slot survived filtering; nothing to sample",
                            "/sample")
        sampling = sample_slots([slot.slot_id for slot in eligible_slots], sample_spec)
        occurrences = list(sampling["occurrences"])
        drawn = {occurrence["slot_id"] for occurrence in occurrences}
        # Stations are re-derived against the drawn occurrences only: a station
        # for a slot nobody drew is not part of this preview.
        if scene is not None and drawn:
            drawn_slots = [slot for slot in eligible_slots if slot.slot_id in drawn]
            stations_result = rg.observation_stations(
                drawn_slots, viewpoints, clipped,
                viewpoint_scope=request.get("viewpoint_scope", "INSIDE_ONLY"),
                checks=tuple(request.get("checks", ())))
            stations = [dict(station) for station in stations_result["stations"]]
            association = association_report(drawn_slots, stations_result, scene)
            issues = [item for item in issues
                      if item["code"] not in ("SLOT_ASSOCIATION_UNRESOLVED",)]
            issues.extend(association_issues(
                association, [slot.slot_id for slot in drawn_slots]))
        for station in stations:
            station["occurrence_ids"] = [occurrence["id"] for occurrence in occurrences
                                         if occurrence["slot_id"] in station["slot_ids"]]

    # --- P2-C/E: costs, ordering, route ------------------------------------
    costs_mode, matrix = _resolve_costs(request.get("costs"))
    home = request.get("home")
    end_policy = request.get("end_policy") or ("HOME" if home is not None else "STAY")
    visit = _visit_spec(request)
    route = None
    if stations:
        matrix = _matrix_for_request(costs_mode, matrix, stations, start, home, end_policy)
        route = build_route(matrix, stations, mode=visit["mode"],
                            fixed_order=visit["fixed_order"],
                            precedence=visit["precedence"],
                            start_pose=start, home_pose=home,
                            end_policy=end_policy)
        issues.extend(route_issues(route))
    elif eligible_slots:
        issues.append(issue("ROUTE_NOT_BUILT",
                            "no observation station was produced, so no route preview "
                            "exists", "/route"))

    # --- plan status --------------------------------------------------------
    plan_status = _plan_status(clipped, unreachable, eligible_slots, stations,
                               association, route, sampling, scene)

    # --- result document ----------------------------------------------------
    result = {
        "schema": RESULT_SCHEMA,
        "pipeline_version": PIPELINE_VERSION,
        "offline_only": True,
        "nav2_invoked": False,
        "authorization": "NONE",
        "plan_status": plan_status,
        "upstream": provenance(),
        "map": _map_identity(snapshot, view),
        "snapshot_digest": snapshot_digest(snapshot),
        "input_digest": _input_digest(snapshot, scene, {
            "frame": request.get("frame", "map"),
            "polygons_mm": quantized.documents,
            "scope": request.get("scope") or {},
            "viewpoint_scope": request.get("viewpoint_scope", "INSIDE_ONLY"),
            "checks": list(request.get("checks", ())),
            "safety": _safety_echo(request.get("safety")),
            "start": start, "home": home,
            "end_policy": end_policy,
            "sample": _sample_echo(sample_spec),
            "visit": visit,
            "costs_mode": costs_mode,
        }),
        "normalized_polygons": quantized.documents,
        "dropped_rings": list(active.dropped_rings),
        "region": clipped.summary(),
        "membership": membership,
        "eligibility": None if eligibility is None else {
            "eligible_slot_ids": sorted(eligibility["eligible_ids"]),
            "dropped_by_selector": sorted(eligibility["dropped_by_selector"]),
            "whole_site": eligibility["whole_site"],
        },
        "association": association,
        "stations": stations,
        "rejected_viewpoints": [dict(entry) for entry in stations_result["rejected_viewpoints"]],
        "sampling": sampling,
        "occurrences": occurrences,
        "route": route,
        "cost_source": {"EUCLIDEAN_ESTIMATE": "EUCLIDEAN_ESTIMATE",
                        "MATRIX": "EXTERNAL_MATRIX",
                        "NONE": "UNAVAILABLE"}[costs_mode],
        "issues": issues,
    }
    from reused import P1Canonical
    body = {key: value for key, value in result.items() if key != "result_digest"}
    result["result_digest"] = P1Canonical.sha256_ref(P1Canonical.canonical_json(body))
    return result


def _safety_echo(spec: Mapping | None) -> dict:
    if spec is None:
        return {"footprint_radius_mm": 220, "clearance_mm": 50, "rack_margin_mm": 60}
    return {key: (list(value) if key == "rack_boxes" else
                  ([[list(point) for point in ring] for ring in value]
                   if key == "unsafe_polygons" else value))
            for key, value in sorted(spec.items())}


def _sample_echo(spec: Mapping | None) -> dict | None:
    if spec is None:
        return None
    return {key: spec[key] for key in sorted(spec)}


def _plan_status(clipped, unreachable, eligible_slots, stations, association,
                 route, sampling, scene) -> str:
    if clipped.free_cell_count == 0 and unreachable:
        return "UNRESOLVED"
    if not eligible_slots:
        return "UNRESOLVED"
    if not stations:
        return "UNRESOLVED"
    resolved_all = association is None or association["status"] == "RESOLVED"
    route_solved = route is None or route["route_status"] == "SOLVED"
    if resolved_all and route_solved:
        return "SOLVED"
    return "PARTIAL"
