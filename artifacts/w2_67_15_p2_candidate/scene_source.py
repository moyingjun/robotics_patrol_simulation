"""P2-B: scene (shelf/slot/viewpoint) validation and observation association.

The scene document is the frozen single source for semantic membership::

    {"map_offset": {"x": 2.6, "y": 0.0},
     "slots": [{"slot_id", "rack_id", "level", "reference_pose_world_m": [x,y,z]}],
     "observation_poses": [{"pose_id", "rack_id", "pose_m": [x,y,z],
                            "yaw_rad": float, "slots": [slot_id, ...]}]}

``map = world + map_offset`` is the frozen registration; every slot reference
point and observation pose is projected into the map frame through it.

Association discipline (brief P2-B):

* Region membership is decided by the slot's *reference point*, never by the
  observation pose's coordinates.  A viewpoint joins the patrol set only via
  the semantic chain region -> slot -> rack -> viewpoint; a viewpoint that
  merely happens to sit inside the polygon is NOT part of the region.
* Viewpoint -> slot association must come from the scene's explicit ``slots``
  list.  A viewpoint with a missing or empty ``slots`` list has NO reliable
  association: it is recorded as unreliable and excluded from candidacy —
  nothing is inferred from geometry.
* An eligible slot that no reliable viewpoint covers is reported
  ``UNRESOLVED`` per slot with the reasons gathered from its rack's rejected
  candidates; the plan never invents an association to fill the gap.
* Hard scene corruption (duplicate slot/viewpoint IDs, dangling references,
  malformed rows) rejects the whole request up front.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

from _upstream import region_geometry as rg
from diagnostics import PlanError, issue

_LEVEL_PREFIX = "L"


@dataclass(frozen=True)
class SceneData:
    """A validated scene, split into the reliable rows the pipeline consumes."""

    document: Mapping            # normalised copy (unreliable viewpoints get slots: [])
    unreliable_viewpoints: tuple  # (pose_id, reason_code) — association missing/empty
    scene_digest_source: dict     # integer-projected projection digest source


def _finite_list(value, length: int, name: str, field: str) -> tuple:
    if not isinstance(value, (list, tuple)) or len(value) < length:
        raise PlanError("SCENE_ROW_SHAPE", f"{name} must be a sequence of {length} numbers", field)
    for index, item in enumerate(value[:length]):
        if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(item):
            raise PlanError("SCENE_ROW_SHAPE", f"{name}[{index}] must be a finite number", field)
    return tuple(float(item) for item in value[:length])


def _level_int(value, field: str) -> int:
    if isinstance(value, int) and not isinstance(value, bool):
        return value
    if isinstance(value, str) and value.startswith(_LEVEL_PREFIX) \
            and value[len(_LEVEL_PREFIX):].isdigit():
        return int(value[len(_LEVEL_PREFIX):])
    raise PlanError("SCENE_LEVEL_SHAPE",
                    f"level must be an integer or 'L<digits>', got {value!r}", field)


def validate_scene(scene: Mapping | None, *, field: str = "/scene") -> SceneData | None:
    """Validate the scene document; ``None`` means the request has no scene."""
    if scene is None:
        return None
    if not isinstance(scene, Mapping):
        raise PlanError("SCENE_SHAPE", "scene must be a JSON object", field)

    offset = scene.get("map_offset")
    if not isinstance(offset, Mapping):
        raise PlanError("SCENE_OFFSET_SHAPE",
                        "scene.map_offset must be an object with x and y", f"{field}/map_offset")
    for key in ("x", "y"):
        value = offset.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise PlanError("SCENE_OFFSET_SHAPE",
                            f"scene.map_offset.{key} must be a finite number", f"{field}/map_offset/{key}")

    slots = scene.get("slots", [])
    if not isinstance(slots, (list, tuple)):
        raise PlanError("SCENE_SLOTS_SHAPE", "scene.slots must be an array", f"{field}/slots")
    slot_ids = set()
    slot_racks = {}
    for index, row in enumerate(slots):
        row_field = f"{field}/slots/{index}"
        if not isinstance(row, Mapping):
            raise PlanError("SCENE_ROW_SHAPE", "slot row must be an object", row_field)
        for key in ("slot_id", "rack_id", "level", "reference_pose_world_m"):
            if key not in row:
                raise PlanError("SCENE_ROW_MISSING_FIELD", f"slot row is missing {key!r}", row_field)
        slot_id, rack_id = row["slot_id"], row["rack_id"]
        if not isinstance(slot_id, str) or not slot_id:
            raise PlanError("SCENE_ID_SHAPE", "slot_id must be a non-empty string", f"{row_field}/slot_id")
        if slot_id in slot_ids:
            raise PlanError("DUPLICATE_SLOT_ID", f"slot_id {slot_id!r} appears more than once",
                            f"{row_field}/slot_id")
        if not isinstance(rack_id, str) or not rack_id:
            raise PlanError("SCENE_ID_SHAPE", "rack_id must be a non-empty string", f"{row_field}/rack_id")
        slot_ids.add(slot_id)
        slot_racks[slot_id] = rack_id
        _level_int(row["level"], f"{row_field}/level")
        _finite_list(row["reference_pose_world_m"], 3, "reference_pose_world_m",
                     f"{row_field}/reference_pose_world_m")

    viewpoints = scene.get("observation_poses", [])
    if not isinstance(viewpoints, (list, tuple)):
        raise PlanError("SCENE_VIEWPOINTS_SHAPE",
                        "scene.observation_poses must be an array", f"{field}/observation_poses")
    pose_ids = set()
    unreliable = []
    normalised_rows = []
    for index, row in enumerate(viewpoints):
        row_field = f"{field}/observation_poses/{index}"
        if not isinstance(row, Mapping):
            raise PlanError("SCENE_ROW_SHAPE", "observation pose row must be an object", row_field)
        for key in ("pose_id", "rack_id", "pose_m", "yaw_rad", "slots"):
            if key not in row:
                raise PlanError("SCENE_ROW_MISSING_FIELD",
                                f"observation pose row is missing {key!r}", row_field)
        pose_id, rack_id = row["pose_id"], row["rack_id"]
        if not isinstance(pose_id, str) or not pose_id:
            raise PlanError("SCENE_ID_SHAPE", "pose_id must be a non-empty string", f"{row_field}/pose_id")
        if pose_id in pose_ids:
            raise PlanError("DUPLICATE_VIEWPOINT_ID",
                            f"pose_id {pose_id!r} appears more than once — observation "
                            f"association would be ambiguous", f"{row_field}/pose_id")
        if not isinstance(rack_id, str) or not rack_id:
            raise PlanError("SCENE_ID_SHAPE", "rack_id must be a non-empty string", f"{row_field}/rack_id")
        pose_ids.add(pose_id)
        _finite_list(row["pose_m"], 3, "pose_m", f"{row_field}/pose_m")
        yaw = row["yaw_rad"]
        if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw):
            raise PlanError("SCENE_ROW_SHAPE", "yaw_rad must be a finite number", f"{row_field}/yaw_rad")

        members = row["slots"]
        # Association reliability: the slots list must be present, non-empty,
        # and every member must name an existing slot on the same rack.
        if not isinstance(members, (list, tuple)):
            unreliable.append((pose_id, "VIEWPOINT_ASSOCIATION_MISSING"))
            members = []
        elif not members:
            unreliable.append((pose_id, "VIEWPOINT_ASSOCIATION_EMPTY"))
        else:
            for member_index, member in enumerate(members):
                if member not in slot_ids:
                    raise PlanError("VIEWPOINT_UNKNOWN_SLOT",
                                    f"viewpoint {pose_id!r} references unknown slot {member!r}",
                                    f"{row_field}/slots/{member_index}")
                if slot_racks[member] != rack_id:
                    raise PlanError("VIEWPOINT_CROSS_RACK_SLOT",
                                    f"viewpoint {pose_id!r} (rack {rack_id!r}) references slot "
                                    f"{member!r} on rack {slot_racks[member]!r}",
                                    f"{row_field}/slots/{member_index}")
        normalised = dict(row)
        normalised["slots"] = list(members)
        normalised_rows.append(normalised)

    document = {"map_offset": dict(offset), "slots": [dict(row) for row in slots],
                "observation_poses": normalised_rows}
    if scene.get("zones_of_racks") is not None:
        document["zones_of_racks"] = dict(scene["zones_of_racks"])
    return SceneData(document=document, unreliable_viewpoints=tuple(unreliable),
                     scene_digest_source={})


def association_report(eligible, station_result, scene: SceneData | None) -> dict:
    """Resolve every eligible slot to reliable viewpoint coverage — or UNRESOLVED.

    ``station_result`` is what ``region_geometry.observation_stations`` returned
    for the reliable viewpoints; its ``assigned_slot_ids`` are the resolved
    associations.  For each unresolved slot the report lists every reliable
    rack viewpoint that could have covered it and why it was rejected, so the
    preview can show the reason instead of an invented station.
    """
    eligible_ids = [slot.slot_id for slot in eligible]
    assigned = set(station_result["assigned_slot_ids"])
    rejected = station_result["rejected_viewpoints"]

    racks_of = {}
    for slot in eligible:
        racks_of.setdefault(slot.rack_id, set()).add(slot.slot_id)
    reject_by_viewpoint = {entry["viewpoint_id"]: entry for entry in rejected}

    viewpoints_of_rack = {}
    if scene is not None:
        for row in scene.document["observation_poses"]:
            viewpoints_of_rack.setdefault(row["rack_id"], []).append(row)

    unresolved = []
    for slot_id in eligible_ids:
        if slot_id in assigned:
            continue
        rack_id = next(slot.rack_id for slot in eligible if slot.slot_id == slot_id)
        reasons = []
        for row in sorted(viewpoints_of_rack.get(rack_id, ()), key=lambda item: item["pose_id"]):
            if slot_id in row["slots"]:
                reason = reject_by_viewpoint.get(row["pose_id"])
                reasons.append({"viewpoint_id": row["pose_id"],
                                "reason": reason["reason"] if reason else "NOT_COVERING_PENDING"})
        if not reasons:
            reasons.append({"viewpoint_id": None, "reason": "NO_VIEWPOINT_FOR_RACK"})
        unresolved.append({"slot_id": slot_id, "rack_id": rack_id, "reasons": reasons})

    unreliable_ids = ({pose_id for pose_id, _ in scene.unreliable_viewpoints}
                      if scene is not None else set())
    reliable_ids = sorted(row["pose_id"] for row in
                          (scene.document["observation_poses"] if scene else [])
                          if row["pose_id"] not in unreliable_ids)
    return {
        "status": "RESOLVED" if not unresolved else "UNRESOLVED",
        "unresolved_slot_ids": [entry["slot_id"] for entry in unresolved],
        "unresolved": unresolved,
        "reliable_viewpoint_ids": reliable_ids,
        "unreliable_viewpoints": [{"pose_id": pose_id, "reason": reason}
                                  for pose_id, reason in scene.unreliable_viewpoints]
        if scene is not None else [],
    }


def association_issues(association, eligible_ids) -> list:
    """Non-fatal findings for the result document."""
    issues = []
    if eligible_ids and association["status"] == "UNRESOLVED":
        issues.append(issue("SLOT_ASSOCIATION_UNRESOLVED",
                            "eligible slots without a reliable observation association: "
                            + ", ".join(association["unresolved_slot_ids"]),
                            "/scene/observation_poses"))
    for entry in association["unreliable_viewpoints"]:
        issues.append(issue(entry["reason"],
                            f"viewpoint {entry['pose_id']!r} carries no usable slot "
                            f"association and was excluded from candidacy",
                            "/scene/observation_poses"))
    return issues
