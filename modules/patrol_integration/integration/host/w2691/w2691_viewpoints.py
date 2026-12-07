#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.1 candidate — geometry-scored backup viewpoints (offline, pure).

Why
---
The baseline `station_alternates()` returns two fixed ±0.54 m lateral offsets
per station.  Evidence from w26717b_20261204T044331/044942 shows both failure
modes these offsets cannot see:

  * at the nominal pose the slot ROI is in frame and structurally visible but
    a *dynamic obstacle* hides the marker (A2-L2-C2 unoccluded visibility 0.2);
  * at the LEFT backup the marker decodes at 82.9 px but the slot ROI leaves
    the frame (in_frame=False), so the evidence is discarded.

This module scores candidate poses with the same geometry the perception
node uses (w257_scene.slot_rois + slot_visible_fraction) plus optional dynamic
AABB occluders, and returns a deterministic ranking.  It never navigates; the
caller still runs the frozen preview/confirm chain.

The scene wrapper is injected, so the module itself has no ROS/cv2 imports and
can be unit-tested with a tiny fake scene.
"""
from __future__ import annotations

import math

MAX_RANGE_M = 4.6          # same bound as decidable_slots / inventory rules
VIS_FLOOR = 0.9            # inventory EMPTY rule; usable-view floor


def _range_and_frame(roi):
    if not roi:
        return False, None
    return bool(roi.get("in_frame")), roi.get("distance_m")


def evaluate_pose(scene, x, y, yaw, slot_ids, occluders=None):
    """Per-slot decidability proxy for one pose.

    `scene` must expose camera_from_robot / slot_rois / slot_visible_fraction
    (SceneW257 does).  `occluders` is a list of (aabb_min, aabb_max) tuples.
    """
    cam = scene.camera_from_robot((x, y, yaw))
    rois = scene.slot_rois(cam)
    out = {}
    for sid in slot_ids:
        in_frame, distance = _range_and_frame(rois.get(sid))
        visible = scene.slot_visible_fraction(sid, cam)
        if occluders:
            visible = scene.visible_with_occluders(sid, cam, occluders)
        out[sid] = {"in_frame": in_frame, "distance_m": distance,
                    "visible_fraction": round(float(visible), 3)}
    return out


def usable(evaluation):
    """A slot contributes evidence only if all four conditions hold."""
    return (evaluation["in_frame"]
            and evaluation["distance_m"] is not None
            and evaluation["distance_m"] <= MAX_RANGE_M
            and evaluation["visible_fraction"] >= VIS_FLOOR)


def gain(evaluation):
    return sum(1 for row in evaluation.values() if usable(row))


def candidate_poses(nominal_x, nominal_y, nominal_yaw, *,
                    lateral=(0.0, -0.54, 0.54, -1.0, 1.0),
                    forward=(-0.7, -0.35, 0.0, 0.35, 0.7),
                    yaw_offsets_deg=(0.0, -15.0, 15.0)):
    """Deterministic grid around the nominal observation pose.

    Lateral is applied in the robot frame (left/right of the facing direction),
    forward along it.  The list is ordered by distance from nominal so a tie
    prefers the nearest change.
    """
    poses = []
    cos_y, sin_y = math.cos(nominal_yaw), math.sin(nominal_yaw)
    for fwd in forward:
        for lat in lateral:
            x = nominal_x + cos_y * fwd - sin_y * lat
            y = nominal_y + sin_y * fwd + cos_y * lat
            for deg in yaw_offsets_deg:
                poses.append({"x": round(x, 4), "y": round(y, 4),
                              "yaw": round(nominal_yaw + math.radians(deg), 5),
                              "offset_m": round(math.hypot(fwd, lat), 3),
                              "yaw_delta_deg": deg,
                              "pose_id": f"f{fwd:+.2f}_l{lat:+.2f}_y{deg:+.0f}"})
    poses.sort(key=lambda p: (p["offset_m"], abs(p["yaw_delta_deg"]), p["pose_id"]))
    return poses


def rank_viewpoints(scene, slot_ids, poses, *, occluders=None,
                    min_gain=1, min_offset_m=0.20, current_gain=None):
    """Score every pose; return those that add evidence, best first.

    Poses with gain < `min_gain` are dropped, which is what prevents the
    baseline's wasted LEFT/RIGHT trips (A2 LEFT gain for the unresolved slot
    was 0 because the ROI left the frame).

    Poses closer than `min_offset_m` to the failed nominal pose are also
    dropped: re-observing from the same place is exactly what the primary
    window already did, so it is not a backup.

    When `current_gain` is given, only poses that strictly beat it are kept:
    moving must buy evidence, otherwise the caller should stay put.  If it is
    None, the gain at the nominal (offset 0) pose is measured from `poses`
    when that pose exists, else 0.
    """
    if current_gain is None:
        current_gain = 0
        for pose in poses:
            if pose["offset_m"] == 0.0:
                ev0 = evaluate_pose(scene, pose["x"], pose["y"], pose["yaw"],
                                    slot_ids, occluders=occluders)
                current_gain = gain(ev0)
                break
    ranked = []
    for pose in poses:
        if pose["offset_m"] < min_offset_m:
            continue
        ev = evaluate_pose(scene, pose["x"], pose["y"], pose["yaw"],
                           slot_ids, occluders=occluders)
        g = gain(ev)
        if g < min_gain or g <= current_gain:
            continue
        ranked.append({**pose, "gain": g, "slots": ev})
    ranked.sort(key=lambda row: (-row["gain"], row["offset_m"],
                                 abs(row["yaw_delta_deg"]), row["pose_id"]))
    return ranked


def choose_backup(scene, slot_ids, poses, *, occluders=None, min_gain=1,
                  max_reach_m=1.6, min_offset_m=0.20, current_gain=None):
    """First ranked pose inside the reach budget, or None (do not move)."""
    for row in rank_viewpoints(scene, slot_ids, poses, occluders=occluders,
                               min_gain=min_gain, min_offset_m=min_offset_m,
                               current_gain=current_gain):
        if row["offset_m"] <= max_reach_m:
            return row
    return None
