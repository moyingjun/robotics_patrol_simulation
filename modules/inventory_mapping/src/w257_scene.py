#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 scene model — rotation-aware, built from config/scene_resolved.json.

This is the only scene-specific glue of the perception chain.  Everything else
is imported unchanged:
  * B2-A  detector.py            geometric rectangle detector
  * B2-B  roi_mapper.py          camera model, project/ray helpers, refine_pose
  * B2-E  b2e_core.py            slot-volume ROI + conservative assignment
  * W2.50 perception.py          ArUco marker backend

W2.55's SceneW255 hard-coded racks with yaw = 0 and west-facing markers.  W2.57
has two rack rows facing each other (yaw = +/-90 deg), so every world pose,
slot volume, marker plate and corner pair comes from the resolved scene file
written by tools/build_scene_w257.py.  No geometry is recomputed here.

Frames: the resolved file is in the Gazebo world frame already
(design origin == world origin); `origin` stays accepted for interface
compatibility but must stay (0,0,0) for this scene.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ART = W257.parent
RESOLVED = W257 / 'config' / 'scene_resolved.json'
PLAN = W257 / 'design' / 'plan_w257.yaml'

for _p in (ART / 'vision_regions' / 'tools', ART / 'vision_integration' / 'src',
           ART / 'vision_pipeline' / 'vision', ART / 'opencv_pipeline' / 'src'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import roi_mapper as b2b          # noqa: E402

CAM_FWD_M = b2b.CAM_FWD_M         # 0.08
CAM_Z_M = b2b.CAM_Z_M             # 0.567 (calibrated)
CAM_W, CAM_H = b2b.CAM_W, b2b.CAM_H
HFOV = 1.1


def load_resolved(path=RESOLVED):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def camera_matrix():
    fx = (CAM_W / 2.0) / math.tan(HFOV / 2.0)
    return np.array([[fx, 0, CAM_W / 2.0], [0, fx, CAM_H / 2.0], [0, 0, 1]],
                    dtype=np.float64), fx


def camera_from_robot(pose_xy_yaw, z=CAM_Z_M):
    x, y, yaw = pose_xy_yaw
    return (x + CAM_FWD_M * math.cos(yaw), y + CAM_FWD_M * math.sin(yaw), z, yaw)


class SceneW257:
    """Same surface as roi_mapper.SceneModel, built from the resolved scene."""

    def __init__(self, resolved=None, origin=(0.0, 0.0, 0.0), occluder_scenario=None):
        self.rc = resolved or load_resolved()
        if any(abs(v) > 1e-9 for v in origin):
            raise SystemExit('W2.57 resolved scene is in the world frame; origin must be 0')
        self.K, self.fx = camera_matrix()
        self.room = self.rc['room']
        self.rack_catalog = {r['rack_id']: r for r in self.rc['racks']}
        self.catalog = {'bins': self.rc['bins'], 'skus': []}

        self.slots = {}
        for s in self.rc['slots']:
            self.slots[s['slot_id']] = {
                'slot_id': s['slot_id'], 'rack_id': s['rack_id'],
                'level': s['level'], 'column': s['column'],
                'facade_id': f"{s['rack_id']}_front",
                'level_index': int(s['level'][1]) - 1,
                'reference_pose_world_m': list(s['reference_pose_world_m']),
                'volume_min_world_m': list(s['volume_min_world_m']),
                'volume_max_world_m': list(s['volume_max_world_m']),
                'front_normal_world': list(s['front_normal_world']),
                'deck_top_z_m': s['deck_top_z_m'],
                'placard_marker_id': s['placard_marker_id'],
                'observation_pose_id': None,
            }
        self.slots_by_rack = {}
        for sid, s in self.slots.items():
            self.slots_by_rack.setdefault(s['rack_id'], []).append(s)
        self.observation_poses = {o['pose_id']: o for o in self.rc['observation_poses']}
        for o in self.rc['observation_poses']:
            for sid in o['slots']:
                self.slots[sid]['observation_pose_id'] = o['pose_id']

        self.racks = {}
        for rid, r in self.rack_catalog.items():
            self.racks[rid] = {'name': rid, 'pose': list(r['pose_world_m']),
                               'yaw': r['yaw_rad'], 'size': [1.0, 2.40, 1.34],
                               'levels': 2}

        self.solids = []
        self.bins_world = {b['object_id']: b for b in self.rc['bins']}
        for s in self.rc['solids']:
            self.solids.append((tuple(s['aabb_min']), tuple(s['aabb_max']), s['name']))
        self.mins = np.array([s[0] for s in self.solids], dtype=np.float64)
        self.maxs = np.array([s[1] for s in self.solids], dtype=np.float64)
        self.markers = {int(k): v for k, v in self.rc['markers'].items()}

        # Static obstructions of the RUNNING scenario (SCN-D's pallet stack),
        # used only to measure how much of a slot's opening the camera can
        # actually see.  The identity table (rc['markers']) stays the reference
        # scene, so a misplaced bin is discovered, never assumed.
        self.occluders = self._build_occluders(occluder_scenario)
        self.struct_solids = ([x for x in self.solids if not x[2].endswith(':bin')]
                              + self.occluders)
        self.struct_mins = np.array([s[0] for s in self.struct_solids], dtype=np.float64)
        self.struct_maxs = np.array([s[1] for s in self.struct_solids], dtype=np.float64)

    def _build_occluders(self, scenario_id):
        if not scenario_id:
            return []
        scenes = yaml.safe_load(PLAN.read_text(encoding='utf-8'))
        row = next((s for s in scenes['scenarios']
                    if s['scenario_id'] == scenario_id), None)
        out = []
        for o in (row or {}).get('occluders') or []:
            px, py, pz = o['pose_m']
            sx, sy, sz = o['size_m']
            out.append(((px - sx / 2.0, py - sy / 2.0, pz - sz / 2.0),
                        (px + sx / 2.0, py + sy / 2.0, pz + sz / 2.0),
                        f'occluder:{o["id"]}'))
        return out

    # --------------------------------------------------------------- solids --
    def slot_visible_fraction(self, slot_id, cam, n=5):
        """Fraction of the slot opening the camera can see (ray/AABB, B2-B).

        Samples 1 cm in front of the opening plane (the face the slot's
        front_normal points to), over the middle 80 % of the opening so the
        rack posts at the bay edges do not count as obstruction.  Only rack
        structure is tested; bins are not obstructions of the bay.
        """
        s = self.slots[slot_id]
        lo, hi = s['volume_min_world_m'], s['volume_max_world_m']
        nrm = s['front_normal_world']
        axis = 0 if abs(nrm[0]) > 0.5 else 1
        sign = 1.0 if nrm[axis] > 0 else -1.0
        lat = 1 - axis
        plane = (hi[axis] + 0.01) if sign > 0 else (lo[axis] - 0.01)
        origin = np.asarray(cam[:3], dtype=np.float64)
        seen = 0
        for i in range(n):
            for j in range(n):
                p = np.zeros(3)
                p[axis] = plane
                p[lat] = lo[lat] + (hi[lat] - lo[lat]) * (0.1 + 0.8 * (i + 0.5) / n)
                p[2] = lo[2] + (hi[2] - lo[2]) * (0.1 + 0.8 * (j + 0.5) / n)
                if not b2b.ray_hits_solids(origin, p, self.struct_mins, self.struct_maxs):
                    seen += 1
        return seen / float(n * n)

    # -------------------------------------------------------------- markers --
    def marker_corners_world(self, marker_id):
        """[TL, TR, BR, BL] as seen from the face's outward side.

        right = up x outward (up = +z); the same convention B2-B's refine_pose
        pairs with the detector's corner order.
        """
        m = self.markers[marker_id]
        x, y, z = m['pattern_center_world']
        h = m['size_m'] / 2.0
        rx, ry = m['right_world'][0], m['right_world'][1]
        return [(x - rx * h, y - ry * h, z + h),
                (x + rx * h, y + ry * h, z + h),
                (x + rx * h, y + ry * h, z - h),
                (x - rx * h, y - ry * h, z - h)]


# ------------------------------------------------------------------ slots ROI --
def slot_bin_box(scene, slot):
    """Hypothetical tote in `slot`, 2 cm off every volume face."""
    lo, hi = slot['volume_min_world_m'], slot['volume_max_world_m']
    e = 0.02
    return [(x, y, z) for x in (lo[0] + e, hi[0] - e)
            for y in (lo[1] + e, hi[1] - e) for z in (lo[2] + e, hi[2] - e)]


class CoreW257:
    """b2e_core's assignment maths with the W2.57 slot volumes."""

    def __init__(self, core_module):
        self.core = core_module
        self.core.apply_b2a_merge_patch()

    def slot_rois(self, scene, cam, w=CAM_W, h=CAM_H):
        out = {}
        for slot_id, slot in sorted(scene.slots.items()):
            box = slot_bin_box(scene, slot)
            hull = self.core.project_convex(box, cam, scene.K, w, h)
            if hull is None:
                continue
            cx = sum(p[0] for p in box) / len(box)
            cy = sum(p[1] for p in box) / len(box)
            cz = sum(p[2] for p in box) / len(box)
            raw = [b2b.project_cam(b2b.to_camera(p, cam), scene.K) for p in box]
            in_frame = all(pr is not None and 0.0 <= pr[0] <= w and 0.0 <= pr[1] <= h
                           for pr in raw)
            out[slot_id] = {
                'slot_id': slot_id, 'rack_id': slot['rack_id'],
                'facade_id': slot['facade_id'], 'in_frame': bool(in_frame),
                'distance_m': round(math.dist((cx, cy, cz), cam[:3]), 3),
                'poly_px': [[round(float(x), 2), round(float(y), 2)] for x, y in hull],
                'area_px': round(self.core.poly_area(hull), 1),
                'bbox_px': [round(float(min(p[0] for p in hull)), 2),
                            round(float(min(p[1] for p in hull)), 2),
                            round(float(max(p[0] for p in hull)), 2),
                            round(float(max(p[1] for p in hull)), 2)],
            }
        return out

    def assign_slot(self, bbox, rois):
        return self.core.assign_slot(bbox, rois)
