#!/usr/bin/env python3
"""W2.54-B2-F — live vision pipeline (pure Python, no ROS).

Reuses, without modifying:
  * B2-A  artifacts/w2_54_b2_a_opencv/src/detector.py       (geom_rect tote detector)
  * B2-B  artifacts/w2_54_b2_b_roi/tools/roi_mapper.py       (SceneModel, camera model,
                                                              ray occlusion, ArUco refine)
  * B2-E  artifacts/w2_54_b2_e_integration/src/b2e_core.py   (merge patch, slot volume ROI,
                                                              7 m association rules)
  * W2.50 artifacts/w2_50/vision/perception.py               (ArUco marker backend)

What this module adds is only the live glue: a robot pose sampled from ROS TF at the
image timestamp is converted once into the B2-B camera frame; every frame then runs
marker decode -> gated refinement -> B2-A detection -> slot-volume projection ->
conservative slot assignment, and returns one JSON-able record plus an overlay.

No ground truth is read here.  Ground truth is used only afterwards by score_live.py.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parents[1]           # artifacts/w2_54_b2_f_live
ROOT = HERE.parents[1]                               # project root
ART = ROOT / 'artifacts'
B2A = ART / 'w2_54_b2_a_opencv'
B2B = ART / 'w2_54_b2_b_roi'
B2E = ART / 'w2_54_b2_e_integration'
W50 = ART / 'w2_50'

for _p in (B2A / 'src', B2B / 'tools', B2E / 'src', W50 / 'vision'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import b2e_core as core                       # noqa: E402
import detector as b2a                        # noqa: E402
import roi_mapper as b2b                      # noqa: E402
from perception import detect_markers         # noqa: E402

# map = world + (7.2, 4.6)  (W2.44 SLAM anchoring, unchanged since)
MAP_OFFSET = (7.2, 4.6)

# Refinement acceptance gate — copied unchanged from
# artifacts/w2_54_b2_e_integration/src/run_b2e.py (REFINE_*).  Kept as literals so
# this module does not depend on the B2-E runner script.
REFINE_MAX_RMS_PX = 5.0
REFINE_MAX_DXY_M = 0.60
REFINE_MAX_DYAW_RAD = 0.20
REFINE_MIN_BEST_MARKER_PX = 20.0

MIN_MARKER_SIDE_PX = 12.0     # same floor as B2-B load_detections_for
VISIBLE_MIN = 3               # >=3 of 5 bay samples unoccluded => slot visible


def robot_pose_from_map(map_x, map_y, yaw):
    """TF map->base_footprint -> B2-B world footprint pose."""
    return (map_x - MAP_OFFSET[0], map_y - MAP_OFFSET[1], yaw)


class LivePipeline:
    def __init__(self, params_path=None, refine=True):
        core.apply_b2a_merge_patch()          # B2-E narrow-strip merge fix, in-process
        self.scene = b2b.SceneModel()
        self.params = b2a.load_params(params_path or (B2A / 'config/params_v3.json'))
        self.refine_enabled = bool(refine)

    # ------------------------------------------------------------- markers --
    def detect_markers(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        out = []
        for d in detect_markers(gray):
            if d['side_px'] < MIN_MARKER_SIDE_PX:
                continue
            out.append({
                'marker_id': int(d['id']),
                'side_px': round(float(d['side_px']), 2),
                'center_px': [round(float(v), 1) for v in d['center_px']],
                'corners_px': [[round(float(x), 2), round(float(y), 2)]
                               for x, y in np.asarray(d['corners_px']).reshape(4, 2)],
            })
        return out

    # --------------------------------------------------------------- pose --
    def refine_gated(self, cam0, markers):
        """B2-B refinement behind B2-E's acceptance gate, identical thresholds."""
        fit = b2b.refine_pose(self.scene, cam0, markers) if markers else None
        info = None
        rejected = []
        if fit:
            delta_xy = math.dist((cam0[0], cam0[1]), (fit['camera'][0], fit['camera'][1]))
            delta_yaw = math.degrees(math.atan2(
                math.sin(fit['camera'][3] - cam0[3]), math.cos(fit['camera'][3] - cam0[3])))
            best_px = max(m['side_px'] for m in markers)
            if fit.get('rms_px') is None or fit['rms_px'] > REFINE_MAX_RMS_PX:
                rejected.append(f'rms>{REFINE_MAX_RMS_PX}')
            if delta_xy > REFINE_MAX_DXY_M:
                rejected.append(f'dxy>{REFINE_MAX_DXY_M}m')
            if abs(delta_yaw) > math.degrees(REFINE_MAX_DYAW_RAD):
                rejected.append(f'dyaw>{math.degrees(REFINE_MAX_DYAW_RAD):.1f}deg')
            if best_px < REFINE_MIN_BEST_MARKER_PX:
                rejected.append(f'markers<{REFINE_MIN_BEST_MARKER_PX}px')
            info = {
                'markers_used': fit['markers_used'],
                'markers_rejected': fit['markers_rejected'],
                'rms_px': fit['rms_px'], 'max_px': fit.get('max_px'),
                'delta_xy_m': round(delta_xy, 4),
                'delta_yaw_deg': round(delta_yaw, 3),
                'initial_camera_world': {'x': round(cam0[0], 4), 'y': round(cam0[1], 4),
                                         'z': round(cam0[2], 4), 'yaw': round(cam0[3], 5)},
            }
            if not rejected:
                return tuple(fit['camera']), 'refined_aruco', info, []
        return cam0, 'tf', info, rejected

    # ------------------------------------------------------------ visibility --
    def slot_visibility(self, cam):
        """Bay-centre ray test (B2-B ray_hits_solids) so occluded slots are not scored."""
        out = {}
        for sid, slot in sorted(self.scene.slots.items()):
            cx, cy, cz = slot['reference_pose_world_m']
            pts = [(cx, cy, cz), (cx, cy - 0.20, cz), (cx, cy + 0.20, cz),
                   (cx, cy, cz + 0.12), (cx, cy, cz - 0.12)]
            vis = inframe = 0
            for p in pts:
                pr = b2b.project_cam(b2b.to_camera(p, cam), self.scene.K)
                if pr is not None and 0 <= pr[0] < b2b.CAM_W and 0 <= pr[1] < b2b.CAM_H:
                    inframe += 1
                    if not b2b.ray_hits_solids((cam[0], cam[1], cam[2]), p,
                                               self.scene.mins, self.scene.maxs):
                        vis += 1
            out[sid] = {'visible_fraction': round(vis / len(pts), 2),
                        'in_frame_fraction': round(inframe / len(pts), 2),
                        'visible': vis >= VISIBLE_MIN}
        return out

    # ---------------------------------------------------------------- main --
    def process(self, bgr, pose_world, refine=None):
        """pose_world: robot footprint (x, y, yaw_rad) in Gazebo world frame."""
        t0 = time.perf_counter()
        refine = self.refine_enabled if refine is None else refine
        cam0 = b2b.camera_from_robot(pose_world)
        that = time.perf_counter()
        markers = self.detect_markers(bgr)
        tmark = time.perf_counter()
        cam, pose_source, refinement, rejected = (cam0, 'tf', None, [])
        if refine:
            cam, pose_source, refinement, rejected = self.refine_gated(cam0, markers)
        tref = time.perf_counter()

        raw, quality = b2a.detect(bgr, 'geom_rect', self.params)
        dets = []
        for d in raw:
            if d['candidate_class'] != b2a.CANDIDATE:
                continue
            x1, y1, x2, y2 = (float(v) for v in d['bbox_xyxy'])
            dets.append({
                'index': len(dets) + 1,
                'bbox': [round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)],
                'score': d['heuristic_score'],
                'score_calibrated': False,
                'class': 'tote',
                'method': d['detection_method'],
                'slot_id': None,
                'distance_m': None,
                'mapping': None,
            })
        tdet = time.perf_counter()

        rois = core.slot_rois(self.scene, cam)
        troi = time.perf_counter()
        for d in dets:
            sid, info = core.assign_slot(d['bbox'], rois)
            d['slot_id'] = sid
            d['mapping'] = info
            if info.get('best'):
                d['distance_m'] = info['best'].get('distance_m')
            elif info.get('candidates'):
                ds = [c['distance_m'] for c in info['candidates'] if c.get('distance_m')]
                d['distance_m'] = min(ds) if ds else None
        tassign = time.perf_counter()

        vis = self.slot_visibility(cam)
        result = {
            'pose': {
                'robot_world': {'x': round(pose_world[0], 4), 'y': round(pose_world[1], 4),
                                'yaw': round(pose_world[2], 5)},
                'camera_world': {'x': round(cam[0], 4), 'y': round(cam[1], 4),
                                 'z': round(cam[2], 4), 'yaw': round(cam[3], 5)},
                'source': pose_source,
                'refinement': refinement,
                'refine_rejected': rejected,
            },
            'quality': quality,
            'markers': [{'marker_id': m['marker_id'], 'side_px': m['side_px'],
                         'center_px': m['center_px']} for m in markers],
            'detections': dets,
            'slot_rois': rois,
            'slot_visibility': vis,
            'counts': {
                'detections': len(dets),
                'assigned': sum(1 for d in dets if d['slot_id']),
                'unknown': sum(1 for d in dets if not d['slot_id']),
                'markers': len(markers),
                'visible_slots': sum(1 for v in vis.values() if v['visible']),
            },
            'timings_ms': {
                'markers': round((tmark - that) * 1000, 2),
                'refine': round((tref - tmark) * 1000, 2),
                'detect': round((tdet - tref) * 1000, 2),
                'slot_rois': round((troi - tdet) * 1000, 2),
                'assign': round((tassign - troi) * 1000, 2),
            },
        }
        return result, cam

    # ------------------------------------------------------------- drawing --
    @staticmethod
    def draw(bgr, result, hud_lines=()):
        img = bgr.copy()
        h, w = img.shape[:2]
        rois = result['slot_rois']
        vis = result['slot_visibility']
        for sid, roi in rois.items():
            if roi['area_px'] < 250:
                continue
            poly = np.asarray(roi['poly_px'], np.int32)
            if vis.get(sid, {}).get('visible'):
                color = (40, 160, 200) if roi['distance_m'] <= core.MAX_SLOT_DISTANCE_M \
                    else (90, 90, 90)
            else:
                color = (70, 70, 70)
            cv2.polylines(img, [poly], True, color, 1, cv2.LINE_AA)
            cx, cy = poly.mean(axis=0)
            if roi['area_px'] >= 900:
                tag = f"{sid} {roi['distance_m']:.1f}m" + ('' if vis.get(sid, {}).get('visible')
                                                           else ' occ')
                cv2.putText(img, tag, (int(cx) - 30, int(cy) + 3), cv2.FONT_HERSHEY_SIMPLEX,
                            0.36, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(img, tag, (int(cx) - 30, int(cy) + 3), cv2.FONT_HERSHEY_SIMPLEX,
                            0.36, color, 1, cv2.LINE_AA)
        for d in result['detections']:
            x1, y1, x2, y2 = (int(round(v)) for v in d['bbox'])
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(w - 1, x2), min(h - 1, y2)
            assigned = bool(d['slot_id'])
            color = (40, 220, 40) if assigned else (30, 170, 255)
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 240, 255), 2, cv2.LINE_AA)
            if assigned and d['slot_id'] in rois:
                cv2.polylines(img, [np.asarray(rois[d['slot_id']]['poly_px'], np.int32)],
                              True, color, 2, cv2.LINE_AA)
            reason = '' if assigned else f"({(d['mapping'] or {}).get('reason', '?')})"
            label = f"d{d['index']}->{d['slot_id'] or 'UNKNOWN'} {d['score']:.2f}{reason}"
            ty = max(44, y1 - 6)
            cv2.putText(img, label, (x1 + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, (x1 + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                        color, 1, cv2.LINE_AA)
        for m in result['markers']:
            cx, cy = int(m['center_px'][0]), int(m['center_px'][1])
            cv2.circle(img, (cx, cy), 3, (255, 60, 255), -1, cv2.LINE_AA)
            cv2.putText(img, f"#{m['marker_id']}", (cx + 5, cy - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 60, 255), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (w, 22), (24, 24, 24), -1)
        for i, line in enumerate(hud_lines[:2]):
            cv2.putText(img, line, (8, 15 + i * 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (235, 235, 235), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, h - 20), (w, h), (24, 24, 24), -1)
        cv2.putText(img, "yellow=detection green=assigned orange=UNKNOWN magenta=marker "
                         "amber=hypothetical tote volume grey=occluded/too far",
                    (8, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (210, 210, 210), 1,
                    cv2.LINE_AA)
        return img
