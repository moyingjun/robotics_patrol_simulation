#!/usr/bin/env python3
"""W2.54-B2-E core: glue B2-A detection, B2-B shelf geometry and B2-C dataset.

Nothing here re-implements detection, shelf geometry or dataset parsing.  It only
adds the *integration* layer that B2-A/B/C each deliberately left out:

  * per-image camera pose selection (B2-C record -> B2-B refinement),
  * a projected placement-volume per catalog slot (where a tote of the W2.50
    class would appear if it stood in that slot), and
  * a conservative one-to-one detection -> slot assignment with UNKNOWN.

The placement volume uses the W2.50 tote size (0.42 x 0.55 x 0.30 m) and the
W2.50 bin placement convention (bin centre 0.25 m west of the rack centre,
centre height 0.58 m).  It is hypothetical for every slot, including empty ones:
no occupancy ground truth is consumed by the detector, the assignment or the
scoring.  Ground truth is read only afterwards, to score the mapping.
"""
from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

# W2.50 tote class and placement convention (scene_ground_truth.json)
BIN_SIZE_XYZ = (0.42, 0.55, 0.30)
BIN_CENTER_Z = 0.58
BIN_CENTER_X_FROM_RACK = -0.25     # bin centre is 0.25 m west of the rack centre
BIN_ROI_SCALE = 1.10               # 10 % margin around the hypothetical tote

# association thresholds (fixed before looking at the mapping score)
MIN_COVERAGE = 0.45                # share of the detection inside a slot volume
SIZE_RATIO_MIN = 0.35              # sqrt(det area / slot ROI area)
SIZE_RATIO_MAX = 1.60
MIN_MARGIN = 0.12                  # absolute coverage margin over runner-up
MARGIN_RATIO = 1.25                # or this multiplicative margin
# Beyond 7 m the documented ArUco/projection position error (~0.3 m at >4.5 m,
# W2.50) is a large fraction of the 0.70 m bay pitch, so a one-bay assignment
# cannot be called unique.  Such detections stay UNKNOWN.
MAX_SLOT_DISTANCE_M = 7.0


# --------------------------------------------------------------- geometry --

def slot_bin_box(scene, slot: dict) -> list[tuple[float, float, float]]:
    """8 world corners of the hypothetical tote in `slot`."""
    rack = scene.rack_catalog[slot['rack_id']]
    rx, ry, _ = rack['pose_world_m']
    sx, sy = BIN_ROI_SCALE, BIN_ROI_SCALE
    cx = rx + BIN_CENTER_X_FROM_RACK
    cy = slot['reference_pose_world_m'][1]
    cz = BIN_CENTER_Z
    hx = BIN_SIZE_XYZ[0] * sx / 2.0
    hy = BIN_SIZE_XYZ[1] * sy / 2.0
    hz = BIN_SIZE_XYZ[2] * sx / 2.0
    return [(cx + dx, cy + dy, cz + dz)
            for dx in (-hx, hx) for dy in (-hy, hy) for dz in (-hz, hz)]


def project_convex(points_world, cam, K, w=960, h=540):
    """Project world points -> convex hull clipped to the image, or None."""
    pix = []
    for p in points_world:
        q = _project_point(p, cam, K)
        if q is None:
            return None
        pix.append(q)
    hull = cv2.convexHull(np.asarray(pix, dtype=np.float32))
    hull = _clip_to_image(hull.reshape(-1, 2), w, h)
    if len(hull) < 3:
        return None
    return hull


def _project_point(pt, cam, K):
    """Same convention as B2-B `roi_mapper.project_point` (x right, y down, z forward)."""
    cx, cy, cz, yaw = cam
    dx, dy, dz = pt[0] - cx, pt[1] - cy, pt[2] - cz
    s, c = math.sin(yaw), math.cos(yaw)
    zc = dx * c + dy * s                 # forward
    if zc <= 0.06:
        return None
    xc = dx * s - dy * c                 # right
    yc = -dz                             # down
    return (K[0, 0] * xc / zc + K[0, 2], K[1, 1] * yc / zc + K[1, 2])


def _clip_to_image(poly, w, h):
    """Sutherland-Hodgman clip of a convex polygon to [0,w]x[0,h]."""
    def clip(points, inside, intersect):
        out = []
        n = len(points)
        for i in range(n):
            a, b = points[i], points[(i + 1) % n]
            ain, bin_ = inside(a), inside(b)
            if ain:
                out.append(a)
            if ain != bin_:
                out.append(intersect(a, b))
        return out

    def ix(p, q, axis, val):
        t = (val - p[axis]) / (q[axis] - p[axis])
        return (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))

    pts = [np.asarray(p, float) for p in poly]
    for axis, val, sign in ((0, 0.0, 1), (0, float(w), -1), (1, 0.0, 1), (1, float(h), -1)):
        inside = (lambda p, a=axis, v=val, s=sign: s * (p[a] - v) >= 0)
        pts = clip(pts, inside, lambda p, q, a=axis, v=val: ix(p, q, a, v))
        if not pts:
            return []
    return [tuple(p) for p in pts]


def poly_area(poly) -> float:
    if poly is None or len(poly) < 3:
        return 0.0
    return float(abs(cv2.contourArea(np.asarray(poly, dtype=np.float32))))


def inter_area(a, b) -> float:
    if a is None or b is None or len(a) < 3 or len(b) < 3:
        return 0.0
    area, _ = cv2.intersectConvexConvex(
        np.asarray(a, dtype=np.float32), np.asarray(b, dtype=np.float32))
    return float(max(0.0, area))


def bbox_poly(bbox):
    x1, y1, x2, y2 = bbox
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def bbox_iou(a, b) -> float:
    iw = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    ih = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = iw * ih
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


# ------------------------------------------------------------- association --

def slot_rois(scene, cam, w=960, h=540):
    """Hypothetical tote ROI for every catalog slot, keyed by slot_id."""
    out = {}
    for slot_id, slot in sorted(scene.slots.items()):
        box = slot_bin_box(scene, slot)
        hull = project_convex(box, cam, scene.K, w, h)
        if hull is None:
            continue
        cx = sum(p[0] for p in box) / len(box)
        cy = sum(p[1] for p in box) / len(box)
        cz = sum(p[2] for p in box) / len(box)
        out[slot_id] = {
            'slot_id': slot_id,
            'rack_id': slot['rack_id'],
            'facade_id': slot['facade_id'],
            'distance_m': round(math.dist((cx, cy, cz), cam[:3]), 3),
            'poly_px': [[round(float(x), 2), round(float(y), 2)] for x, y in hull],
            'area_px': round(poly_area(hull), 1),
            'bbox_px': [round(float(min(p[0] for p in hull)), 2),
                        round(float(min(p[1] for p in hull)), 2),
                        round(float(max(p[0] for p in hull)), 2),
                        round(float(max(p[1] for p in hull)), 2)],
        }
    return out


def assign_slot(bbox, rois):
    """Return (slot_id or None, details).

    A detection is assigned only when its pixels are mostly inside one slot's
    hypothetical tote volume, the detected size is consistent with that volume's
    projected size, and no second slot is comparably good.
    """
    area = max(1e-6, (bbox[2] - bbox[0]) * (bbox[3] - bbox[1]))
    det_poly = bbox_poly(bbox)
    cands = []
    for sid, roi in rois.items():
        inter = inter_area(det_poly, roi['poly_px'])
        cov = inter / area
        roi_area = max(1e-6, roi['area_px'])
        size_ratio = math.sqrt(area / roi_area)
        cands.append({
            'slot_id': sid, 'coverage': round(cov, 4),
            'iou': round(inter / (area + roi_area - inter), 4),
            'size_ratio': round(size_ratio, 3),
            'size_ok': SIZE_RATIO_MIN <= size_ratio <= SIZE_RATIO_MAX,
            'distance_m': roi.get('distance_m'),
            'distance_ok': (roi.get('distance_m') or 1e9) <= MAX_SLOT_DISTANCE_M,
        })
    cands.sort(key=lambda c: (-c['coverage'], -c['iou']))
    ranked = [c for c in cands if c['coverage'] >= MIN_COVERAGE
              and c['size_ok'] and c['distance_ok']]
    if not ranked:
        best = cands[0] if cands else None
        reason = 'no_slot_overlap'
        if best and best['coverage'] >= MIN_COVERAGE and not best['size_ok']:
            reason = 'size_inconsistent'
        elif best and best['coverage'] >= MIN_COVERAGE and not best['distance_ok']:
            reason = 'too_far_for_unique_slot'
        return None, {'reason': reason, 'candidates': cands[:3]}
    best = ranked[0]
    second = ranked[1] if len(ranked) > 1 else None
    if second and not (best['coverage'] - second['coverage'] >= MIN_MARGIN
                       or best['coverage'] >= MARGIN_RATIO * second['coverage']):
        return None, {'reason': 'ambiguous', 'candidates': cands[:3]}
    return best['slot_id'], {'reason': 'assigned', 'best': best,
                             'runner_up': second, 'candidates': cands[:3]}


# ------------------------------------------------- B2-A merge-patch (B2-E) --
#
# B2-A `_merge_nearby_rects` merges any two colour components whose heights are
# within 1.7x and whose horizontal gap is < 1.1x the taller box.  On adjacent
# totes that rule fires and only the first contour survives, so the second tote
# disappears (observed on w252_35f14b_obs_b_m_east and w252_35f14b_obs_a_m_east).
# The intended case is one tote split into two NARROW strips by its dark marker
# plate.  The patch therefore also requires (a) near-equal heights and (b) at
# least one strip narrow relative to its height.  B2-A itself is not modified.

def merge_nearby_rects_fixed(rects: list[dict], p: dict) -> list[dict]:
    changed = True
    while changed:
        changed = False
        out: list[dict] = []
        used = [False] * len(rects)
        for i, a in enumerate(rects):
            if used[i]:
                continue
            ax1, ay1, ax2, ay2 = a["bbox"]
            for j in range(i + 1, len(rects)):
                if used[j]:
                    continue
                bx1, by1, bx2, by2 = rects[j]["bbox"]
                ah, bh = ay2 - ay1, by2 - by1
                oy = max(0, min(ay2, by2) - max(ay1, by1))
                min_h = max(1, min(ah, bh))
                if oy / min_h < 0.55:
                    continue
                if max(ah, bh) / min_h > 1.25:          # NEW: same tote -> same height
                    continue
                gap = max(bx1 - ax2, ax1 - bx2)
                max_h = max(ah, bh)
                if gap > 0.90 * max_h:                  # was 1.1x
                    continue
                narrow = min(ax2 - ax1, bx2 - bx1) / max(1.0, max_h)
                if narrow > 0.85:                       # NEW: at least one split strip
                    continue
                merged = [min(ax1, bx1), min(ay1, by1), max(ax2, bx2), max(ay2, by2)]
                a = {**a, "bbox": merged,
                     "source_modes": sorted(set(a["source_modes"] + rects[j]["source_modes"]))}
                used[j] = True
                changed = True
            out.append(a)
        rects = out
    return rects


def apply_b2a_merge_patch() -> None:
    import detector as b2a
    b2a._merge_nearby_rects = merge_nearby_rects_fixed


# ------------------------------------------------------------------- pose --

def robot_pose_from_record(rec: dict):
    """B2-C stores the CAMERA world pose; B2-B wants the robot footprint pose."""
    pose = rec.get('camera_world_pose')
    if not pose:
        return None
    yaw = float(pose['yaw'])
    return (float(pose['x']) - 0.08 * math.cos(yaw),
            float(pose['y']) - 0.08 * math.sin(yaw), yaw)
