#!/usr/bin/env python3
"""W2.54-B2-B — shelf facade / level / slot ROI mapping for the W2.50 warehouse.

What it does
  1. Builds the warehouse rack geometry from the W2.42-A model (parts) and the
     W2.53 catalog (racks / facades / levels / slots).  No new dimensions are
     invented; the only estimated values are tagged ESTIMATED in the output.
  2. Projects each aisle-facing facade, level band and bay/slot as a 3D
     rectangle onto a real camera image (pinhole, camera fixed on base_link).
  3. Tests each ROI sample against every rack part and tote (ray/AABB) and
     reports visible / occluded / out-of-frame fractions.
  4. Optionally refines the camera pose from decoded ArUco corners, so the ROI
     does not depend on AMCL yaw accuracy (W2.50 saw up to 7.9 deg AMCL yaw
     error; at 2 m that moves the image by ~100 px).
  5. Writes one JSON per image and (optionally) an annotated overlay.

Inputs are read-only:
  modules/robot_model_support/scene_index.json   rack parts (model geometry)
  modules/warehouse_catalog/domain/catalog.json               racks / facades / levels / slots
  modules/vision_pipeline/scene_ground_truth.json           ArUco marker map + marker size
  modules/vision_pipeline/vision/perception.py              camera model + ArUco backend

Usage
  # one image, pose known, detect markers and align
  roi_mapper.py --image IMG --pose "-2.62,-0.17,0.169" --refine \
                --out-json out.json --out-image out.png

  # a manifest of viewpoints (see inputs/viewpoints.json)
  roi_mapper.py --manifest inputs/viewpoints.json --out-dir outputs \
                --variants amcl,refined

Frames
  Input pose is (x, y, yaw_rad) of the robot footprint in the Gazebo WORLD
  frame (map = world + (7.2, 4.6)).  Pass --pose-frame map to give map coords.

Honesty rules
  * ROI geometry is EXPERIMENTAL / model-derived (W2.54-B1.1 has no authorized
    measured survey).  Every output carries the provenance of each dimension.
  * Slot state in the ROI JSON is scene ground truth for inspection only; this
    tool does not detect or decide occupancy.
  * No ROI is produced for a facade the camera cannot face (back side).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
ART = ROOT / 'modules'
W50 = ART / 'vision_pipeline'
W42 = ART / 'robot_model_support'
CATALOG = ART / 'warehouse_catalog/domain/catalog.json'
SCENE_INDEX = W42 / 'scene_index.json'
GT_FILE = W50 / 'scene_ground_truth.json'

sys.path.insert(0, str(W50 / 'vision'))
from perception import detect_markers  # noqa: E402

SCHEMA = 'w254.b2b.roi.v1'
CAM_W, CAM_H = 960, 540
HFOV = 1.1
CAM_FWD_M = 0.08              # base_link -> camera forward offset (robot SDF)
CAM_LATERAL_M = 0.0           # base_link -> camera lateral offset (robot SDF)
CAM_Z_M = 0.567               # camera height in world, ESTIMATED from ArUco fit
CAM_Z_RANGE_M = [0.565, 0.572]
MARKER_PATTERN_OFFSET_M = 0.009  # plate centre -> black-module front plane
MAP_OFFSET = (7.2, 4.6)

# rack openings: deck top -> next beam bottom, from the W2.42-A rack model
LEVEL_BANDS = [
    (0.430, 1.250, 'SCENE_MODEL'),
    (1.330, 2.150, 'SCENE_MODEL'),
    (2.230, 2.900, 'ESTIMATED_OPEN_TOP'),   # top deck has no upper beam
]
RACK_HEIGHT_M = 2.2
BAY_PITCH_M = 0.70
BAY_HALF_W_M = BAY_PITCH_M / 2.0
FACADE_X_HALF_M = 0.50       # rack centre -> aisle-facing plane
RAY_NEAR_M = 0.06
MIN_FACADE_VISIBLE = 0.004   # keep faint facades seen through rack openings

GEOMETRY_PROVENANCE = {
    'rack_parts': {'source': 'modules/robot_model_support/scene_index.json',
                   'status': 'SCENE_MODEL'},
    'rack_facades_levels_slots': {'source': CATALOG.as_posix(),
                                  'status': 'CATALOG'},
    'slot_reference_poses': {'source': GT_FILE.as_posix(), 'status': 'SCENE_GT'},
    'bay_pitch_m': {'value': BAY_PITCH_M, 'status': 'SCENE_GT',
                    'note': 'W2.50 slots sit at y = rack centre + {-0.7, 0, +0.7}'},
    'level_bands_m': {'value': LEVEL_BANDS, 'status': 'SCENE_MODEL/ESTIMATED',
                      'note': 'L0/L1 from deck top to beam bottom; L2 top is open, '
                              'height estimated equal to the other levels'},
    'camera_height_m': {'value': CAM_Z_M, 'range': CAM_Z_RANGE_M,
                        'status': 'ESTIMATED_ARUCO_FIT',
                        'note': 'free-height PnP on the five W2.50 evidence views; '
                                'robot SDF implies 0.56 (base_link +0.01), fit 0.565-0.572'},
    'facade_plane_offset_m': {'value': FACADE_X_HALF_M, 'status': 'SCENE_MODEL',
                              'note': 'post/beam outer face of the W2.42-A rack'},
}


# ----------------------------------------------------------------------------- maths
def camera_matrix_local(w=CAM_W, h=CAM_H, hfov=HFOV):
    fx = (w / 2.0) / math.tan(hfov / 2.0)
    return np.array([[fx, 0, w / 2.0], [0, fx, h / 2.0], [0, 0, 1]], dtype=np.float64), fx


def camera_from_robot(pose_xy_yaw, z=CAM_Z_M):
    x, y, yaw = pose_xy_yaw
    return (x + CAM_FWD_M * math.cos(yaw) - CAM_LATERAL_M * math.sin(yaw),
            y + CAM_FWD_M * math.sin(yaw) + CAM_LATERAL_M * math.cos(yaw),
            z, yaw)


def to_camera(pt, cam):
    cx, cy, cz, yaw = cam
    d = np.asarray(pt, dtype=np.float64) - np.array([cx, cy, cz])
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    return float(d @ right), float(d @ down), float(d @ fwd)


def project_cam(pt_cam, K):
    x, y, z = pt_cam
    if z <= 0.02:
        return None
    return (K[0, 0] * x / z + K[0, 2], K[1, 1] * y / z + K[1, 2])


def project_point(pt, cam, K):
    return project_cam(to_camera(pt, cam), K)


def clip_near(cam_pts, near=RAY_NEAR_M):
    """Sutherland-Hodgman clip of a 3D polygon against z >= near (camera coords)."""
    out = []
    n = len(cam_pts)
    for i in range(n):
        a = np.asarray(cam_pts[i], float)
        b = np.asarray(cam_pts[(i + 1) % n], float)
        ain, bin_ = a[2] >= near, b[2] >= near
        if ain:
            out.append(a)
        if ain != bin_:
            t = (near - a[2]) / (b[2] - a[2])
            out.append(a + t * (b - a))
    return out


def clip_rect(pts, w, h):
    """Clip a 2D polygon to [0,w]x[0,h]."""
    def clip_edge(poly, inside, intersect):
        out = []
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            ain, bin_ = inside(a), inside(b)
            if ain:
                out.append(a)
            if ain != bin_:
                out.append(intersect(a, b))
        return out

    poly = [np.asarray(p, float) for p in pts]
    for inside, inter in (
        (lambda p: p[0] >= 0, lambda a, b: a + (0 - a[0]) / (b[0] - a[0]) * (b - a)),
        (lambda p: p[0] <= w - 1, lambda a, b: a + (w - 1 - a[0]) / (b[0] - a[0]) * (b - a)),
        (lambda p: p[1] >= 0, lambda a, b: a + (0 - a[1]) / (b[1] - a[1]) * (b - a)),
        (lambda p: p[1] <= h - 1, lambda a, b: a + (h - 1 - a[1]) / (b[1] - a[1]) * (b - a)),
    ):
        if not poly:
            break
        poly = clip_edge(poly, inside, inter)
    return [p.tolist() for p in poly]


def project_quad(world_pts, cam, K, w=CAM_W, h=CAM_H):
    """World rectangle -> camera-clipped quad + image-clipped quad."""
    cam_pts = [to_camera(p, cam) for p in world_pts]
    if all(p[2] <= RAY_NEAR_M for p in cam_pts):
        return {'status': 'BEHIND_CAMERA', 'quad_px': None, 'quad_clipped_px': None}
    clipped3 = clip_near(cam_pts)
    proj = [project_cam(p, K) for p in clipped3]
    if any(p is None for p in proj) or len(proj) < 3:
        return {'status': 'PROJECTION_FAILED', 'quad_px': None, 'quad_clipped_px': None}
    quad = [list(p) for p in proj]
    rect = clip_rect(quad, w, h)
    status = 'OK' if len(cam_pts) == len(clipped3) else 'NEAR_CLIPPED'
    return {'status': status, 'quad_px': quad, 'quad_clipped_px': rect}


def ray_hits_solids(origin, point, mins, maxs, eps=2e-3):
    """True if segment origin->point hits any AABB strictly before the point."""
    o = np.asarray(origin, float)
    d = np.asarray(point, float) - o
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (mins - o) / d
        t2 = (maxs - o) / d
    tmin = np.minimum(t1, t2)
    tmax = np.maximum(t1, t2)
    # a slab axis with zero direction: inside => -inf/inf, outside => no hit
    tmin = np.where(np.isnan(tmin), -np.inf, tmin)
    tmax = np.where(np.isnan(tmax), np.inf, tmax)
    tin = np.max(tmin, axis=1)
    tout = np.min(tmax, axis=1)
    hit = (tout >= np.maximum(tin, 0.0)) & (tin > eps) & (tin < 1.0 - eps)
    return bool(np.any(hit))


# ----------------------------------------------------------------------------- scene
class SceneModel:
    def __init__(self, catalog_file=CATALOG, index_file=SCENE_INDEX, gt_file=GT_FILE):
        self.catalog = json.loads(Path(catalog_file).read_text(encoding='utf-8'))
        self.index = json.loads(Path(index_file).read_text(encoding='utf-8'))
        self.gt = json.loads(Path(gt_file).read_text(encoding='utf-8'))
        self.slots = {s['slot_id']: s for s in self.catalog['slots']}
        self.slots_by_rack = {}
        for s in self.catalog['slots']:
            self.slots_by_rack.setdefault(s['rack_id'], []).append(s)
        self.racks = {r['name']: r for r in self.index['racks']}
        self.rack_catalog = {r['rack_id']: r for r in self.catalog['racks']}
        self.facades = self._build_facades()
        self.solids = self._build_solids()
        self.mins = np.array([s[0] for s in self.solids])
        self.maxs = np.array([s[1] for s in self.solids])
        self.markers = self._build_marker_map()
        self.K, self.fx = camera_matrix_local()

    # --- geometry -----------------------------------------------------------
    def _build_facades(self):
        out = []
        for f in self.catalog['facades']:
            rack = self.rack_catalog[f['rack_id']]
            rx, ry, _ = rack['pose_world_m']
            L = rack['size_xyz_m'][1]
            if f['face'] == 'west':
                origin = (rx - FACADE_X_HALF_M, ry, 0.0)
                normal = (-1.0, 0.0, 0.0)
                u_axis = (0.0, 1.0, 0.0)
            else:
                origin = (rx + FACADE_X_HALF_M, ry, 0.0)
                normal = (1.0, 0.0, 0.0)
                u_axis = (0.0, -1.0, 0.0)
            out.append({
                'facade_id': f['facade_id'], 'rack_id': f['rack_id'],
                'zone_id': rack['zone_id'], 'face': f['face'],
                'origin': origin, 'normal': normal, 'u_axis': u_axis,
                'length_m': L, 'u_center': 0.0,
                'height_m': RACK_HEIGHT_M,
                'rack_pose': (rx, ry),
            })
        return out

    def _build_solids(self):
        solids = []
        for r in self.index['racks']:
            rx, ry, rz = r['pose']
            for p in r['parts']:
                px, py, pz = p['pose']
                sx, sy, sz = p['size']
                lo = (rx + px - sx / 2, ry + py - sy / 2, rz + pz - sz / 2)
                hi = (rx + px + sx / 2, ry + py + sy / 2, rz + pz + sz / 2)
                solids.append((lo, hi, f"{r['name']}:{p['name']}"))
        # W2.50 totes (0.42 x 0.55 x 0.30, centre at pose_world z 0.58)
        for b in self.gt['bins']:
            x, y, z = b['center_world']
            lo = (x - 0.21, y - 0.275, z - 0.15)
            hi = (x + 0.21, y + 0.275, z + 0.15)
            solids.append((lo, hi, f"{b['bin_id']}:tote"))
        return solids

    def _build_marker_map(self):
        out = {}
        for s in self.gt['slots']:
            if s['marker_kind'] == 'bin':
                b = next(b for b in self.gt['bins'] if b['marker_id'] == s['marker_id'])
                center = b['marker_plate_center_world']
                slot_id = s['slot_id']
            else:
                center = s['pose_world']
                slot_id = s['slot_id']
            out[s['marker_id']] = {
                'marker_id': s['marker_id'], 'kind': s['marker_kind'],
                'slot_id': slot_id, 'face': s['face'],
                'plate_center_world': list(center),
                'pattern_center_world': self._pattern_center(center, s['face']),
            }
        return out

    @staticmethod
    def _pattern_center(plate_center, face):
        x, y, z = plate_center
        off = MARKER_PATTERN_OFFSET_M
        return [x - off if face == 'west' else x + off, y, z]

    def marker_corners_world(self, marker_id):
        m = self.markers[marker_id]
        x, y, z = m['pattern_center_world']
        h = self.gt['marker_size_m'] / 2.0
        if m['face'] == 'west':
            # as seen from -x: image right = -y, image down = -z
            return [(x, y + h, z + h), (x, y - h, z + h), (x, y - h, z - h), (x, y + h, z - h)]
        return [(x, y - h, z + h), (x, y + h, z + h), (x, y + h, z - h), (x, y - h, z - h)]

    def facade_rect_uv(self, facade):
        L = facade['length_m']
        return ((-L / 2, L / 2), (0.0, facade['height_m']))

    def world_from_uv(self, facade, u, v):
        ox, oy, oz = facade['origin']
        ux, uy, _ = facade['u_axis']
        return (ox + ux * u, oy + uy * u, oz + v)

    def quad_world(self, facade, u0, u1, v0, v1):
        return [self.world_from_uv(facade, u0, v0), self.world_from_uv(facade, u1, v0),
                self.world_from_uv(facade, u1, v1), self.world_from_uv(facade, u0, v1)]

    def bays_for(self, facade):
        """Bay descriptors in facade u coordinates, with catalog slot linkage."""
        rack_id = facade['rack_id']
        rx, ry = facade['rack_pose']
        L = facade['length_m']
        slots = self.slots_by_rack.get(rack_id, [])
        bays = []
        if slots:
            for s in slots:
                if s['facade_id'] != facade['facade_id']:
                    continue
                if s['level_index'] != 0:
                    continue
                # catalog slot y is world/rack y; facade u is +y (west) or -y (east)
                u = (s['reference_pose_world_m'][1] - ry) * (1 if facade['face'] == 'west' else -1)
                bays.append({'u_center': u, 'slot_id': s['slot_id'],
                             'slot_status': 'CATALOG', 'bay_index': s['bay_index'],
                             'state_gt': s.get('state')})
        if not bays:
            # east face of a catalogued rack, or a rack with no catalog slots:
            # bays are estimated from the model length and the 0.7 m pitch
            clear = max(0.0, L - 0.16)
            n = max(1, int(clear / BAY_PITCH_M))
            for i in range(n):
                u = (i - (n - 1) / 2.0) * BAY_PITCH_M
                bays.append({'u_center': u, 'slot_id': None,
                             'slot_status': 'NOT_DEFINED', 'bay_index': i + 1,
                             'state_gt': None})
        return bays

    def sample_rect(self, facade, u0, u1, v0, v1, cam, n=6):
        origin = np.array([cam[0], cam[1], cam[2]])
        visible, in_frame, occluded, total = 0, 0, 0, 0
        px = []
        for i in range(n):
            for j in range(n):
                u = u0 + (u1 - u0) * (i + 0.5) / n
                v = v0 + (v1 - v0) * (j + 0.5) / n
                p = self.world_from_uv(facade, u, v)
                pc = to_camera(p, cam)
                total += 1
                pr = project_cam(pc, self.K)
                if pr is not None and 0 <= pr[0] < CAM_W and 0 <= pr[1] < CAM_H:
                    in_frame += 1
                    if ray_hits_solids(origin, p, self.mins, self.maxs):
                        occluded += 1
                    else:
                        visible += 1
                        px.append(pr)
        return {
            'samples': total,
            'visible_fraction': round(visible / total, 4),
            'in_frame_fraction': round(in_frame / total, 4),
            'occluded_fraction': round(occluded / in_frame, 4) if in_frame else 0.0,
            'visible_bbox_px': _bbox(px),
            'visible_center_px': ([round(float(np.mean([p[0] for p in px])), 2),
                                   round(float(np.mean([p[1] for p in px])), 2)]
                                  if px else None),
        }


def _bbox(pts):
    if not pts:
        return None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return [round(min(xs), 1), round(min(ys), 1), round(max(xs), 1), round(max(ys), 1)]


# ----------------------------------------------------------------------------- pose
def refine_pose(scene, cam0, detections, free_z=False):
    """Least-squares camera pose from decoded ArUco corners (known marker map)."""
    obs = []
    for d in detections:
        mid = d['marker_id']
        if mid not in scene.markers:
            continue
        obs.append((mid, np.asarray(d['corners_px'], dtype=np.float64),
                    scene.marker_corners_world(mid)))
    if not obs:
        return None

    def unpack(v):
        return (v[0], v[1], v[3] if free_z else cam0[2], v[2])

    def residual(v, subset):
        c = unpack(v)
        rs = []
        for mid, corners, world in subset:
            pr = np.array([project_point(p, c, scene.K) or (np.nan, np.nan) for p in world])
            if np.any(np.isnan(pr)):
                return None
            rs.append((pr - corners).ravel())
        return np.concatenate(rs)

    v = np.array([cam0[0], cam0[1], cam0[3]] + ([cam0[2]] if free_z else []), float)
    subset = obs
    for _ in range(60):
        r = residual(v, subset)
        if r is None:
            return None
        J = np.zeros((len(r), len(v)))
        for j in range(len(v)):
            v2 = v.copy()
            v2[j] += 1e-5
            J[:, j] = (residual(v2, subset) - r) / 1e-5
        try:
            step = np.linalg.solve(J.T @ J + 1e-9 * np.eye(len(v)), -J.T @ r)
        except np.linalg.LinAlgError:
            break
        v += step
        if np.linalg.norm(step) < 1e-8:
            break
    # one robust pass: drop markers whose own RMS is far above the median
    per = []
    for mid, corners, world in subset:
        c = unpack(v)
        pr = np.array([project_point(p, c, scene.K) for p in world])
        per.append((mid, float(np.sqrt(np.mean((pr - corners) ** 2)))))
    med = float(np.median([p[1] for p in per])) if per else 0.0
    bad = {mid for mid, rms in per if rms > max(3.0, 4.0 * med) and len(subset) > 2}
    if bad:
        subset = [o for o in subset if o[0] not in bad]
        v = np.array([cam0[0], cam0[1], cam0[3]] + ([cam0[2]] if free_z else []), float)
        for _ in range(60):
            r = residual(v, subset)
            if r is None:
                break
            J = np.zeros((len(r), len(v)))
            for j in range(len(v)):
                v2 = v.copy()
                v2[j] += 1e-5
                J[:, j] = (residual(v2, subset) - r) / 1e-5
            try:
                step = np.linalg.solve(J.T @ J + 1e-9 * np.eye(len(v)), -J.T @ r)
            except np.linalg.LinAlgError:
                break
            v += step
            if np.linalg.norm(step) < 1e-8:
                break
        per = [p for p in per if p[0] not in bad]
    r = residual(v, subset)
    cam = unpack(v)
    return {
        'camera': cam,
        'markers_used': sorted({mid for mid, _, _ in subset}),
        'markers_rejected': sorted(bad),
        'rms_px': round(float(np.sqrt(np.mean(r ** 2))), 3) if r is not None else None,
        'max_px': round(float(np.max(np.abs(r))), 3) if r is not None else None,
        'per_marker_rms_px': {str(mid): round(val, 2) for mid, val in per},
        'free_z': bool(free_z),
    }


# ----------------------------------------------------------------------------- map
def map_image(scene, cam, image_size=(CAM_W, CAM_H), target_facade=None,
              pose_meta=None, n_facade=9, n_roi=6):
    w, h = image_size
    facades_out = []
    for facade in scene.facades:
        # facing test: camera must be on the outward side of the plane
        ox, oy, oz = facade['origin']
        if facade['face'] == 'west' and cam[0] >= ox - 1e-3:
            continue
        if facade['face'] == 'east' and cam[0] <= ox + 1e-3:
            continue
        center = scene.world_from_uv(facade, facade['u_center'], facade['height_m'] / 2)
        dist = math.dist(cam[:3], center)
        if dist > 14.0:
            continue
        L = facade['length_m']
        fvis = scene.sample_rect(facade, -L / 2, L / 2, 0.0, facade['height_m'],
                                 cam, n=n_facade)
        if fvis['visible_fraction'] < MIN_FACADE_VISIBLE and facade['facade_id'] != target_facade:
            continue
        quad = project_quad(scene.quad_world(facade, -L / 2, L / 2, 0.0, facade['height_m']),
                            cam, scene.K, w, h)
        view_dir = np.array([cam[0] - center[0], cam[1] - center[1], 0.0])
        nrm = np.array(facade['normal'])
        cosang = abs(float(view_dir @ nrm)) / (np.linalg.norm(view_dir) + 1e-9)
        bays = []
        all_bays = scene.bays_for(facade)
        for level_index, (z0, z1, zstatus) in enumerate(LEVEL_BANDS):
            for bay in all_bays:
                has_slot = level_index == 0 and bay['slot_status'] == 'CATALOG'
                u0 = bay['u_center'] - BAY_HALF_W_M
                u1 = bay['u_center'] + BAY_HALF_W_M
                vis = scene.sample_rect(facade, u0, u1, z0, z1, cam, n=n_roi)
                quad_b = project_quad(scene.quad_world(facade, u0, u1, z0, z1),
                                      cam, scene.K, w, h)
                center_px = vis['visible_center_px']
                bays.append({
                    'bay_id': f"{facade['facade_id']}:L{level_index}:B{bay['bay_index']}",
                    'level_index': level_index,
                    'bay_index': bay['bay_index'],
                    'slot_id': bay['slot_id'] if has_slot else None,
                    'slot_status': 'CATALOG' if has_slot else 'NOT_DEFINED',
                    'state_gt': bay['state_gt'] if has_slot else None,
                    'z_range_m': [z0, z1],
                    'z_status': zstatus,
                    'quad_px': quad_b['quad_px'],
                    'quad_clipped_px': quad_b['quad_clipped_px'],
                    'quad_status': quad_b['status'],
                    'center_px': center_px,
                    'visible_fraction': vis['visible_fraction'],
                    'in_frame_fraction': vis['in_frame_fraction'],
                    'occluded_fraction': vis['occluded_fraction'],
                    'visible_bbox_px': vis['visible_bbox_px'],
                    'distance_m': round(dist, 3),
                    'view_angle_deg': round(math.degrees(math.acos(min(1.0, cosang))), 2),
                })
        facades_out.append({
            'facade_id': facade['facade_id'], 'rack_id': facade['rack_id'],
            'zone_id': facade['zone_id'], 'face': facade['face'],
            'rack_pose_world_m': list(facade['rack_pose']),
            'distance_m': round(dist, 3),
            'view_angle_deg': round(math.degrees(math.acos(min(1.0, cosang))), 2),
            'quad_px': quad['quad_px'], 'quad_clipped_px': quad['quad_clipped_px'],
            'quad_status': quad['status'],
            'visible_fraction': fvis['visible_fraction'],
            'in_frame_fraction': fvis['in_frame_fraction'],
            'occluded_fraction': fvis['occluded_fraction'],
            'visible_bbox_px': fvis['visible_bbox_px'],
            'bays': sorted(bays, key=lambda b: (b['level_index'], -b['bay_index'])),
        })
    facades_out.sort(key=lambda f: (f['facade_id'] != target_facade, f['distance_m']))
    slot_count = sum(1 for f in facades_out for b in f['bays'] if b['slot_status'] == 'CATALOG')
    result = {
        'schema_version': SCHEMA,
        'generated_by': 'modules/vision_regions/tools/roi_mapper.py',
        'station': (pose_meta or {}).get('station'),
        'image': {'width': w, 'height': h,
                  'path': (pose_meta or {}).get('image_path')},
        'camera_model': {'fx': round(scene.fx, 3), 'fy': round(scene.fx, 3),
                         'cx': scene.K[0, 2], 'cy': scene.K[1, 2], 'model': 'pinhole',
                         'hfov_rad': HFOV},
        'frame': 'world (map = world + (7.2, 4.6))',
        'camera_mount': {'forward_m': CAM_FWD_M, 'lateral_m': CAM_LATERAL_M,
                         'z_m': cam[2], 'z_status': 'ESTIMATED_ARUCO_FIT'},
        'pose': pose_meta,
        'geometry_provenance': GEOMETRY_PROVENANCE,
        'primary_facade_id': target_facade if target_facade else
                             (facades_out[0]['facade_id'] if facades_out else None),
        'facades': facades_out,
        'summary': {
            'facades': len(facades_out),
            'bays': sum(len(f['bays']) for f in facades_out),
            'catalog_slot_rois': slot_count,
            'catalog_slot_rois_in_frame': sum(
                1 for f in facades_out for b in f['bays']
                if b['slot_status'] == 'CATALOG' and b['visible_fraction'] > 0),
            'catalog_slot_rois_visible_ge_0.10': sum(
                1 for f in facades_out for b in f['bays']
                if b['slot_status'] == 'CATALOG' and b['visible_fraction'] >= 0.10),
            'primary_slot_rois_visible_ge_0.10': sum(
                1 for f in facades_out if f['facade_id'] == target_facade
                for b in f['bays']
                if b['slot_status'] == 'CATALOG' and b['visible_fraction'] >= 0.10),
        },
    }
    return result


# ----------------------------------------------------------------------------- draw
def _segment(img, p0, p1, color, thickness=1):
    h, w = img.shape[:2]
    ok, a, b = cv2.clipLine((0, 0, w, h), (int(round(p0[0])), int(round(p0[1]))),
                            (int(round(p1[0])), int(round(p1[1]))))
    if ok:
        cv2.line(img, a, b, color, thickness, cv2.LINE_AA)


def _label(img, text, x, y, color, font=0.5, fg=None):
    h, w = img.shape[:2]
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font, 1)
    x0 = int(min(max(x - tw / 2, 2), w - tw - 6))
    y0 = int(min(max(y, 46), h - th - base - 2))
    cv2.rectangle(img, (x0 - 3, y0 - th - 3), (x0 + tw + 3, y0 + base + 2),
                  (18, 18, 18), -1)
    cv2.putText(img, text, (x0, y0 + base - 1), cv2.FONT_HERSHEY_SIMPLEX,
                font, fg or color, 1, cv2.LINE_AA)


def pose_tuple(result):
    c = (result.get('pose') or {}).get('camera_world') or {}
    return (c.get('x', 0.0), c.get('y', 0.0), c.get('z', CAM_Z_M), c.get('yaw', 0.0))


def draw_overlay(image_bgr, result, scene, detections=None, all_slots=False):
    img = image_bgr.copy()
    h, w = img.shape[:2]
    primary = result.get('primary_facade_id')
    for fi, f in enumerate(result['facades']):
        is_primary = f['facade_id'] == primary
        color = (80, 220, 80) if is_primary else (150, 150, 150)
        thick = 2 if is_primary else 1
        if f.get('quad_clipped_px'):
            cv2.polylines(img, [np.asarray(f['quad_clipped_px'], np.int32)], True,
                          color, thick, cv2.LINE_AA)
        bbox = f.get('visible_bbox_px')
        if bbox and (is_primary or all_slots or f['visible_fraction'] >= 0.2):
            lx = (bbox[0] + bbox[2]) / 2 if not is_primary else bbox[0] + 46
            _label(img, f['facade_id'], lx, bbox[1] + 12, color, 0.5 if is_primary else 0.42)
        # level lines across the primary facade (L0 floor, L0/L1 and L1/L2 dividers)
        if is_primary:
            cam = pose_tuple(result)
            facade = next(x for x in scene.facades if x['facade_id'] == f['facade_id'])
            L = facade['length_m']
            for zb in (0.43, 1.25, 1.33, 2.15, 2.23):
                p0 = project_point(scene.world_from_uv(facade, -L / 2, zb), cam, scene.K)
                p1 = project_point(scene.world_from_uv(facade, L / 2, zb), cam, scene.K)
                if p0 and p1:
                    _segment(img, p0, p1, (40, 160, 200), 1)
        # slot rectangles
        for b in f['bays']:
            if b['slot_status'] != 'CATALOG' or not b.get('quad_clipped_px'):
                continue
            if b['visible_fraction'] <= 0:
                continue
            show_label = is_primary or all_slots
            pts = np.asarray(b['quad_clipped_px'], np.int32)
            cv2.polylines(img, [pts], True, color, 3 if is_primary else 1, cv2.LINE_AA)
            if show_label:
                bb = b['visible_bbox_px'] or [b['center_px'][0], b['center_px'][1], 0, 0]
                lx = (bb[0] + bb[2]) / 2
                ly = bb[1] + (26 if is_primary else 16)
                _label(img, b['slot_id'], lx, ly, color, 0.5 if is_primary else 0.38)
    if detections:
        for d in detections:
            pts = np.asarray(d['corners_px'], np.int32)
            cv2.polylines(img, [pts], True, (0, 240, 255), 1, cv2.LINE_AA)
            cx, cy = int(d['center_px'][0]), int(d['center_px'][1])
            cv2.drawMarker(img, (cx, cy), (0, 240, 255), cv2.MARKER_CROSS, 8, 1)
            cv2.putText(img, f"id={d['marker_id']}", (cx + 5, cy - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 240, 255), 1, cv2.LINE_AA)
    pose = result.get('pose') or {}
    ref = (pose.get('refinement') or {})
    src = pose.get('source', '?')
    cam = pose.get('camera_world') or {}
    primary_slots = [b for f in result['facades'] if f['facade_id'] == primary
                     for b in f['bays'] if b['slot_status'] == 'CATALOG']
    primary_vis = sum(1 for b in primary_slots if b['visible_fraction'] >= 0.10)
    line1 = (f"{result.get('station') or '?'}  pose={src}  "
             f"cam=({cam.get('x', 0):.2f},{cam.get('y', 0):.2f},"
             f"{cam.get('z', 0):.3f},{cam.get('yaw', 0):.3f})"
             + (f"  rms={ref.get('rms_px')}px n={len(ref.get('markers_used', []))}"
                if ref else ''))
    line2 = (f"primary={primary} slots L0 visible {primary_vis}/{len(primary_slots)}  |  "
             f"geometry model-derived EXPERIMENTAL (B1.1 survey not authorized)")
    cv2.rectangle(img, (0, 0), (w, 42), (28, 28, 28), -1)
    cv2.putText(img, line1, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (235, 235, 235), 1, cv2.LINE_AA)
    cv2.putText(img, line2, (8, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                (190, 190, 190), 1, cv2.LINE_AA)
    return img


# ----------------------------------------------------------------------------- io
def _resolve(path_str):
    p = Path(path_str)
    if not p.is_absolute():
        p = (ROOT / path_str) if (ROOT / path_str).exists() else p
    return p


def load_detections_for(image_path, stations_result=None, min_side=12.0):
    if stations_result:
        return [d for d in stations_result.get('detections', [])
                if d.get('side_px', 99) >= min_side]
    img = cv2.imread(str(image_path))
    if img is None:
        raise SystemExit(f'cannot read {image_path}')
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    out = []
    for d in detect_markers(gray):
        if d['side_px'] < min_side:
            continue
        out.append({'marker_id': d.get('marker_id', d.get('id')),
                    'corners_px': d['corners_px'], 'center_px': d['center_px'],
                    'side_px': d['side_px']})
    return out


def run_one(scene, image_path, pose_world, target_facade, station=None,
            detections=None, refine=False, pose_source='amcl', free_z=False,
            image_meta=None):
    cam0 = camera_from_robot(pose_world, CAM_Z_M)
    detected = detections or []
    cam = cam0
    refinement = None
    source = pose_source
    if refine and detected:
        fit = refine_pose(scene, cam0, detected, free_z=free_z)
        if fit:
            cam = fit['camera']
            source = 'refined_aruco'
            refinement = {
                'markers_used': fit['markers_used'],
                'markers_rejected': fit['markers_rejected'],
                'rms_px': fit['rms_px'], 'max_px': fit['max_px'],
                'per_marker_rms_px': fit['per_marker_rms_px'],
                'delta_xy_m': round(math.dist((cam0[0], cam0[1]), (cam[0], cam[1])), 4),
                'delta_yaw_deg': round(math.degrees(
                    math.atan2(math.sin(cam[3] - cam0[3]), math.cos(cam[3] - cam0[3]))), 3),
                'initial_camera_world': {'x': cam0[0], 'y': cam0[1], 'z': cam0[2],
                                         'yaw': cam0[3]},
            }
    meta = {
        'station': station,
        'image_path': str(image_path),
        'source': source,
        'robot_world': {'x': pose_world[0], 'y': pose_world[1], 'yaw': pose_world[2]},
        'camera_world': {'x': cam[0], 'y': cam[1], 'z': cam[2], 'yaw': cam[3]},
        'refinement': refinement,
        **(image_meta or {}),
    }
    return map_image(scene, cam, target_facade=target_facade, pose_meta=meta)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--image')
    ap.add_argument('--pose', help='x,y,yaw_rad (robot footprint, world frame)')
    ap.add_argument('--pose-frame', choices=['world', 'map'], default='world')
    ap.add_argument('--station')
    ap.add_argument('--target-facade')
    ap.add_argument('--detections', help='perception result JSON (W2.50 format)')
    ap.add_argument('--detect', action='store_true', help='run ArUco detection on the image')
    ap.add_argument('--refine', action='store_true', help='refine pose from ArUco corners')
    ap.add_argument('--free-z', action='store_true', help='also fit camera height (diagnostic)')
    ap.add_argument('--out-json')
    ap.add_argument('--out-image')
    ap.add_argument('--manifest')
    ap.add_argument('--out-dir')
    ap.add_argument('--variants', default='amcl,refined',
                    help='manifest mode: comma list of amcl,refined,gt')
    args = ap.parse_args()
    scene = SceneModel()

    if args.manifest:
        man = json.loads(Path(args.manifest).read_text(encoding='utf-8'))
        outdir = Path(args.out_dir)
        outdir.mkdir(parents=True, exist_ok=True)
        variants = [v.strip() for v in args.variants.split(',') if v.strip()]
        index = []
        for vp in man['viewpoints']:
            img_path = _resolve(vp['image'])
            img = cv2.imread(str(img_path))
            if img is None:
                print(f'!! cannot read {img_path}')
                continue
            pose = vp.get('pose_world')
            if pose is None:
                m = vp['pose_map']
                pose = {'x': m['x'] - MAP_OFFSET[0], 'y': m['y'] - MAP_OFFSET[1],
                        'yaw': m['yaw']}
            pose_world = (pose['x'], pose['y'], pose['yaw'])
            res_json = None
            if vp.get('detections'):
                res_json = json.loads(_resolve(vp['detections']).read_text(encoding='utf-8'))
            detected = load_detections_for(img_path, res_json)
            for variant in variants:
                if variant == 'gt':
                    if not vp.get('gt_pose_world'):
                        continue
                    g = vp['gt_pose_world']
                    p = (g['x'], g['y'], g['yaw'])
                    res = run_one(scene, img_path, p, vp.get('target_facade'),
                                  vp['station'], detected, refine=False,
                                  pose_source='gt_diagnostic', image_meta=vp.get('meta'))
                else:
                    res = run_one(scene, img_path, pose_world, vp.get('target_facade'),
                                  vp['station'], detected,
                                  refine=(variant == 'refined'),
                                  pose_source='amcl', free_z=args.free_z,
                                  image_meta=vp.get('meta'))
                stem = f"{vp['station']}.{variant}"
                jp = outdir / f'{stem}.roi.json'
                jp.write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding='utf-8')
                op = outdir / f'{stem}.roi.png'
                overlay = draw_overlay(img, res, scene, detected)
                cv2.imwrite(str(op), overlay)
                if variant == 'refined':
                    oa = outdir / f'{stem}.roi_all.png'
                    cv2.imwrite(str(oa), draw_overlay(img, res, scene, detected, all_slots=True))
                index.append({'station': vp['station'], 'variant': variant,
                              'json': str(jp), 'image': str(op),
                              'summary': res['summary'],
                              'pose_source': res['pose']['source'],
                              'rms_px': (res['pose'].get('refinement') or {}).get('rms_px')})
                print(f'{stem}: facades={res["summary"]["facades"]} '
                      f'slots={res["summary"]["catalog_slot_rois"]} '
                      f'in_frame={res["summary"]["catalog_slot_rois_in_frame"]}')
        (outdir / 'index.json').write_text(json.dumps(
            {'schema_version': SCHEMA, 'viewpoints': index}, indent=1, ensure_ascii=False),
            encoding='utf-8')
        return 0

    if not args.image or not args.pose:
        raise SystemExit('need --image and --pose (or --manifest)')
    pose = [float(v) for v in args.pose.split(',')]
    if args.pose_frame == 'map':
        pose[0] -= MAP_OFFSET[0]
        pose[1] -= MAP_OFFSET[1]
    img = cv2.imread(args.image)
    if img is None:
        raise SystemExit(f'cannot read {args.image}')
    res_json = json.loads(Path(args.detections).read_text(encoding='utf-8')) if args.detections else None
    detected = load_detections_for(args.image, res_json)
    res = run_one(scene, args.image, tuple(pose), args.target_facade, args.station,
                  detected, refine=args.refine, pose_source='amcl', free_z=args.free_z)
    text = json.dumps(res, indent=1, ensure_ascii=False)
    if args.out_json:
        Path(args.out_json).write_text(text, encoding='utf-8')
        print(f'wrote {args.out_json}')
    else:
        print(text)
    if args.out_image:
        cv2.imwrite(args.out_image, draw_overlay(img, res, scene, detected))
        print(f'wrote {args.out_image}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
