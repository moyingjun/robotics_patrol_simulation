#!/usr/bin/env python3
"""W2.50 — semantic perception for the warehouse scene.

Pipeline (all measurements, no invented semantics)
  1. image quality gate      : Laplacian variance, brightness, clipped/dark ratios
  2. marker backend          : OpenCV ArUco DICT_4X4_50 on geometry-built markers
  3. identity                : marker id -> bin / empty placard (scene_ground_truth.json)
  4. slot state              : OCCUPIED  = the bin's own marker decoded on the bay
                               EMPTY     = the empty-slot placard decoded on the bay
                               UNKNOWN   = bay in view but its state marker not decoded
                                           (never reported as vacant)
                               NOT_VISIBLE / LOW_QUALITY
  5. geometry                : solvePnP (IPPE) -> distance, reprojection error, and a world
                               position estimate using the robot pose + fixed camera mount

No confidence value is emitted: ArUco reports no probability, so the output carries
`confidence: null` plus the measurable detection quality (marker px, reprojection px).
`backend` names the detector so a YOLO/other backend can replace `detect_markers`
without touching the state logic.

Usage
  perception.py --image IMG --pose "x,y,yaw_rad" [--out OUT.json] [--station NAME]
  perception.py --manifest manifest.json --out-dir DIR
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import cv2.aruco as a
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
W50 = Path(__file__).resolve().parents[1]
GT_FILE = W50 / 'scene_ground_truth.json'

# camera: /inspection/camera/image, SDF horizontal_fov 1.1, 960x540
CAM_HFOV = 1.1
CAM_W, CAM_H = 960, 540
CAM_MOUNT = (0.08, 0.0, 0.55)     # base_link -> camera, SDF <pose>0.08 0 0.55</pose>

# W2.47 quality thresholds (reused unchanged)
LAP_BLUR = 40.0
DARK_MEAN = 45.0
BRIGHT_MEAN = 215.0
CLIP_LIMIT = 5.0
DARK_LIMIT = 25.0

MIN_MARKER_PX = 18.0              # below this the 6x6 grid cannot be trusted
MAX_REPROJ_PX = 3.0               # mean corner reprojection error


def camera_matrix(w=CAM_W, h=CAM_H, hfov=CAM_HFOV):
    fx = (w / 2.0) / math.tan(hfov / 2.0)
    return np.array([[fx, 0, w / 2.0], [0, fx, h / 2.0], [0, 0, 1]], dtype=np.float64), fx


def image_quality(gray):
    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    mean = float(gray.mean())
    clipped = float((gray >= 250).mean() * 100.0)
    dark = float((gray <= 25).mean() * 100.0)
    reasons = []
    if lap_var < LAP_BLUR:
        reasons.append(f'blur(laplacian={lap_var:.1f}<{LAP_BLUR})')
    if mean < DARK_MEAN:
        reasons.append(f'dark(mean={mean:.1f}<{DARK_MEAN})')
    if mean > BRIGHT_MEAN:
        reasons.append(f'overexposed(mean={mean:.1f}>{BRIGHT_MEAN})')
    if clipped > CLIP_LIMIT:
        reasons.append(f'clipped({clipped:.1f}%>{CLIP_LIMIT})')
    if dark > DARK_LIMIT:
        reasons.append(f'underexposed({dark:.1f}%>{DARK_LIMIT})')
    return {
        'status': 'OK' if not reasons else 'LOW_QUALITY',
        'reasons': reasons,
        'laplacian_var': round(lap_var, 2),
        'mean_brightness': round(mean, 2),
        'clipped_pct': round(clipped, 2),
        'dark_pct': round(dark, 2),
    }


def detect_markers(gray, dictionary=None, params=None):
    """Backend: OpenCV ArUco. Returns [{id, corners_px, center_px, side_px}]."""
    dictionary = dictionary or a.Dictionary_get(a.DICT_4X4_50)
    params = params or a.DetectorParameters_create()
    params.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
    corners, ids, _ = a.detectMarkers(gray, dictionary, parameters=params)
    out = []
    if ids is None:
        return out
    for c, mid in zip(corners, ids.ravel()):
        pts = c.reshape(4, 2).astype(np.float64)
        side = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
        out.append({'id': int(mid), 'corners_px': pts.round(2).tolist(),
                    'center_px': pts.mean(axis=0).round(2).tolist(),
                    'side_px': round(side, 2)})
    return out


def solve_marker_pose(corners_px, K, marker_size):
    """Marker pose in the optical frame (z forward), plus reprojection error."""
    h = marker_size / 2.0
    objp = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    imgp = np.asarray(corners_px, dtype=np.float64)
    flags = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
    ok, rvec, tvec = cv2.solvePnP(objp, imgp, K, None, flags=flags)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, None)
    err = float(np.linalg.norm(proj.reshape(-1, 2) - imgp, axis=1).mean())
    return {'t_cam': tvec.reshape(3).tolist(), 'reproj_px': round(err, 3)}


def camera_world_pose(robot_pose):
    """Robot pose is (x, y, yaw[rad]) in world; camera is fixed on base_link."""
    x, y, yaw = robot_pose
    ox, oy, oz = CAM_MOUNT
    cx = x + ox * math.cos(yaw) - oy * math.sin(yaw)
    cy = y + ox * math.sin(yaw) + oy * math.cos(yaw)
    return (cx, cy, oz, yaw)


def optical_to_world(t_cam, cam):
    """Optical (x right, y down, z forward) -> world xyz."""
    cx, cy, cz, yaw = cam
    tx, ty, tz = t_cam
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    return (np.array([cx, cy, cz]) + right * tx + down * ty + fwd * tz).tolist()


def project_world(pt, cam, K):
    """Project a world point into the image. Returns (u, v, depth_z) or None."""
    cx, cy, cz, yaw = cam
    d = np.array(pt, dtype=np.float64) - np.array([cx, cy, cz])
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    z = float(d @ fwd)
    if z <= 0.05:
        return None
    x = float(d @ right)
    y = float(d @ down)
    u = K[0, 0] * x / z + K[0, 2]
    v = K[1, 1] * y / z + K[1, 2]
    return (u, v, z)


def annotate(image_bgr, result):
    """Draw detections + a status banner. The returned BGR image is evidence only;
    every number in it comes from `result`, nothing is invented."""
    img = image_bgr.copy()
    state_of = {s['slot_id']: s['state'] for s in result.get('slots', [])}
    for di, d in enumerate(result.get('detections', [])):
        pts = np.asarray(d['corners_px'], dtype=np.int32)
        if d['kind'] == 'bin':
            color = (60, 190, 60)
        elif d['kind'] == 'empty_placard':
            color = (40, 170, 235)
        else:
            color = (60, 60, 220)
        cv2.polylines(img, [pts], True, color, 2)
        cx, cy = int(d['center_px'][0]), int(d['center_px'][1])
        label = f"id={d['marker_id']} {d['kind']}"
        if d.get('object_id'):
            label += f" {d['object_id']}"
        if d.get('slot_id'):
            label += f" @{d['slot_id']} {state_of.get(d['slot_id'], '')}"
        label += f" {d['distance_m']:.2f}m"
        # stagger labels so several markers at the same height stay readable
        ty = cy - 12 - 15 * (di % 4)
        ty = max(ty, 44)
        tx = min(max(cx - 90, 4), img.shape[1] - 8 * len(label) - 4)
        cv2.putText(img, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (20, 20, 20), 3, cv2.LINE_AA)
        cv2.putText(img, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, color, 1, cv2.LINE_AA)
    s, q = result.get('summary', {}), result.get('quality', {})
    banner = (f"{result.get('backend', '')} quality={q.get('status', '?')} "
              f"detected={s.get('markers_detected', 0)} occupied={s.get('occupied', 0)} "
              f"empty={s.get('empty', 0)} unknown={s.get('unknown', 0)}")
    cv2.rectangle(img, (0, 0), (img.shape[1], 32), (32, 32, 32), -1)
    cv2.putText(img, banner, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (240, 240, 240), 1, cv2.LINE_AA)
    return img


class PerceptionEngine:
    """Marker-identity state machine.

    GT is used ONLY as the physical scene description (which marker belongs to
    which bay and where that bay is). The reported state always comes from what
    was actually decoded in the image.
    """

    def __init__(self, gt_file=GT_FILE):
        self.gt = json.loads(Path(gt_file).read_text(encoding='utf-8'))
        self.slots = {s['slot_id']: s for s in self.gt['slots']}
        self.bins = {b['bin_id']: b for b in self.gt['bins']}
        self.bin_by_slot = {b['slot_id']: b for b in self.gt['bins']}
        self.marker_slot = {s['marker_id']: s for s in self.gt['slots']}
        self.marker_bin = {b['marker_id']: b for b in self.gt['bins']}
        self.K, self.fx = camera_matrix()
        self.marker_size = self.gt.get('marker_size_m', 0.24)

    def _facing_ok(self, slot, cam):
        if slot.get('face') == 'west':
            return cam[0] < slot['pose_world'][0]
        return cam[0] > slot['pose_world'][0]

    def analyse(self, image_bgr, robot_pose, station=None, image_meta=None):
        h, w = image_bgr.shape[:2]
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        q = image_quality(gray)
        cam = camera_world_pose(robot_pose)
        raw = detect_markers(gray) if q['status'] == 'OK' else []
        detections, by_id = [], {}
        for d in raw:
            if d['side_px'] < MIN_MARKER_PX:
                continue
            pose = solve_marker_pose(d['corners_px'], self.K, self.marker_size)
            if pose is None or pose['reproj_px'] > MAX_REPROJ_PX:
                continue
            mid = d['id']
            # bin ids are a subset of slot marker ids (a bin marker IS its bay's state
            # marker), so the bin table must be consulted first
            if mid in self.marker_bin:
                b = self.marker_bin[mid]
                kind, slot_id, object_id = 'bin', b['slot_id'], b['bin_id']
                extra = {'class': b['class'], 'sku': b.get('sku')}
            elif mid in self.marker_slot:
                slot = self.marker_slot[mid]
                kind, slot_id, object_id = 'empty_placard', slot['slot_id'], slot['slot_id']
                extra = {}
            else:
                kind, slot_id, object_id, extra = 'unregistered_marker', None, None, {}
            rec = {
                'marker_id': mid, 'kind': kind, 'slot_id': slot_id, 'object_id': object_id,
                'corners_px': d['corners_px'], 'center_px': d['center_px'],
                'side_px': d['side_px'], 'distance_m': round(float(pose['t_cam'][2]), 3),
                'reproj_px': pose['reproj_px'],
                'world_estimate': [round(v, 4) for v in optical_to_world(pose['t_cam'], cam)],
                'confidence': None,
                'confidence_note': 'ArUco gives no probability; use side_px and reproj_px',
                **extra,
            }
            detections.append(rec)
            by_id[mid] = rec

        slots_out = []
        for sid, s in self.slots.items():
            mid = s['marker_id']
            kind_expected = s['marker_kind']
            proj = project_world(s['pose_world'], cam, self.K)
            in_frame = bool(proj and 0 <= proj[0] < w and 0 <= proj[1] < h)
            geo_visible = bool(in_frame and self._facing_ok(s, cam))
            seen = by_id.get(mid)
            rec = {'slot_id': sid, 'rack_id': s['rack_id'], 'face': s['face'],
                   'state_marker_id': mid, 'state_marker_kind': kind_expected,
                   'bin_id': s.get('bin_id')}
            if q['status'] != 'OK':
                rec.update({'state': 'LOW_QUALITY', 'status': 'LOW_QUALITY',
                            'basis': 'image quality gate failed: ' + '; '.join(q['reasons'])})
            elif seen is not None:
                state = 'OCCUPIED' if seen['kind'] == 'bin' else 'EMPTY'
                rec.update({'state': state, 'status': 'DETECTED',
                            'detected_marker_id': mid,
                            'basis': f'{seen["kind"]} marker {mid} decoded'})
            elif geo_visible:
                rec.update({'state': 'UNKNOWN', 'status': 'NOT_DETECTED',
                            'basis': f'bay projects into frame but state marker {mid} '
                                     f'({kind_expected}) was not decoded'})
            else:
                rec.update({'state': 'UNKNOWN', 'status': 'NOT_VISIBLE',
                            'basis': 'bay not facing the camera / outside frame'})
            slots_out.append(rec)

        summary = {
            'markers_detected': len(detections),
            'slot_detected': sum(1 for r in slots_out if r['status'] == 'DETECTED'),
            'occupied': sum(1 for r in slots_out if r['state'] == 'OCCUPIED'),
            'empty': sum(1 for r in slots_out if r['state'] == 'EMPTY'),
            'unknown': sum(1 for r in slots_out if r['state'] == 'UNKNOWN'),
            'not_visible': sum(1 for r in slots_out if r['status'] == 'NOT_VISIBLE'),
        }
        return {
            'backend': 'aruco_geometry_v1',
            'dictionary': 'DICT_4X4_50',
            'station': station,
            'image': {'width': w, 'height': h, **(image_meta or {})},
            'quality': q,
            'robot_pose_world': {'x': robot_pose[0], 'y': robot_pose[1], 'yaw': robot_pose[2]},
            'camera_world_pose': {'x': cam[0], 'y': cam[1], 'z': cam[2], 'yaw': cam[3]},
            'camera_model': {'fx': round(self.fx, 3), 'fy': round(self.fx, 3),
                             'cx': self.K[0, 2], 'cy': self.K[1, 2]},
            'detections': detections,
            'slots': slots_out,
            'summary': summary,
        }

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--image')
    ap.add_argument('--pose', help='x,y,yaw_rad in world frame')
    ap.add_argument('--station')
    ap.add_argument('--out')
    ap.add_argument('--manifest')
    ap.add_argument('--out-dir')
    ap.add_argument('--gt', default=str(GT_FILE))
    args = ap.parse_args()
    eng = PerceptionEngine(args.gt)

    if args.manifest:
        entries = json.loads(Path(args.manifest).read_text(encoding='utf-8'))
        outdir = Path(args.out_dir)
        outdir.mkdir(parents=True, exist_ok=True)
        for e in entries:
            img = cv2.imread(e['image'])
            if img is None:
                raise SystemExit(f'cannot read {e["image"]}')
            res = eng.analyse(img, tuple(e['pose_world']), e.get('station'),
                              {'file': e['image'], 't_sim': e.get('t_sim')})
            p = outdir / (Path(e['image']).stem + '.perception.json')
            p.write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding='utf-8')
            print(f'{p}  markers={res["summary"]["markers_detected"]} '
                  f'occupied={res["summary"]["occupied"]} empty={res["summary"]["empty"]} '
                  f'unknown={res["summary"]["unknown"]}')
        return 0

    if not args.image or not args.pose:
        raise SystemExit('need --image and --pose (or --manifest)')
    pose = [float(v) for v in args.pose.split(',')]
    img = cv2.imread(args.image)
    if img is None:
        raise SystemExit(f'cannot read {args.image}')
    res = eng.analyse(img, tuple(pose), args.station, {'file': args.image})
    text = json.dumps(res, indent=1, ensure_ascii=False)
    if args.out:
        Path(args.out).write_text(text, encoding='utf-8')
        print(f'wrote {args.out}')
    else:
        print(text)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
