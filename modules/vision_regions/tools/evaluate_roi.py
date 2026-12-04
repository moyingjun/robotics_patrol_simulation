#!/usr/bin/env python3
"""W2.54-B2-B — measure ROI mapping against the decoded ArUco markers.

For every real evidence frame and every pose variant (AMCL / refined / GT):
  * marker centre reprojection error  -> how far the ROI anchor is from the
    marker OpenCV actually decoded in that image;
  * ROI containment                   -> does the decoded state marker fall inside
    its own slot ROI polygon?
  * ROI assignment                    -> which slot ROI polygon contains it?
  * ROI displacement vs the refined pose -> how much the AMCL pose moves the box.

A slot ROI "maps correctly" when the state marker of that slot is contained by
that slot's own ROI polygon.  All state values in the images come from the
W2.50 scene spec; this script measures geometry only.

Outputs  outputs/roi_eval.json  and  outputs/contact_sheet.png
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import roi_mapper as R  # noqa: E402

W50 = ROOT / 'modules/vision_pipeline'
OUT = HERE / 'outputs'
MANIFEST = HERE / 'inputs/viewpoints.json'
VARIANTS = ['amcl', 'refined', 'gt']
BANDS = [(0.0, 2.5), (2.5, 4.5), (4.5, 99.0)]


def load_dets(station):
    p = W50 / f'evidence/results/{station}.json'
    return json.loads(p.read_text(encoding='utf-8'))['detections']


def slot_roi(result, slot_id):
    for f in result['facades']:
        for b in f['bays']:
            if b['slot_status'] == 'CATALOG' and b['slot_id'] == slot_id:
                return f, b
    return None, None


def point_in_quad(cx, cy, quad):
    if not quad or len(quad) < 3:
        return None
    poly = np.asarray(quad, dtype=np.float32)
    return cv2.pointPolygonTest(poly, (float(cx), float(cy)), False) >= 0


def centre_error(scene, cam, marker_id, detected_center):
    m = scene.markers[marker_id]
    pr = R.project_point(m['pattern_center_world'], cam, scene.K)
    if pr is None:
        return None
    return math.hypot(pr[0] - detected_center[0], pr[1] - detected_center[1])


def variant_stats():
    scene = R.SceneModel()
    man = json.loads(MANIFEST.read_text(encoding='utf-8'))
    rows, slot_rows = [], []
    for vp in man['viewpoints']:
        dets = load_dets(vp['station'])
        for variant in VARIANTS:
            jp = OUT / f"{vp['station']}.{variant}.roi.json"
            if not jp.exists():
                continue
            res = json.loads(jp.read_text(encoding='utf-8'))
            cam = R.pose_tuple(res)
            per = []
            contained = assigned = roi_present = 0
            for d in dets:
                mid = d['marker_id']
                slot_id = d.get('slot_id')
                if mid not in scene.markers or not slot_id:
                    continue
                err = centre_error(scene, cam, mid, d['center_px'])
                f, b = slot_roi(res, slot_id)
                status = 'ROI_ABSENT'
                inside = None
                if b is not None:
                    roi_present += 1
                    inside = point_in_quad(d['center_px'][0], d['center_px'][1],
                                           b['quad_clipped_px'])
                    if inside:
                        status = 'INSIDE'
                        contained += 1
                    else:
                        status = 'OUTSIDE'
                # which catalog ROI actually contains this marker?
                holders = []
                for ff in res['facades']:
                    for bb in ff['bays']:
                        if bb['slot_status'] != 'CATALOG':
                            continue
                        if point_in_quad(d['center_px'][0], d['center_px'][1],
                                         bb['quad_clipped_px']):
                            holders.append(bb['slot_id'])
                if slot_id in holders:
                    assigned += 1
                per.append({
                    'marker_id': mid, 'slot_id': slot_id,
                    'kind': d.get('kind'), 'distance_m': d.get('distance_m'),
                    'detected_center_px': d['center_px'],
                    'centre_error_px': None if err is None else round(err, 2),
                    'roi_status': status, 'contained': inside,
                    'roi_holders': holders,
                })
            errs = [p['centre_error_px'] for p in per if p['centre_error_px'] is not None]
            row = {
                'station': vp['station'], 'variant': variant,
                'pose_source': res['pose']['source'],
                'camera': res['pose']['camera_world'],
                'refinement': res['pose'].get('refinement'),
                'markers': len(per),
                'centre_error_px': _stats(errs),
                'contained': contained, 'assigned': assigned,
                'roi_present': roi_present,
                'containment_rate': round(contained / max(1, roi_present), 4),
                'assignment_rate': round(assigned / max(1, roi_present), 4),
                'per_marker': per,
            }
            rows.append(row)
            for p in per:
                slot_rows.append({'station': vp['station'], 'variant': variant, **p})
    return rows, slot_rows


def _stats(vals):
    if not vals:
        return None
    a = np.asarray(vals, float)
    return {'n': int(a.size), 'mean': round(float(a.mean()), 3),
            'median': round(float(np.median(a)), 3),
            'rmse': round(float(np.sqrt((a ** 2).mean())), 3),
            'max': round(float(a.max()), 3)}


def displacement(rows_by_key):
    """Pixel shift of each catalog slot's state-marker anchor when the AMCL pose
    is replaced by the ArUco-refined pose.  Only slots visible in the refined
    view are listed."""
    scene = R.SceneModel()
    out = []
    for st in sorted({r['station'] for r in rows_by_key}):
        amcl = next((r for r in rows_by_key if r['station'] == st and r['variant'] == 'amcl'), None)
        ref = next((r for r in rows_by_key if r['station'] == st and r['variant'] == 'refined'), None)
        if not amcl or not ref:
            continue
        f_r = json.loads((OUT / f'{st}.refined.roi.json').read_text(encoding='utf-8'))
        vis = {b['slot_id'] for f in f_r['facades'] for b in f['bays']
               if b['slot_status'] == 'CATALOG' and b['visible_fraction'] >= 0.05}
        cam_a = R.pose_tuple({'pose': {'camera_world': amcl['camera']}})
        cam_r = R.pose_tuple({'pose': {'camera_world': ref['camera']}})
        dis = []
        for sid in sorted(vis):
            s = scene.slots[sid]
            facade = next(f for f in scene.facades if f['facade_id'] == s['facade_id'])
            ry = facade['rack_pose'][1]
            u = (s['reference_pose_world_m'][1] - ry) * (1 if facade['face'] == 'west' else -1)
            anchor = scene.world_from_uv(facade, u, 0.58)
            pa = R.project_point(anchor, cam_a, scene.K)
            pr = R.project_point(anchor, cam_r, scene.K)
            if pa is None or pr is None:
                continue
            dis.append({'slot_id': sid,
                        'anchor_shift_px': round(math.hypot(pa[0] - pr[0], pa[1] - pr[1]), 1)})
        if dis:
            out.append({'station': st,
                        'mean_anchor_shift_px': round(float(np.mean(
                            [x['anchor_shift_px'] for x in dis])), 1),
                        'max_anchor_shift_px': max(x['anchor_shift_px'] for x in dis),
                        'slots': dis})
    return out


def contact_sheet(stations):
    tiles = []
    for st in stations:
        for variant in ('amcl', 'refined'):
            p = OUT / f'{st}.{variant}.roi.png'
            img = cv2.imread(str(p))
            if img is None:
                continue
            img = cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA)
            tag = 'AMCL pose' if variant == 'amcl' else 'ArUco-refined pose'
            cv2.putText(img, tag, (8, 352), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 240, 255) if variant == 'refined' else (60, 170, 250), 2, cv2.LINE_AA)
            tiles.append(img)
    if not tiles:
        return
    cols = 2
    rows = (len(tiles) + 1) // 2
    sheet = np.zeros((rows * 360, cols * 640, 3), np.uint8)
    for i, t in enumerate(tiles):
        sheet[(i // cols) * 360:(i // cols + 1) * 360, (i % cols) * 640:(i % cols + 1) * 640] = t
    cv2.imwrite(str(OUT / 'contact_sheet.png'), sheet)


def main():
    rows, slot_rows = variant_stats()
    disp = displacement(rows)
    bands = {}
    for lo, hi in BANDS:
        for variant in VARIANTS:
            vals = [s['centre_error_px'] for s in slot_rows
                    if s['variant'] == variant and s['centre_error_px'] is not None
                    and lo <= (s['distance_m'] or 0) < hi]
            key = f'{lo:g}-{hi:g}m' if hi < 90 else f'{lo:g}+m'
            bands.setdefault(key, {})[variant] = _stats(vals)
    summary = {}
    for variant in VARIANTS:
        rr = [r for r in rows if r['variant'] == variant]
        if not rr:
            continue
        summary[variant] = {
            'stations': len(rr),
            'markers': sum(r['markers'] for r in rr),
            'centre_error_px': _stats([p['centre_error_px'] for r in rr
                                       for p in r['per_marker']
                                       if p['centre_error_px'] is not None]),
            'contained': sum(r['contained'] for r in rr),
            'roi_present': sum(r['roi_present'] for r in rr),
            'containment_rate': round(sum(r['contained'] for r in rr) /
                                      max(1, sum(r['roi_present'] for r in rr)), 4),
            'assignment_rate': round(sum(r['assigned'] for r in rr) /
                                     max(1, sum(r['roi_present'] for r in rr)), 4),
            'containment_by_distance': {
                key: _containment(slot_rows, variant, lo, hi)
                for (lo, hi), key in zip(BANDS, bands.keys())
            },
        }
    out = {
        'schema_version': 'w254.b2b.roi_eval.v1',
        'generated_by': 'modules/vision_regions/tools/evaluate_roi.py',
        'inputs': {'manifest': MANIFEST.as_posix(),
                   'detections': 'modules/vision_pipeline/evidence/results/*.json',
                   'roi_json': 'modules/vision_regions/outputs/*.roi.json'},
        'definition': {
            'centre_error_px': 'projected marker pattern centre vs decoded ArUco centre',
            'contained': 'decoded marker centre inside its own slot ROI polygon',
            'assigned': 'decoded marker centre inside the correct slot ROI (same as contained '
                        'when the ROI exists; a wrong slot counts as an assignment error)',
            'gt_variant': 'diagnostic only; not available in the field',
        },
        'summary': summary,
        'distance_bands': bands,
        'roi_displacement_amcl_vs_refined': disp,
        'stations': rows,
    }
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'roi_eval.json').write_text(json.dumps(out, indent=1, ensure_ascii=False),
                                       encoding='utf-8')
    contact_sheet([v['station'] for v in json.loads(MANIFEST.read_text(encoding='utf-8'))['viewpoints']])
    print(json.dumps(summary, indent=1))
    print('displacement', json.dumps(disp, indent=1))


def _containment(slot_rows, variant, lo, hi):
    sub = [s for s in slot_rows if s['variant'] == variant
           and s['distance_m'] is not None and lo <= s['distance_m'] < hi]
    if not sub:
        return None
    return {'n': len(sub), 'contained': sum(1 for s in sub if s['contained']),
            'rate': round(sum(1 for s in sub if s['contained']) / len(sub), 3)}


if __name__ == '__main__':
    main()
