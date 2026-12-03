#!/usr/bin/env python3
"""W2.54-B2-B — ROI plan for all 19 route observation stations (no images).

The 19 observation waypoints of the W2.49 route have fixed target facades and
poses.  This script runs the same mapper on those planned poses, so the ROI
mapping is not limited to the five frames that happen to exist.  Outputs are
design-time projections in the PLANNED pose; live AMCL will shift them, which is
exactly why roi_mapper.py can refine from ArUco.

Outputs  outputs/planned/<station>.roi.json  and  outputs/planned_coverage.json
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import roi_mapper as R  # noqa: E402

ROUTE = ROOT / 'artifacts/w2_49/routes/patrol_route_v2_s050.json'
OUT = HERE / 'outputs' / 'planned'


def main():
    route = json.loads(ROUTE.read_text(encoding='utf-8'))
    scene = R.SceneModel()
    obs = [w for w in route['waypoints'] if w.get('role') == 'observe']
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    slot_vis = {}
    for w in obs:
        pose = (w['world'][0], w['world'][1], w['yaw'])
        cam = R.camera_from_robot(pose)
        meta = {
            'station': w['name'],
            'source': 'planned_route',
            'robot_world': {'x': pose[0], 'y': pose[1], 'yaw': pose[2]},
            'camera_world': {'x': cam[0], 'y': cam[1], 'z': cam[2], 'yaw': cam[3]},
            'refinement': None,
            'route_file': ROUTE.as_posix(),
            'route_index': w['index'],
            'note': 'design-time pose; no image and no ArUco refinement',
        }
        res = R.map_image(scene, cam, target_facade=w['target'], pose_meta=meta)
        (OUT / f"{w['name']}.roi.json").write_text(
            json.dumps(res, indent=1, ensure_ascii=False), encoding='utf-8')
        prim = next((f for f in res['facades'] if f['facade_id'] == w['target']), None)
        vis = [b['slot_id'] for b in (prim['bays'] if prim else [])
               if b['slot_status'] == 'CATALOG' and b['visible_fraction'] >= 0.10]
        for sid in vis:
            slot_vis.setdefault(sid, []).append(w['name'])
        rows.append({
            'station': w['name'], 'target_facade': w['target'],
            'pose_world': {'x': pose[0], 'y': pose[1], 'yaw': pose[2]},
            'distance_m': prim['distance_m'] if prim else None,
            'view_angle_deg': prim['view_angle_deg'] if prim else None,
            'catalog_slots_visible': vis,
            'facades_in_frame': [f['facade_id'] for f in res['facades']],
            'summary': res['summary'],
        })
        print(f"{w['name']:16s} {w['target']:10s} slots={vis} "
              f"d={rows[-1]['distance_m']} facades={len(res['facades'])}")
    all_slots = sorted(scene.slots)
    coverage = {
        'schema_version': 'w254.b2b.planned_coverage.v1',
        'route': ROUTE.as_posix(),
        'stations': len(rows),
        'catalog_slots': all_slots,
        'slot_visible_from': slot_vis,
        'slot_coverage_ge_0.10': f"{len(slot_vis)}/{len(all_slots)}",
        'rows': rows,
    }
    (HERE / 'outputs' / 'planned_coverage.json').write_text(
        json.dumps(coverage, indent=1, ensure_ascii=False), encoding='utf-8')
    print('coverage', coverage['slot_coverage_ge_0.10'], 'of', len(all_slots),
          'slots from', len(rows), 'planned stations')


if __name__ == '__main__':
    main()
