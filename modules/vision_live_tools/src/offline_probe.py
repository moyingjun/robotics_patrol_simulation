#!/usr/bin/env python3
"""W2.54-B2-F — static pre-flight: run the LIVE pipeline on a W2.50 archived frame.

This exercises exactly the code path the ROS node uses (marker decode -> gated B2-B
refinement -> B2-A detection -> B2-E slot volumes/assignment), with no ROS and no
Gazebo.  It is a regression check before the real-time run, NOT a substitute for it.

    python3 src/offline_probe.py --station obs_b_m_west
    python3 src/offline_probe.py --image IMG --pose x,y,yaw --name custom
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
W50 = ROOT / 'modules/vision_pipeline'
VIEWPOINTS = ROOT / 'modules/vision_regions/inputs/viewpoints.json'

from b2f_pipeline import LivePipeline  # noqa: E402


def load_viewpoint(station):
    vps = json.loads(VIEWPOINTS.read_text(encoding='utf-8'))['viewpoints']
    for v in vps:
        if v['station'] == station:
            return v
    raise SystemExit(f'unknown station {station!r}; have '
                     f'{[v["station"] for v in vps]}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--station', help='W2.50/B2-B viewpoint name (uses its GT pose)')
    ap.add_argument('--image')
    ap.add_argument('--pose', help='x,y,yaw (world footprint)')
    ap.add_argument('--name', help='output base name')
    ap.add_argument('--out-dir', type=Path, default=HERE / 'viz')
    ap.add_argument('--no-refine', action='store_true')
    args = ap.parse_args()

    pose_source = 'cli'
    if args.station:
        v = load_viewpoint(args.station)
        image = ROOT / v['image']
        p = v['gt_pose_world']
        pose = (p['x'], p['y'], p['yaw'])
        name = args.name or v['station']
        pose_source = 'viewpoints.gt_pose_world'
    elif args.image and args.pose:
        image = Path(args.image)
        pose = tuple(float(x) for x in args.pose.split(','))
        name = args.name or image.stem
    else:
        raise SystemExit('give --station or --image/--pose')

    bgr = cv2.imread(str(image))
    if bgr is None:
        raise SystemExit(f'cannot read {image}')

    pipe = LivePipeline(refine=not args.no_refine)
    result, cam = pipe.process(bgr, pose)
    hud = [
        f"OFFLINE PROBE {name} pose={pose_source} ({pose[0]:.3f},{pose[1]:.3f},"
        f"{pose[2]:.3f}) src={result['pose']['source']}",
        f"dets={result['counts']['detections']} assigned={result['counts']['assigned']} "
        f"unknown={result['counts']['unknown']} markers={result['counts']['markers']} "
        f"visible_slots={result['counts']['visible_slots']}",
    ]
    viz = LivePipeline.draw(bgr, result, hud)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    out_img = args.out_dir / f'probe_{name}.jpg'
    out_json = args.out_dir / f'probe_{name}.json'
    cv2.imwrite(str(out_img), viz)
    ref = result['pose'].get('refinement') or {}
    payload = {
        'schema': 'w254.b2f.probe.v1',
        'name': name, 'image': str(image), 'pose_source': pose_source,
        'pose_world_in': {'x': pose[0], 'y': pose[1], 'yaw': pose[2]},
        'pose': result['pose'],
        'counts': result['counts'],
        'timings_ms': result['timings_ms'],
        'markers': result['markers'],
        'detections': [{
            'index': d['index'], 'bbox': d['bbox'], 'score': d['score'],
            'slot_id': d['slot_id'], 'distance_m': d['distance_m'],
            'reason': (d['mapping'] or {}).get('reason'),
            'best': (d['mapping'] or {}).get('best'),
        } for d in result['detections']],
        'slot_visibility': result['slot_visibility'],
        'slot_rois': {sid: {k: v[k] for k in ('distance_m', 'area_px', 'bbox_px')}
                      for sid, v in result['slot_rois'].items()},
    }
    out_json.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')

    print(f'image      : {image}')
    print(f'pose in    : world ({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}) [{pose_source}]')
    print(f'pose used  : {result["pose"]["source"]}'
          + (f' rms={ref.get("rms_px")}px dxy={ref.get("delta_xy_m")}m '
             f'dyaw={ref.get("delta_yaw_deg")}deg' if ref else '')
          + (f' rejected={result["pose"]["refine_rejected"]}'
             if result['pose']['refine_rejected'] else ''))
    print(f'markers    : {[m["marker_id"] for m in result["markers"]]}')
    print(f'visible    : {[s for s, v in result["slot_visibility"].items() if v["visible"]]}')
    for d in result['detections']:
        print(f'  d{d["index"]} {d["slot_id"] or "UNKNOWN"} '
              f'{(d["mapping"] or {}).get("reason")} bbox={d["bbox"]} '
              f'dist={d["distance_m"]} score={d["score"]}')
    print(f'viz        : {out_img}')
    print(f'json       : {out_json}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
