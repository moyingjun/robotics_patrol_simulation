#!/usr/bin/env python3
"""W2.54-B2-B — estimate the inspection camera height from the real frames.

W2.50 assumes camera z = 0.55 m.  The robot SDF puts the sensor 0.55 m above
base_link and base_link 0.01 m above base_footprint, so 0.56 m is the model
value; the Gazebo model pose can add a few mm.  This script fits the fourth
parameter (camera z) from the decoded ArUco corners of the five evidence views
and reports the residual gained by using the fitted height.

Diagnostic only: the fit uses the GT robot pose (x, y, yaw) from W2.50's
reports/perception_eval.json, which is not available in the field.  The field
value is the fixed CAM_Z_M constant in roi_mapper.py (0.567).

Output  outputs/camera_height_fit.json
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import roi_mapper as R  # noqa: E402

W50 = ROOT / 'modules/vision_pipeline'


def main():
    scene = R.SceneModel()
    gt = json.loads((W50 / 'reports/perception_eval.json').read_text(encoding='utf-8'))
    rows = []
    for st in gt['stations']:
        name = st['station']
        res = json.loads((W50 / f'evidence/results/{name}.json').read_text(encoding='utf-8'))
        dets = [d for d in res['detections'] if d['marker_id'] in scene.markers]
        g = st['robot_pose_gt_world']
        pose = (g['x'], g['y'], g['yaw'])
        row = {'station': name, 'markers': len(dets), 'gt_pose_world': g,
               'fixed_z': {}}
        for z in (0.55, 0.56, 0.567):
            cam = R.camera_from_robot(pose, z)
            fit = R.refine_pose(scene, cam, dets, free_z=False)
            row['fixed_z'][str(z)] = {'rms_px': fit['rms_px'], 'max_px': fit['max_px'],
                                      'camera': {'x': round(fit['camera'][0], 4),
                                                 'y': round(fit['camera'][1], 4),
                                                 'yaw': round(fit['camera'][3], 5)}}
        cam0 = R.camera_from_robot(pose, 0.56)
        fit = R.refine_pose(scene, cam0, dets, free_z=True)
        row['free_z'] = {'z_m': round(fit['camera'][2], 4),
                         'x': round(fit['camera'][0], 4),
                         'y': round(fit['camera'][1], 4),
                         'yaw': round(fit['camera'][3], 5),
                         'rms_px': fit['rms_px'], 'max_px': fit['max_px']}
        rows.append(row)
        print(f"{name:16s} z_fit={row['free_z']['z_m']:.4f}  "
              f"rms(z=0.55)={row['fixed_z']['0.55']['rms_px']:.2f}  "
              f"rms(z=0.56)={row['fixed_z']['0.56']['rms_px']:.2f}  "
              f"rms(z=0.567)={row['fixed_z']['0.567']['rms_px']:.2f}  "
              f"rms(free)={row['free_z']['rms_px']:.2f}")
    zs = [r['free_z']['z_m'] for r in rows]
    out = {
        'schema_version': 'w254.b2b.camera_height_fit.v1',
        'generated_by': 'modules/vision_regions/tools/fit_camera_height.py',
        'method': 'free-height 4-DOF Gauss-Newton on decoded ArUco corners; '
                  'GT x/y/yaw as the initial pose (diagnostic only)',
        'model_expectation_m': 0.56,
        'w250_assumed_m': 0.55,
        'fit_mean_m': round(float(np.mean(zs)), 4),
        'fit_median_m': round(float(np.median(zs)), 4),
        'fit_range_m': [round(float(min(zs)), 4), round(float(max(zs)), 4)],
        'used_for_roi_m': R.CAM_Z_M,
        'stations': rows,
    }
    (HERE / 'outputs').mkdir(parents=True, exist_ok=True)
    (HERE / 'outputs/camera_height_fit.json').write_text(
        json.dumps(out, indent=1, ensure_ascii=False), encoding='utf-8')
    print('mean', out['fit_mean_m'], 'median', out['fit_median_m'],
          'range', out['fit_range_m'])


if __name__ == '__main__':
    main()
