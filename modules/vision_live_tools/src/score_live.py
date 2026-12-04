#!/usr/bin/env python3
"""W2.54-B2-F — score a live run against W2.50 scene ground truth.

Ground truth is used ONLY here, after the live records were produced.  The live node
and the B2-A/B/E chain never read it.

    python3 src/score_live.py --run runs/live_2026..._1234

Writes <run>/score.json and prints a per-slot table.

Scoring rules (fixed before the run):
  * a slot is scored only in frames where the pipeline's own ray test says it is
    unoccluded and in frame (slot_visibility.visible == true);
  * OCCUPIED slot: assignment rate = frames with >=1 detection assigned to that slot
    / visible frames; marker rate = frames where that slot's own ArUco marker decoded;
  * EMPTY slot: every assigned detection is a false assignment (target 0) -- an empty
    slot is never inferred from a missing detection, only reported as not assigned;
  * distance split at 4 m, the B2-E/B2-A documented reliable near-field (<=4 m recall
    93.1 % vs 59.3 % at 4-7 m).  Far visible slots are reported, not counted as a
    near-field failure.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
ART = ROOT / 'modules'
W50 = ART / 'vision_pipeline'
sys.path.insert(0, str(W50 / 'tools'))
import gt_pose_at  # noqa: E402

RELIABLE_M = 4.0   # B2-A/B2-E documented reliable near field (<=4 m recall 93.1 %)


def stats(vals):
    if not vals:
        return None
    return {'n': len(vals), 'mean': round(sum(vals) / len(vals), 4),
            'max': round(max(vals), 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--gt', default=str(W50 / 'scene_ground_truth.json'))
    ap.add_argument('--out', help='default <run>/score.json')
    args = ap.parse_args()

    run = Path(args.run)
    records = [json.loads(line) for line in
               (run / 'records.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    gt = json.loads(Path(args.gt).read_text(encoding='utf-8'))
    slots = {s['slot_id']: s for s in gt['slots']}

    ok = [r for r in records if (r.get('tf') or {}).get('ok') and r.get('pose')]
    per_slot = {sid: {'state_gt': s['state'], 'marker_kind': s['marker_kind'],
                      'marker_id': s['marker_id'], 'frames_visible': 0,
                      'frames_assigned': 0, 'det_hits': 0, 'marker_frames': 0,
                      'roi_distance_m': None}
                for sid, s in slots.items()}
    unknown_reasons = Counter()
    det_total = det_assigned = 0
    frames_all_occupied_hit = 0
    frames_with_visible_occupied = 0
    tf_ages, latest_ages = [], []

    for r in ok:
        assigned = Counter(d['slot_id'] for d in r['detections'] if d['slot_id'])
        det_total += len(r['detections'])
        det_assigned += sum(assigned.values())
        for d in r['detections']:
            if not d['slot_id']:
                unknown_reasons[(d.get('mapping') or {}).get('reason', 'unknown')] += 1
        markers_seen = {m['marker_id'] for m in r.get('markers', [])}
        if r.get('timing', {}).get('e2e_sim_s') is not None:
            tf_ages.append(r['timing']['e2e_sim_s'])
        age = (r.get('tf') or {}).get('latest_age_s')
        if age is not None:
            latest_ages.append(abs(age))
        occupied_visible = 0
        occupied_hit = 0
        for sid, vis in r.get('slot_visibility', {}).items():
            if sid not in per_slot or not vis.get('visible'):
                continue
            st = per_slot[sid]
            roi = (r.get('slot_rois') or {}).get(sid) or {}
            if roi.get('distance_m') is not None:
                st['roi_distance_m'] = roi['distance_m']
            st['frames_visible'] += 1
            if sid in assigned:
                st['frames_assigned'] += 1
                st['det_hits'] += assigned[sid]
            if slots[sid]['marker_id'] in markers_seen:
                st['marker_frames'] += 1
            near = (roi.get('distance_m') if roi.get('distance_m') is not None else 99.0) \
                <= RELIABLE_M
            if slots[sid]['state'] == 'OCCUPIED' and near:
                occupied_visible += 1
                if sid in assigned:
                    occupied_hit += 1
        if occupied_visible:
            frames_with_visible_occupied += 1
            if occupied_hit == occupied_visible:
                frames_all_occupied_hit += 1

    for st in per_slot.values():
        fv = st['frames_visible']
        st['assignment_rate'] = round(st['frames_assigned'] / fv, 4) if fv else None
        st['marker_rate'] = round(st['marker_frames'] / fv, 4) if fv else None
        near = (st['roi_distance_m'] if st['roi_distance_m'] is not None else 99.0) \
            <= RELIABLE_M
        st['near_field'] = near
        if not fv:
            st['verdict'] = 'NO_VISIBLE_FRAMES'
        elif st['state_gt'] == 'OCCUPIED' and not near:
            st['verdict'] = f'FAR_FIELD_{st["frames_assigned"]}_OF_{fv}'
        elif st['state_gt'] == 'OCCUPIED':
            st['verdict'] = ('DETECTED_EVERY_VISIBLE_FRAME'
                             if st['frames_assigned'] == fv else
                             f'DETECTED_{st["frames_assigned"]}_OF_{fv}')
        else:
            st['verdict'] = ('NO_FALSE_ASSIGNMENT' if st['frames_assigned'] == 0 else
                             f'FALSE_ASSIGNMENT_IN_{st["frames_assigned"]}_FRAMES')

    tf_vs_gt = None
    gt_file = next((p for p in (run / 'gt_raw.jsonl.gz', run / 'gt_raw.jsonl')
                    if p.exists()), None)
    if gt_file:
        rows = gt_pose_at.load(gt_file)
        pos, yaw = [], []
        for r in ok:
            g = gt_pose_at.nearest(rows, r['sim_stamp'])
            if not g:
                continue
            p = r['pose']['robot_world']
            pos.append(math.dist((p['x'], p['y']), (g['world']['x'], g['world']['y'])))
            dy = math.atan2(math.sin(p['yaw'] - g['world']['yaw']),
                            math.cos(p['yaw'] - g['world']['yaw']))
            yaw.append(abs(math.degrees(dy)))
        tf_vs_gt = {'gt_file': str(gt_file), 'position_m': stats(pos),
                    'yaw_deg': stats(yaw),
                    'note': 'TF map->base_footprint at image stamp vs Gazebo GT model '
                            'pose; GT model pose is base_link, x/y/yaw identical'}

    out = {
        'schema': 'w254.b2f.score.v1',
        'run': str(run),
        'frames': {'total': len(records), 'tf_ok': len(ok),
                   'tf_failed': len(records) - len(ok)},
        'detections': {'total': det_total, 'assigned': det_assigned,
                       'unknown': det_total - det_assigned,
                       'unknown_reasons': dict(unknown_reasons)},
        'frame_level': {'reliable_range_m': RELIABLE_M,
                        'frames_with_near_occupied_visible': frames_with_visible_occupied,
                        'frames_all_near_occupied_detected': frames_all_occupied_hit,
                        'all_hit_rate': round(frames_all_occupied_hit /
                                              frames_with_visible_occupied, 4)
                        if frames_with_visible_occupied else None},
        'slots': per_slot,
        'e2e_sim_s': stats(tf_ages),
        'tf_latest_age_s': stats(latest_ages),
        'tf_vs_gt': tf_vs_gt,
        'notes': [
            'GT is the W2.50 scene ground truth (slot states OCCUPIED/EMPTY), not a '
            'human-reviewed perception label.',
            'UNKNOWN / not-assigned is never converted into EMPTY.',
            'Only unoccluded in-frame slots (5-sample ray test in b2f_pipeline) are scored.',
            f'Near-field pass/fail uses <= {RELIABLE_M} m; far visible slots are reported '
            'as FAR_FIELD_x_OF_y and are not counted as near-field failures.',
        ],
    }
    out_path = Path(args.out) if args.out else run / 'score.json'
    out_path.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding='utf-8')

    print(f"run {run.name}: frames {len(ok)}/{len(records)} tf-ok, "
          f"dets {det_assigned}/{det_total} assigned, unknown reasons {dict(unknown_reasons)}")
    print(f"{'slot':8s} {'GT':9s} {'vis':>4s} {'assign':>7s} {'rate':>6s} "
          f"{'marker':>7s} {'mrate':>6s}  verdict")
    for sid, st in per_slot.items():
        print(f"{sid:8s} {st['state_gt']:9s} {st['frames_visible']:4d} "
              f"{st['frames_assigned']:7d} "
              f"{('%.2f' % st['assignment_rate']) if st['assignment_rate'] is not None else '  - '}"
              f" {st['marker_frames']:7d} "
              f"{('%.2f' % st['marker_rate']) if st['marker_rate'] is not None else '  - '}"
              f"  {st['verdict']}")
    if tf_vs_gt:
        print(f"TF vs GT: pos {tf_vs_gt['position_m']}  yaw {tf_vs_gt['yaw_deg']}")
    print(f"score -> {out_path}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
