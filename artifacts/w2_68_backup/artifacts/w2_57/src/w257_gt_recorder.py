#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 Gazebo ground truth — parsed from Gazebo's own pose stream.

Source: `gz topic -e -t /world/default/dynamic_pose/info --json-output`, captured
by the launcher into gt_gz_raw.jsonl.  Nothing here involves ROS, TF, AMCL or
the perception chain.

Adapted from W2.55's recorder: the entity -> object_id table is no longer
hard-coded; it comes from config/scene_resolved.json (entity `bin_101` ->
BIN-101, ...).  The true slot of each bin is resolved from its measured world
position against the resolved slot volumes, never from the plan file.

Output: gt.jsonl + robot.jsonl + gt_summary.json.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
sys.path.insert(0, str(HERE))

import w257_scene as W          # noqa: E402  (geometry only; no perception)

ROBOT_ENTITY = 'turtlebot3_waffle'


def quat_yaw(q):
    x, y, z, w = q['x'], q['y'], q['z'], q['w']
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def parse_stamp(hdr):
    st = hdr.get('stamp') or {}
    try:
        return float(st.get('sec', 0)) + float(st.get('nsec', 0)) * 1e-9
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', required=True, help='gt_gz_raw.jsonl from gz topic -e')
    ap.add_argument('--out', required=True, help='run gt directory')
    ap.add_argument('--period', type=float, default=0.5)
    ap.add_argument('--robot-period', type=float, default=0.05)
    ap.add_argument('--origin', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    args = ap.parse_args()

    raw = Path(args.raw)
    if not raw.exists():
        print(json.dumps({'ok': False, 'error': f'missing {raw}'}))
        return 1

    scene = W.SceneW257()
    entity_to_object = {b['entity']: b['object_id'] for b in scene.rc['bins']}
    marker_by_obj = {b['object_id']: b['marker_id'] for b in scene.rc['bins']}
    sku_by_obj = {b['object_id']: b['sku_id'] for b in scene.rc['bins']}

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    def slot_for(x, y, z):
        """Slot whose volume currently contains this bin, from measured position."""
        best, best_d = None, 1e9
        for sid, s in scene.slots.items():
            lo, hi = s['volume_min_world_m'], s['volume_max_world_m']
            tol = 0.05
            if (lo[0] - tol <= x <= hi[0] + tol and lo[1] - tol <= y <= hi[1] + tol
                    and lo[2] - tol <= z <= hi[2] + tol):
                cx = 0.5 * (lo[0] + hi[0])
                cy = 0.5 * (lo[1] + hi[1])
                d = math.hypot(x - cx, y - cy)
                if d < best_d:
                    best, best_d = sid, d
        return best

    n_samples = n_lines = skipped_no_stamp = n_robot = 0
    last_t = last_robot_t = -1e9
    robot_first = robot_last = None
    per_bin_last = {}
    per_bin_slots = {}
    t_first = t_last = None
    fh = open(out / 'gt.jsonl', 'w', encoding='utf-8')
    fr = open(out / 'robot.jsonl', 'w', encoding='utf-8')

    with open(raw, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            n_lines += 1
            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                continue
            t = parse_stamp(d.get('header') or {})
            if t is None:
                skipped_no_stamp += 1
                continue
            poses = d.get('pose') or []
            if t - last_robot_t >= args.robot_period:
                for p in poses:
                    if p.get('name') != ROBOT_ENTITY:
                        continue
                    pos = p.get('position') or {}
                    row = {'schema': 'w257.gt.robot.v1', 't_sim': round(t, 4),
                           'x': round(float(pos.get('x', 0.0)), 4),
                           'y': round(float(pos.get('y', 0.0)), 4),
                           'z': round(float(pos.get('z', 0.0)), 4),
                           'yaw': round(quat_yaw(p.get('orientation') or
                                                 {'x': 0, 'y': 0, 'z': 0, 'w': 1}), 5)}
                    fr.write(json.dumps(row, ensure_ascii=False) + '\n')
                    n_robot += 1
                    robot_first = robot_first or row
                    robot_last = row
                    last_robot_t = t
                    break
            if t - last_t < args.period:
                continue
            bins = []
            for p in poses:
                obj = entity_to_object.get(p.get('name'))
                if not obj:
                    continue
                pos = p.get('position') or {}
                x = float(pos.get('x', 0.0))
                y = float(pos.get('y', 0.0))
                z = float(pos.get('z', 0.0))
                bins.append({
                    'entity': p['name'], 'object_id': obj,
                    'marker_id': marker_by_obj.get(obj),
                    'sku_id': sku_by_obj.get(obj),
                    'world': {'x': round(x, 4), 'y': round(y, 4), 'z': round(z, 4),
                              'yaw': round(quat_yaw(p.get('orientation') or
                                                    {'x': 0, 'y': 0, 'z': 0, 'w': 1}), 4)},
                    'true_slot': slot_for(x, y, z),
                })
            if not bins:
                continue
            n_samples += 1
            last_t = t
            if t_first is None:
                t_first = t
            t_last = t
            fh.write(json.dumps({'schema': 'w257.gt.sample.v1', 'seq': n_samples,
                                 't_sim': round(t, 4), 'bins': bins},
                                ensure_ascii=False) + '\n')
            for b in bins:
                per_bin_last[b['object_id']] = b
                per_bin_slots.setdefault(b['object_id'], set())
                if b['true_slot']:
                    per_bin_slots[b['object_id']].add(b['true_slot'])
    fh.close()
    fr.close()

    drift = {}
    with open(out / 'gt.jsonl', 'r', encoding='utf-8') as f:
        first = {}
        for line in f:
            s = json.loads(line)
            for b in s['bins']:
                oid = b['object_id']
                p = (b['world']['x'], b['world']['y'], b['world']['z'])
                if oid not in first:
                    first[oid] = p
                else:
                    drift[oid] = max(drift.get(oid, 0.0), math.dist(first[oid], p))

    summary = {
        'schema': 'w257.gt.summary.v1',
        'source': str(raw),
        'source_topic': '/world/default/dynamic_pose/info',
        'note': 'parsed from the Gazebo transport dump; no ROS, TF or AMCL involved',
        'parsed_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'raw_lines': n_lines, 'samples': n_samples,
        'skipped_no_stamp': skipped_no_stamp,
        't_first_sim': round(t_first, 3) if t_first is not None else None,
        't_last_sim': round(t_last, 3) if t_last is not None else None,
        'robot_entity': ROBOT_ENTITY, 'robot_samples': n_robot,
        'robot_first': robot_first, 'robot_last': robot_last,
        'bins': {
            oid: {
                'entity': per_bin_last[oid]['entity'],
                'marker_id': per_bin_last[oid]['marker_id'],
                'sku_id': per_bin_last[oid]['sku_id'],
                'last_world': per_bin_last[oid]['world'],
                'true_slot': per_bin_last[oid]['true_slot'],
                'slots_seen': sorted(per_bin_slots.get(oid, [])),
                'max_drift_m': round(drift.get(oid, 0.0), 5),
            } for oid in sorted(per_bin_last)
        },
    }
    (out / 'gt_summary.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({'ok': True, 'samples': n_samples,
                      'bins': len(per_bin_last), 'robot_samples': n_robot,
                      't': [summary['t_first_sim'], summary['t_last_sim']]},
                     ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
