#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — score inventory.json against Gazebo ground truth AND the plan.

Two independent references, reported separately:
  * gt_* — from gt/gt_summary.json (Gazebo dynamic_pose, parsed offline; nothing
    on the perception path reads it).
  * expected_* — design/plan_w257.yaml expected_observation for the scenario being run.

Also checks the anomaly layer against the plan's deviations, and reports the
marker detection rate per slot separately from state accuracy (UNKNOWN is an
abstention, never a success).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
DESIGN = W257 / 'design'
RESOLVED = W257 / 'config' / 'scene_resolved.json'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--inventory', required=True)
    ap.add_argument('--gt', required=True, help='gt/gt_summary.json')
    ap.add_argument('--out', required=True)
    ap.add_argument('--scenario', default='SCN-A')
    args = ap.parse_args()

    inv = json.loads(Path(args.inventory).read_text(encoding='utf-8'))
    gt = json.loads(Path(args.gt).read_text(encoding='utf-8'))
    rc = json.loads(RESOLVED.read_text(encoding='utf-8'))
    plans = yaml.safe_load((DESIGN / 'plan_w257.yaml').read_text(encoding='utf-8'))
    scen = next(s for s in plans['scenarios'] if s['scenario_id'] == args.scenario)
    expected = scen['expected_observation']
    placard_of = {s['slot_id']: int(s['placard_marker_id']) for s in rc['slots']}

    gt_by_slot = {}
    for oid, b in gt['bins'].items():
        sid = b.get('true_slot')
        if sid:
            gt_by_slot[sid] = {'object_id': oid, 'marker_id': b.get('marker_id'),
                               'sku_id': b.get('sku_id')}

    rows = []
    n_state_ok = n_id_ok = n_decided = n_expected_ok = 0
    n_core = n_core_ok = 0          # rows where the scenario does not EXPECT abstention
    false_empty = false_occupied = abstain = abstain_expected = 0
    for s in inv['slots']:
        sid = s['slot_id']
        g = gt_by_slot.get(sid)
        gt_state = 'OCCUPIED' if g else 'EMPTY'
        pred = s['state']
        state_ok = pred == gt_state
        id_ok = (None if gt_state == 'EMPTY'
                 else pred == 'OCCUPIED' and s.get('object_id') == g['object_id']
                 and s.get('marker_id') == g.get('marker_id'))
        exp = expected.get(sid) or {}
        exp_state, exp_obj = exp.get('state'), exp.get('object_id')
        exp_reason = exp.get('unknown_reason')
        exp_ok = (pred == exp_state
                  and (exp_state != 'OCCUPIED' or s.get('object_id') == exp_obj)
                  and (exp_state != 'UNKNOWN' or not exp_reason
                       or s.get('unknown_reason') == exp_reason))
        ev = s['evidence']
        dec = ev['frames_decidable']
        if gt_state == 'OCCUPIED':
            support = (ev['bins'].get(g['object_id']) or {}).get('frames', 0)
            seen = (ev['bins'].get(g['object_id']) or {}).get('seen', 0)
            marker = g.get('marker_id')
        else:
            marker = placard_of[sid]
            entry = ev['placards'].get(str(marker)) or {}
            support = entry.get('frames', 0)
            seen = entry.get('seen', 0)
        rate = (support / dec) if dec else 0.0
        n_decided += pred != 'UNKNOWN'
        n_state_ok += state_ok
        n_expected_ok += exp_ok
        if exp_state != 'UNKNOWN':
            n_core += 1
            n_core_ok += state_ok
        if pred == 'UNKNOWN':
            abstain += 1
            abstain_expected += exp_state == 'UNKNOWN'
        elif gt_state == 'OCCUPIED' and pred == 'EMPTY':
            false_empty += 1
        elif gt_state == 'EMPTY' and pred == 'OCCUPIED':
            false_occupied += 1
        if id_ok:
            n_id_ok += 1
        rows.append({
            'slot_id': sid,
            'gt_state': gt_state, 'gt_object_id': g['object_id'] if g else None,
            'gt_marker_id': g.get('marker_id') if g else None,
            'expected_state': exp_state, 'expected_object_id': exp_obj,
            'expected_unknown_reason': exp_reason,
            'expected_match': exp_ok,
            'pred_state': pred, 'pred_object_id': s.get('object_id'),
            'pred_marker_id': s.get('marker_id'),
            'state_match_gt': state_ok,
            'identity_match': id_ok,
            'unknown_reason': s.get('unknown_reason'),
            'visible_fraction': ev.get('roi_visible_fraction'),
            'state_marker': marker,
            'detection_support_frames': support,
            'detection_seen_frames': seen,
            'frames_decidable': dec,
            'detection_rate': round(rate, 4),
        })

    anoms = inv.get('anomalies') or []
    got_types = sorted({a['type'] for a in anoms})
    want_types = sorted(set(scen.get('expected_anomalies') or []))
    deviations = []
    for d in scen.get('deviations_from_plan') or []:
        if d['type'] == 'WRONG_LOCATION':
            hit = any(a['type'] == 'WRONG_LOCATION'
                      and a.get('object_id') == d['object_id']
                      and a.get('plan_slot') == d['plan_slot']
                      and a.get('observed_slot') == d['actual_slot'] for a in anoms)
        elif d['type'] == 'OCCUPANCY_MISMATCH':
            hit = any(a['type'] == 'OCCUPANCY_MISMATCH'
                      and a.get('slot_id') == d['slot_id']
                      and a.get('plan_state') == d['plan_state']
                      and a.get('observed_state') == d['actual_state'] for a in anoms)
        elif d['type'] == 'MISSING_ITEM':
            hit = any(a['type'] == 'MISSING_ITEM'
                      and a.get('object_id') == d['object_id']
                      and a.get('plan_slot') == d['plan_slot'] for a in anoms)
        else:
            hit = None
        deviations.append({**d, 'detected': hit})
    anomalies_ok = (got_types == want_types
                    and all(x['detected'] is not False for x in deviations))

    gt_occ = sum(1 for r in rows if r['gt_state'] == 'OCCUPIED')
    out = {
        'schema': 'w257.evaluation.v1',
        'inventory': str(args.inventory), 'gt': str(args.gt),
        'scenario': args.scenario,
        'gt_source': gt.get('source_topic'), 'gt_samples': gt.get('samples'),
        'robot_gt_samples': gt.get('robot_samples'),
        'slots': len(rows),
        'summary': {
            'decided': n_decided, 'abstain': abstain,
            'abstain_as_expected': abstain_expected,
            'states_correct_vs_gt': n_state_ok,
            'state_accuracy_vs_gt': round(n_state_ok / len(rows), 4),
            # GT still sees the physical bin behind an occluder; for the slots a
            # scenario EXPECTS to abstain on, the honest number is over the rest.
            'states_correct_vs_gt_core': n_core_ok,
            'state_accuracy_vs_gt_core': round(n_core_ok / max(1, n_core), 4),
            'core_rows': n_core,
            'expected_abstentions': sum(1 for r in rows
                                        if r['expected_state'] == 'UNKNOWN'),
            'identity_correct': n_id_ok,
            'identity_accuracy': round(n_id_ok / max(1, gt_occ), 4),
            'expected_correct': n_expected_ok,
            'expected_accuracy': round(n_expected_ok / len(rows), 4),
            'false_empty_critical': false_empty,
            'false_occupied': false_occupied,
            'gt_occupied': gt_occ, 'gt_empty': len(rows) - gt_occ,
            'all_slots_decided': n_decided == len(rows),
            'anomaly_types_expected': want_types,
            'anomaly_types_observed': got_types,
            'anomalies_as_expected': anomalies_ok,
        },
        'deviations': deviations, 'anomalies': anoms, 'rows': rows,
    }
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=2),
                              encoding='utf-8')

    print(f"{'slot':9s} {'GT':9s} {'expected':9s} {'pred':9s} {'gt':4s} {'exp':4s} "
          f"{'marker':>6s} {'sup':>4s} {'dec':>4s} {'rate':>5s} {'vis':>5s}")
    for r in rows:
        print(f"{r['slot_id']:9s} {r['gt_state']:9s} {str(r['expected_state']):9s} "
              f"{r['pred_state']:9s} "
              f"{'OK' if r['state_match_gt'] else 'X':4s} "
              f"{'OK' if r['expected_match'] else 'X':4s} "
              f"{str(r['state_marker']):>6s} {r['detection_support_frames']:4d} "
              f"{r['frames_decidable']:4d} {r['detection_rate']:5.2f} "
              f"{(r['visible_fraction'] if r['visible_fraction'] is not None else -1):5.2f}")
    s = out['summary']
    print(json.dumps(s, ensure_ascii=False))
    ok = (s['expected_correct'] == len(rows) and s['false_empty_critical'] == 0
          and s['anomalies_as_expected'])
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
