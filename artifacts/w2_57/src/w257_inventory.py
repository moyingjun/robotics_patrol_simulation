#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 inventory builder — the W2.55 three-state algorithm, 16 slots.

Input : vision/records.jsonl (one JSON per processed frame)
Output: inventory.json, one entry per slot (16 in W2.57).

The algorithm is W2.55's, unchanged:
  0. decidable at this pose (ROI fully in frame, <= 4.6 m) else UNKNOWN;
  1. evidence attributed by the slot the marker is OBSERVED in (observed_slot);
     the identity table only supplies what the marker is;
  2. OCCUPIED = exactly one bin identity, stable >= 5 support frames / >= 0.8 s;
  3. EMPTY = the slot's OWN placard decoded with the same stability, opening
     visible >= 90 %, and no bin evidence at all;
  4. anything else -> UNKNOWN with a reason.
EMPTY never comes from the absence of a bin marker alone.

Only the design paths and the file schemas changed; thresholds are still read
from design/inventory_rules.yaml, geometry from config/scene_resolved.json.
"""
from __future__ import annotations

import json
import sys
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
DESIGN = W257 / 'design'
RESOLVED = W257 / 'config' / 'scene_resolved.json'

OCCUPIED, EMPTY, UNKNOWN = 'OCCUPIED', 'EMPTY', 'UNKNOWN'


def load_yaml(name):
    with open(DESIGN / name, 'r', encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def load_resolved():
    return json.loads(RESOLVED.read_text(encoding='utf-8'))


def build(records_path, out_path, scenario, rules=None, rc=None, plan=None):
    rc = rc or load_resolved()
    rules = rules or load_yaml('inventory_rules.yaml')
    th = rules['thresholds']
    min_side = float(th['min_marker_side_px'])
    min_frames = int(th['stable_min_frames'])
    min_span = float(th['stable_min_span_s'])
    min_vis = float(th['min_visible_fraction'])
    max_range = float(th['max_association_range_m'])

    slots_rows = rc['slots']
    slot_ids = [s['slot_id'] for s in slots_rows]
    placard_of = {s['slot_id']: int(s['placard_marker_id']) for s in slots_rows}
    bin_marker = {int(b['marker_id']): b['object_id'] for b in rc['bins']}
    obj_sku = {b['object_id']: b['sku_id'] for b in rc['bins']}
    sku_row = {s['sku_id']: s for s in load_yaml('sku_catalog.yaml')['skus']}
    placard_slot = {v: k for k, v in placard_of.items()}

    recs = []
    with open(records_path, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except Exception:
                continue
            if r.get('tf', {}).get('ok') and r.get('decidable_slots'):
                recs.append(r)
    if not recs:
        raise SystemExit(f'no usable frames in {records_path}')

    ev = {sid: {'frames_total': 0, 'frames_decidable': 0, 'frames_roi_visible': 0,
                'bins': defaultdict(lambda: {'frames': 0, 'stamps': [],
                                             'seen': 0, 'weak': 0,
                                             'min_side': 1e9, 'max_side': 0.0}),
                'placards': defaultdict(lambda: {'frames': 0, 'stamps': [],
                                                 'seen': 0, 'weak': 0,
                                                 'min_side': 1e9}),
                'assign_hits': 0, 'assign_stamps': [], 'unresolved': 0,
                'attributed_observed': 0, 'attributed_table': 0,
                'foreign': defaultdict(int),
                'vis': [], 'occluded_frames': 0,
                'last_seen': None, 'last_decidable': None}
          for sid in slot_ids}

    for r in recs:
        dec = r.get('decidable_slots', {})
        t = float(r.get('sim_stamp', 0.0))
        for m in r.get('markers', []):
            mid = int(m['marker_id'])
            if 'observed_slot' in m:
                sid, by_obs = m['observed_slot'], True
            else:
                sid, by_obs = m.get('slot_id'), False
            if sid is None:
                for s2 in ev.values():
                    s2['unresolved'] += 1
                continue
            if not dec.get(sid) or sid not in ev:
                continue
            e = ev[sid]
            e['attributed_observed' if by_obs else 'attributed_table'] += 1
            if e['last_seen'] is None or t > e['last_seen']:
                e['last_seen'] = t
            table_sid = m.get('slot_id')
            if by_obs and table_sid and table_sid != sid:
                e['foreign'][mid] += 1
            side = float(m['side_px'])
            if mid in bin_marker:
                b = e['bins'][bin_marker[mid]]
                b['seen'] += 1
                b['min_side'] = min(b['min_side'], side)
                b['max_side'] = max(b['max_side'], side)
                if side >= min_side:
                    b['frames'] += 1
                    b['stamps'].append(t)
                else:
                    b['weak'] += 1
            elif mid in placard_slot:
                p = e['placards'][mid]
                p['seen'] += 1
                p['min_side'] = min(p['min_side'], side)
                if side >= min_side:
                    p['frames'] += 1
                    p['stamps'].append(t)
                else:
                    p['weak'] += 1

        for d in r.get('detections', []):
            sid = d.get('slot_id')
            if sid in ev:
                ev[sid]['assign_hits'] += 1
                ev[sid]['assign_stamps'].append(t)

        for sid in slot_ids:
            if dec.get(sid):
                ev[sid]['frames_decidable'] += 1
                if ev[sid]['last_decidable'] is None or t > ev[sid]['last_decidable']:
                    ev[sid]['last_decidable'] = t
                roi = r.get('slot_rois', {}).get(sid)
                if roi and (roi.get('bbox_px') or [1, 1, 0, 0])[0] >= 0:
                    ev[sid]['frames_roi_visible'] += 1
                vis = (r.get('slot_visibility') or {}).get(sid)
                if vis is not None:
                    ev[sid]['vis'].append(float(vis))
                    if float(vis) < min_vis:
                        ev[sid]['occluded_frames'] += 1

    slots = {}
    for sid in slot_ids:
        e = ev[sid]
        n_dec = e['frames_decidable']
        n_frames = len(recs)
        vis_sorted = sorted(e['vis'])
        vis_med = vis_sorted[len(vis_sorted) // 2] if vis_sorted else None
        rois_vis = (vis_med if vis_med is not None
                    else (e['frames_roi_visible'] / n_dec if n_dec else 0.0))
        result = {
            'slot_id': sid, 'state': UNKNOWN, 'object_id': None, 'sku_id': None,
            'marker_id': None, 'unknown_reason': None,
            'last_seen_sim': (round(e['last_seen'], 3)
                              if e['last_seen'] is not None else None),
            'last_decidable_sim': (round(e['last_decidable'], 3)
                                   if e['last_decidable'] is not None else None),
            'evidence': {
                'frames_total': n_frames, 'frames_decidable': n_dec,
                'roi_visible_fraction': round(rois_vis, 3),
                'visible_fraction_source': ('geometric' if vis_med is not None
                                            else 'bbox_proxy'),
                'occluded_frames': e['occluded_frames'],
                'assignment_hits': e['assign_hits'],
                'attribution': {'observed': e['attributed_observed'],
                                'table': e['attributed_table']},
                'unattributed_markers': e['unresolved'],
                'foreign_markers': {str(marker_id): count for marker_id, count in e['foreign'].items()},
                'bins': {k: {'frames': v['frames'], 'span_s': _span(v['stamps']),
                             'seen': v['seen'], 'weak_frames': v['weak'],
                             'min_side_px': None if v['min_side'] > 900 else round(v['min_side'], 2),
                             'max_side_px': round(v['max_side'], 2) if v['max_side'] else None}
                         for k, v in e['bins'].items()},
                'placards': {str(k): {'frames': v['frames'], 'span_s': _span(v['stamps']),
                                      'seen': v['seen'], 'weak_frames': v['weak'],
                                      'min_side_px': None if v['min_side'] > 900 else round(v['min_side'], 2)}
                             for k, v in e['placards'].items()},
            },
        }
        if n_dec == 0:
            result['unknown_reason'] = 'NOT_OBSERVED'
            slots[sid] = result
            continue
        if rois_vis < min_vis:
            result['unknown_reason'] = 'OCCLUDED'
            slots[sid] = result
            continue

        stable_bins = {o: v for o, v in e['bins'].items()
                       if v['frames'] >= min_frames and _span(v['stamps']) >= min_span}
        stable_placards = {m: v for m, v in e['placards'].items()
                           if v['frames'] >= min_frames and _span(v['stamps']) >= min_span}
        # W2.57 fix (run w257_20261121_170719_26794): a NEIGHBOUR slot's placard
        # can pass the stability bar inside this slot's ROI while the robot turns
        # (observed_slot attribution is geometric).  Only this slot's own placard
        # may veto a bin identity; a foreign stable placard still yields
        # WRONG_SLOT_PLACARD when no bin evidence exists, but never CONTRADICTORY.
        own_pid = placard_of[sid]
        own_stable = {m: v for m, v in stable_placards.items() if m == own_pid}
        foreign_stable = {m: v for m, v in stable_placards.items() if m != own_pid}

        if stable_bins and own_stable:
            result['state'] = UNKNOWN
            result['unknown_reason'] = 'CONTRADICTORY_MARKERS'
        elif len(stable_bins) >= 2:
            result['state'] = UNKNOWN
            result['unknown_reason'] = 'MULTIPLE_OBJECTS'
        elif len(stable_bins) == 1:
            obj = next(iter(stable_bins))
            result['state'] = OCCUPIED
            result['object_id'] = obj
            result['sku_id'] = obj_sku.get(obj)
            result['marker_id'] = next((int(b['marker_id']) for b in rc['bins']
                                        if b['object_id'] == obj), None)
            if result['sku_id'] not in sku_row:
                result['unknown_reason'] = 'UNKNOWN_OBJECT'
        elif len(own_stable) == 1:
            if e['bins'] or foreign_stable:
                result['state'] = UNKNOWN
                result['unknown_reason'] = 'LOW_QUALITY'
            else:
                result['state'] = EMPTY
        elif len(foreign_stable) == 1 and not e['bins']:
            result['state'] = UNKNOWN
            result['unknown_reason'] = 'WRONG_SLOT_PLACARD'
        else:
            seen = bool(e['bins']) or e['assign_hits'] > 0
            result['state'] = UNKNOWN
            result['unknown_reason'] = 'LOW_QUALITY' if seen else 'NO_MARKER'
        slots[sid] = result

    counts = Counter(s['state'] for s in slots.values())
    anomalies = anomaly_layer(slots, slot_ids, plan) if plan else []
    inv = {
        'schema': 'w257.inventory.v1',
        'generated_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'scenario': scenario,
        'frames_used': len(recs),
        'first_sim_stamp': recs[0].get('sim_stamp'),
        'last_sim_stamp': recs[-1].get('sim_stamp'),
        'thresholds': {'min_marker_side_px': min_side, 'stable_min_frames': min_frames,
                       'stable_min_span_s': min_span, 'min_visible_fraction': min_vis,
                       'max_association_range_m': max_range},
        'counts': {OCCUPIED: counts.get(OCCUPIED, 0), EMPTY: counts.get(EMPTY, 0),
                   UNKNOWN: counts.get(UNKNOWN, 0)},
        'plan_scenario': (plan or {}).get('_scenario_id'),
        'anomalies': anomalies,
        'anomaly_counts': dict(Counter(a['type'] for a in anomalies)),
        'slots': [slots[s] for s in slot_ids],
    }
    Path(out_path).write_text(json.dumps(inv, ensure_ascii=False, indent=2), encoding='utf-8')
    return inv


def _span(stamps):
    return round(max(stamps) - min(stamps), 3) if stamps else 0.0


def load_plan(plans=None, rule=None):
    plans = plans or load_yaml('plan_w257.yaml')
    rid = rule or plans.get('reference_plan') or plans['default_scene']
    row = dict(next(s for s in plans['scenarios'] if s['scenario_id'] == rid))
    row['_scenario_id'] = rid
    return row


def anomaly_layer(slots, slot_ids, plan):
    """Observed inventory vs the reference plan (W2.55 rules, UNKNOWN skipped)."""
    assign = plan.get('slot_assignment') or {}
    plan_slot_of = {v['object_id']: sid for sid, v in assign.items() if v.get('object_id')}
    out = []
    observed = {r.get('object_id') for r in slots.values() if r['state'] == OCCUPIED}
    for sid in slot_ids:
        r = slots[sid]
        if r['state'] != OCCUPIED or not r.get('object_id'):
            continue
        want = plan_slot_of.get(r['object_id'])
        if want is None:
            out.append({'type': 'UNEXPECTED_ITEM', 'slot_id': sid,
                        'object_id': r['object_id']})
        elif want != sid:
            out.append({'type': 'WRONG_LOCATION', 'object_id': r['object_id'],
                        'plan_slot': want, 'observed_slot': sid})
    for sid in slot_ids:
        r = slots[sid]
        p = (assign.get(sid) or {}).get('state')
        if r['state'] == UNKNOWN or p is None:
            continue
        if (r['state'] == OCCUPIED) != (p == OCCUPIED):
            out.append({'type': 'OCCUPANCY_MISMATCH', 'slot_id': sid,
                        'plan_state': p, 'observed_state': r['state'],
                        'observed_object_id': r.get('object_id')})
    for oid, sid in plan_slot_of.items():
        if oid in observed:
            continue
        if slots.get(sid, {}).get('state') == UNKNOWN:
            continue
        out.append({'type': 'MISSING_ITEM', 'object_id': oid, 'plan_slot': sid})
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--records', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--scenario', default='SCN-A')
    ap.add_argument('--plan', default=None)
    args = ap.parse_args()
    inv = build(args.records, args.out, args.scenario, plan=load_plan(rule=args.plan))
    print(json.dumps({'counts': inv['counts'], 'frames': inv['frames_used'],
                      'anomalies': inv['anomaly_counts']}, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
