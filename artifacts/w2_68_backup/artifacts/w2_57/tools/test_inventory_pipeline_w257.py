#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 static pipeline test — synthetic vision records -> inventory.json.

Feeds the REAL w257_inventory.build() with synthetic per-frame records that
mimic what the vision node writes (marker id, side_px, observed_slot, the
reference table slot, decidable flags, geometric visibility).  This checks the
state rules and the anomaly layer without ROS/Gazebo; the real end-to-end proof
is the three Gazebo runs and their evaluation.json.

Cases:
  SCN-B  BIN-103 observed in A1-L1-C2 (table says A1-L2-C2), A1-L2-C2 placard 3
  SCN-C  B2-L1-C1 placard 12, BIN-109 marker absent from every frame
  SCN-D  SCN-A markers, but A1-L1-C1 / A1-L2-C1 visibility 0.0 -> OCCLUDED
"""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
sys.path.insert(0, str(W257 / 'src'))

import w257_inventory as inv  # noqa: E402

PLAN = inv.load_yaml('plan_w257.yaml')
SCEN = {s['scenario_id']: s for s in PLAN['scenarios']}
REF = SCEN[PLAN['reference_plan']]
RC = inv.load_resolved()
BIN_MARKER = {b['object_id']: int(b['marker_id']) for b in RC['bins']}
PLACARD = {s['slot_id']: int(s['placard_marker_id']) for s in RC['slots']}
PLACARD_SLOT = {v: k for k, v in PLACARD.items()}
REF_OBJ_SLOT = {a['object_id']: sid for sid, a in REF['slot_assignment'].items()
                if a.get('object_id')}
FRAMES = 10


def reference_table_slot(marker_id):
    """What the reference identity table says this marker is / where it belongs.

    Every placard 0-15 belongs to its own slot even when the reference scene
    does not mount it (SCN-B mounts 3, SCN-C mounts 12); the table supplies
    identity only, never the observed slot.
    """
    for oid, mid in BIN_MARKER.items():
        if mid == marker_id:
            return REF_OBJ_SLOT[oid]
    return PLACARD_SLOT[marker_id]


def records_for(scen, visibility_override=None, omit_marker=None):
    out = []
    for i in range(FRAMES):
        t = round(i * 0.1, 3)
        markers = []
        for sid, a in scen['slot_assignment'].items():
            if a['state'] == 'OCCUPIED':
                mid = BIN_MARKER[a['object_id']]
                obs = sid
            else:
                mid = int(a['placard_marker_id'])
                obs = sid
            if mid == omit_marker:
                continue
            markers.append({'marker_id': mid, 'side_px': 78.0,
                            'observed_slot': obs,
                            'slot_id': reference_table_slot(mid)})
        vis = {s['slot_id']: 1.0 for s in RC['slots']}
        for sid, v in (visibility_override or {}).items():
            vis[sid] = v
        out.append({'schema': 'w257.live.frame.v1', 'seq': i + 1, 'sim_stamp': t,
                    'tf': {'ok': True}, 'markers': markers, 'detections': [],
                    'slot_rois': {sid: {'bbox_px': [10, 10, 100, 100]}
                                  for sid in vis},
                    'decidable_slots': {sid: True for sid in vis},
                    'slot_visibility': vis})
    return out


def run_case(name, scen, **kw):
    recs = records_for(scen, **kw)
    with tempfile.TemporaryDirectory() as td:
        rec_path = Path(td) / 'records.jsonl'
        out_path = Path(td) / 'inventory.json'
        rec_path.write_text('\n'.join(json.dumps(r) for r in recs) + '\n',
                            encoding='utf-8')
        inv_doc = inv.build(str(rec_path), str(out_path), name, plan=REF)
    return inv_doc


def main():
    failures = []

    def check(name, ok, detail=''):
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
        if not ok:
            failures.append(name)

    by_slot = lambda d: {s['slot_id']: s for s in d['slots']}

    # ---- SCN-B -------------------------------------------------------------
    b = run_case('SCN-B', SCEN['SCN-B'])
    bs = by_slot(b)
    check('SCN-B counts 10/6/0', b['counts'] == {'OCCUPIED': 10, 'EMPTY': 6,
                                                'UNKNOWN': 0}, b['counts'])
    check('SCN-B BIN-103 observed at A1-L1-C2',
          bs['A1-L1-C2']['state'] == 'OCCUPIED'
          and bs['A1-L1-C2']['object_id'] == 'BIN-103', bs['A1-L1-C2'])
    check('SCN-B origin A1-L2-C2 EMPTY',
          bs['A1-L2-C2']['state'] == 'EMPTY', bs['A1-L2-C2']['state'])
    b_types = sorted({a['type'] for a in b['anomalies']})
    check('SCN-B anomalies as expected',
          b_types == ['OCCUPANCY_MISMATCH', 'WRONG_LOCATION'], b_types)
    wr = next((a for a in b['anomalies'] if a['type'] == 'WRONG_LOCATION'), {})
    check('SCN-B WRONG_LOCATION detail',
          wr.get('object_id') == 'BIN-103' and wr.get('plan_slot') == 'A1-L2-C2'
          and wr.get('observed_slot') == 'A1-L1-C2', wr)

    # ---- SCN-C -------------------------------------------------------------
    c = run_case('SCN-C', SCEN['SCN-C'], omit_marker=28)
    cs = by_slot(c)
    check('SCN-C counts 9/7/0', c['counts'] == {'OCCUPIED': 9, 'EMPTY': 7,
                                               'UNKNOWN': 0}, c['counts'])
    check('SCN-C B2-L1-C1 EMPTY via its own placard 12',
          cs['B2-L1-C1']['state'] == 'EMPTY'
          and cs['B2-L1-C1']['evidence']['placards'].get('12', {}).get('frames', 0) >= 5,
          cs['B2-L1-C1'])
    c_types = sorted({a['type'] for a in c['anomalies']})
    check('SCN-C anomalies as expected',
          c_types == ['MISSING_ITEM', 'OCCUPANCY_MISMATCH'], c_types)
    check('SCN-C MISSING_ITEM BIN-109',
          any(a['type'] == 'MISSING_ITEM' and a['object_id'] == 'BIN-109'
              for a in c['anomalies']))

    # ---- SCN-D -------------------------------------------------------------
    d = run_case('SCN-D', SCEN['SCN-D'],
                 visibility_override={'A1-L1-C1': 0.0, 'A1-L2-C1': 0.0})
    ds = by_slot(d)
    check('SCN-D A1-L1-C1 UNKNOWN(OCCLUDED) even with a decoded bin marker',
          ds['A1-L1-C1']['state'] == 'UNKNOWN'
          and ds['A1-L1-C1']['unknown_reason'] == 'OCCLUDED', ds['A1-L1-C1'])
    check('SCN-D A1-L2-C1 UNKNOWN(OCCLUDED)',
          ds['A1-L2-C1']['state'] == 'UNKNOWN'
          and ds['A1-L2-C1']['unknown_reason'] == 'OCCLUDED', ds['A1-L2-C1'])
    check('SCN-D other 14 slots decided, none false-empty',
          d['counts'] == {'OCCUPIED': 8, 'EMPTY': 6, 'UNKNOWN': 2}
          and all(s['state'] != 'UNKNOWN' for s in d['slots']
                  if s['slot_id'] not in ('A1-L1-C1', 'A1-L2-C1')), d['counts'])
    check('SCN-D anomalies skipped for abstention', d['anomalies'] == [],
          d['anomalies'])

    # ---- EMPTY is never inferred from a missing bin marker -----------------
    e = run_case('SCN-A', SCEN['SCN-A'], omit_marker=20)
    es = by_slot(e)
    check('missing bin marker -> NOT EMPTY',
          es['A1-L1-C1']['state'] == 'UNKNOWN', es['A1-L1-C1'])

    print(f'-> {len(failures)} failure(s)')
    return 0 if not failures else 1


if __name__ == '__main__':
    raise SystemExit(main())
