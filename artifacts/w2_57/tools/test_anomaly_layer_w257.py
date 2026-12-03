#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 static tests — anomaly layer against the reference plan (no ROS, no Gazebo).

Feeds synthetic OBSERVED slot states (what the vision/inventory chain would
report) into w257_inventory.anomaly_layer and checks the expected abnormal
records.  Ground truth here is the scenario design, not the perception path; the
real end-to-end check is compare_inventory_gt_w257.py on a run's files.
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
sys.path.insert(0, str(W257 / 'src'))

import w257_inventory as inv  # noqa: E402

OCC, EMP, UNK = 'OCCUPIED', 'EMPTY', 'UNKNOWN'


def slots_from(plan_slot_assignment, observed):
    """Build the inventory `slots` dict the anomaly layer consumes."""
    out = []
    for sid, a in plan_slot_assignment.items():
        state, oid = observed.get(sid, (a['state'], a.get('object_id')))
        out.append({'slot_id': sid, 'state': state, 'object_id': oid,
                    'unknown_reason': 'OCCLUDED' if state == UNK else None})
    return {s['slot_id']: s for s in out}


def main():
    plans = inv.load_yaml('plan_w257.yaml')
    scen = {s['scenario_id']: s for s in plans['scenarios']}
    ref = scen[plans['reference_plan']]
    assert plans['reference_plan'] == 'SCN-A'
    slots = list(ref['slot_assignment'])
    failures = []

    def check(name, ok, detail=''):
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
        if not ok:
            failures.append(name)

    # SCN-B: BIN-103 observed at A1-L1-C2, A1-L2-C2 empty
    b_obs = {'A1-L1-C2': (OCC, 'BIN-103'), 'A1-L2-C2': (EMP, None)}
    b = inv.anomaly_layer(slots_from(ref['slot_assignment'], b_obs), slots, ref)
    b_types = sorted({a['type'] for a in b})
    check('SCN-B anomaly types', b_types == ['OCCUPANCY_MISMATCH', 'WRONG_LOCATION'],
          b_types)
    wr = next((a for a in b if a['type'] == 'WRONG_LOCATION'), {})
    check('SCN-B WRONG_LOCATION detail',
          wr.get('object_id') == 'BIN-103' and wr.get('plan_slot') == 'A1-L2-C2'
          and wr.get('observed_slot') == 'A1-L1-C2', wr)
    check('SCN-B both mismatches',
          sorted(a['slot_id'] for a in b if a['type'] == 'OCCUPANCY_MISMATCH')
          == ['A1-L1-C2', 'A1-L2-C2'])

    # SCN-C: B2-L1-C1 observed empty, BIN-109 nowhere
    c_obs = {'B2-L1-C1': (EMP, None)}
    c = inv.anomaly_layer(slots_from(ref['slot_assignment'], c_obs), slots, ref)
    c_types = sorted({a['type'] for a in c})
    check('SCN-C anomaly types',
          c_types == ['MISSING_ITEM', 'OCCUPANCY_MISMATCH'], c_types)
    check('SCN-C MISSING_ITEM detail',
          any(a['type'] == 'MISSING_ITEM' and a['object_id'] == 'BIN-109'
              and a['plan_slot'] == 'B2-L1-C1' for a in c))
    check('SCN-C mismatch detail',
          any(a['type'] == 'OCCUPANCY_MISMATCH' and a['slot_id'] == 'B2-L1-C1'
              and a['plan_state'] == OCC and a['observed_state'] == EMP for a in c))

    # SCN-D: two occluded slots must be skipped, not turned into anomalies
    d_obs = {'A1-L1-C1': (UNK, None), 'A1-L2-C1': (UNK, None)}
    d = inv.anomaly_layer(slots_from(ref['slot_assignment'], d_obs), slots, ref)
    check('SCN-D no anomalies on abstention', d == [], d)

    # Unobserved slots stay UNKNOWN and are never EMPTY or anomalous
    u_obs = {sid: (UNK, None) for sid in slots}
    u = inv.anomaly_layer(slots_from(ref['slot_assignment'], u_obs), slots, ref)
    check('unobserved -> no anomalies', u == [], u)

    # Scenario assignments themselves differ from the reference as designed
    check('SCN-B moved BIN-103',
          scen['SCN-B']['slot_assignment']['A1-L1-C2']['object_id'] == 'BIN-103'
          and scen['SCN-B']['slot_assignment']['A1-L2-C2']['state'] == EMP)
    check('SCN-C removed BIN-109',
          scen['SCN-C']['slot_assignment']['B2-L1-C1']['state'] == EMP)
    check('SCN-D has one occluder',
          len(scen['SCN-D'].get('occluders') or []) == 1)

    print(f'-> {len(failures)} failure(s)')
    return 0 if not failures else 1


if __name__ == '__main__':
    raise SystemExit(main())
