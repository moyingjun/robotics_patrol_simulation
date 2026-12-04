#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — print one compact summary per run under modules/inventory_mapping/runs/.

Reads the run's own files only (inventory / evaluation / patrol summary /
amcl_eval / vision summary).  Used to write and re-check W2_57_REPORT.md.

Usage:
  python tools/summarize_runs_w257.py            # one line per run
  python tools/summarize_runs_w257.py --long     # one block per run
  python tools/summarize_runs_w257.py --json     # machine-readable
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

W257 = Path(__file__).resolve().parents[1]
RUNS = W257 / 'runs'


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding='utf-8'))
    except Exception:
        return None


def detection_stats(ev: dict) -> dict | None:
    """Marker detection rate over slots that were actually visible (decidable).

    Reported separately from state accuracy (CLAUDE.md rule): rate per slot =
    frames with the state marker seen / frames the slot was decidable."""
    rows = [r for r in ev.get('rows') or [] if (r.get('frames_decidable') or 0) > 0]
    if not rows:
        return None
    rates = [r['detection_rate'] for r in rows if r.get('detection_rate') is not None]
    if not rates:
        return None
    # SCN-D: the intentionally occluded slots have no frames — exclude them from
    # the detection-rate figure so it describes slots the camera could see.
    vis_rows = [r for r in rows if not r.get('expected_unknown_reason')
                and r.get('detection_rate') is not None]
    vis = [r['detection_rate'] for r in vis_rows]
    return {'slots_all': len(rates), 'rate_min_all': min(rates),
            'rate_mean_all': sum(rates) / len(rates),
            'slots_visible': len(vis),
            'rate_min_visible': min(vis) if vis else None,
            'rate_mean_visible': (sum(vis) / len(vis)) if vis else None}


def summarize(run: Path) -> dict:
    inv = load(run / 'inventory.json') or {}
    ev = load(run / 'evaluation.json') or {}
    pat = load(run / 'patrol/summary.json') or {}
    am = load(run / 'amcl_eval.json') or {}
    vis = load(run / 'vision/summary.json') or {}
    summ = ev.get('summary') or {}
    stations = []
    for s in pat.get('stations') or []:
        nav = s.get('nav') or {}
        stations.append({'name': s.get('station'), 'status': nav.get('status'),
                         'dur_sim_s': nav.get('dur_sim_s'),
                         'recoveries': nav.get('recoveries'),
                         'arrival_pose': s.get('arrival_pose'),
                         'window_frames': (s.get('window') or {}).get('frames')})
    home = pat.get('home_leg') or {}
    xy = (am.get('summary') or {}).get('xy_m') or {}
    yaw = (am.get('summary') or {}).get('yaw_deg') or {}
    return {
        'run_id': run.name,
        'scenario': (run / 'scenario.txt').read_text(encoding='utf-8').strip()
        if (run / 'scenario.txt').exists() else ev.get('scenario'),
        'counts': inv.get('counts'),
        'anomaly_count': len(inv.get('anomalies') or []),
        'anomalies': inv.get('anomalies') or [],
        'patrol_state': pat.get('state'),
        'duration_sim_s': pat.get('duration_sim_s') or pat.get('duration'),
        'stations': stations,
        'home_status': (home.get('nav') or {}).get('status'),
        'home_final_map': home.get('final_pose') or home.get('final_map_pose'),
        'detection': detection_stats(ev),
        'eval': summ,
        'vision': {k: v for k, v in vis.items() if not isinstance(v, (list, dict))},
        'amcl_xy_cm': xy,
        'amcl_yaw_deg': yaw,
    }


def main() -> int:
    rows = [summarize(p) for p in sorted(RUNS.iterdir()) if p.is_dir()]
    if '--json' in sys.argv:
        print(json.dumps(rows, ensure_ascii=False, indent=2))
        return 0
    for r in rows:
        e = r['eval'] or {}
        c = r['counts'] or {}
        xy = r['amcl_xy_cm'] or {}
        yaw = r['amcl_yaw_deg'] or {}
        print(f"{r['run_id']}  {r['scenario']}  {r['patrol_state']}  "
              f"{r['duration_sim_s']}s  "
              f"O/E/U={c.get('OCCUPIED')}/{c.get('EMPTY')}/{c.get('UNKNOWN')}  "
              f"states={e.get('states_correct_vs_gt')}/{e.get('expected_correct')} "
              f"core={e.get('states_correct_vs_gt_core')}/{e.get('core_rows')}  "
              f"id={e.get('identity_correct')}/{e.get('gt_occupied')}  "
              f"false_empty={e.get('false_empty_critical')}  "
              f"anom_ok={e.get('anomalies_as_expected')}  "
              f"amcl_mean={xy.get('mean')}  stations={[s['status'] for s in r['stations']]}  "
              f"home={r['home_status']}")
        if '--long' in sys.argv:
            print('  anomalies:', json.dumps(r['anomalies'], ensure_ascii=False))
            print('  vision:', json.dumps(r['vision'], ensure_ascii=False))
            print('  amcl xy:', json.dumps(xy, ensure_ascii=False))
            print('  amcl yaw:', json.dumps(yaw, ensure_ascii=False))
            print('  stations:', json.dumps(r['stations'], ensure_ascii=False))
            print('  detection:', json.dumps(r['detection'], ensure_ascii=False))
            print('  home final:', r['home_final_map'])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
