#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.60 offline scorer for one real run — manager behaviour only.

It reads what the run wrote and checks the mission-management contract.  It
does NOT re-score inventory or navigation accuracy (W2.57's tools do that on
the same run directory and remain unchanged).

  python tools/score_w260.py --run modules/mission_manager/runs/<id>
  python tools/score_w260.py --run-id <id> --json <output>/manager_evaluation.json

Checks (each must be positively evidenced; a missing file is a FAIL, never a
silent pass):
  S01 summary.json exists and parses
  S02 terminal state is one of the five documented states
  S03 COMPLETED only if every station is DONE and HOME succeeded
  S04 STOPPED is never reported as COMPLETED
  S05 no station appears twice in the completed list
  S06 every station's retry counts match its attempt log length
  S07 retries_total equals the sum of counted retries
  S08 a station with a failed nav attempt is not reported as DONE without
      a later successful attempt
  S09 circuit breaker, if tripped, is followed by a HOME leg
  S10 the checkpoint exists and agrees with the summary's completed list
  S11 the manager journal exists and has the mission boundaries
  S12 fault records carry station + reason (console requirement)
  S13 observations are never judged by inventory verdicts (no verdict fields)
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from history_paths import archive_run, score_output

TERMINAL = {'COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME', 'STOPPED', 'FAILED'}


def load(p):
    try:
        return json.loads(Path(p).read_text(encoding='utf-8'))
    except Exception:
        return None


def load_jsonl(p):
    out = []
    try:
        for line in Path(p).read_text(encoding='utf-8').splitlines():
            line = line.strip()
            if line:
                out.append(json.loads(line))
    except Exception:
        pass
    return out


def main():
    ap = argparse.ArgumentParser()
    inputs = ap.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--run')
    inputs.add_argument('--run-id')
    ap.add_argument('--json', default=None)
    a = ap.parse_args()
    run = archive_run(a.run_id) if a.run_id else Path(a.run)
    if run is None:
        ap.error("历史运行不存在")
    if a.json:
        try:
            a.json = score_output(run, a.json)
            if a.json.exists():
                raise ValueError("评分输出已存在，请使用新的文件名")
        except (OSError, ValueError) as error:
            ap.error(str(error))
    checks = []

    def ok(cid, label, cond, detail=''):
        checks.append({'id': cid, 'check': label, 'ok': bool(cond),
                       'detail': str(detail)[:500]})
        print('[%s] %s %s %s' % ('PASS' if cond else 'FAIL', cid, label,
                                 ('- ' + str(detail)) if detail and not cond else ''))

    summary = load(run / 'patrol' / 'summary.json')
    state = load(run / 'manager' / 'mission_state.json')
    journal = load_jsonl(run / 'manager' / 'manager_events.jsonl')

    ok('S01', 'patrol/summary.json exists and parses', bool(summary),
       run / 'patrol' / 'summary.json')
    if not summary:
        _emit(a, run, checks)
        return 1

    st = summary.get('state')
    mgr = summary.get('manager') or {}
    stations = summary.get('stations') or []
    completed = mgr.get('completed') or []
    home = summary.get('home_leg') or {}

    ok('S02', 'terminal state is documented', st in TERMINAL, st)

    all_done = all((s.get('manager') or {}).get('state') in ('DONE', 'SKIPPED_DONE')
                   for s in stations)
    ok('S03', 'COMPLETED implies all stations done and HOME ok',
       (st != 'COMPLETED') or (all_done and bool(home.get('ok'))),
       {'all_done': all_done, 'home_ok': home.get('ok'),
        'states': [(s.get('station'), (s.get('manager') or {}).get('state'))
                   for s in stations]})

    stop_events = [e for e in journal if e.get('event') in
                   ('STOP_WHILE_PAUSED', 'STOP_BEFORE_HOME_ATTEMPT')]
    ok('S04', 'operator stop is never COMPLETED',
       not (st == 'COMPLETED' and (mgr.get('reason') == 'operator_stop'
                                   or stop_events and home.get('nav', {}).get('stopped'))),
       {'state': st, 'reason': mgr.get('reason')})

    ok('S05', 'no station completed twice', len(completed) == len(set(completed)),
       completed)

    bad_attempts = []
    for s in stations:
        log = (s.get('nav') or {}).get('attempt_log') or []
        counted = [x for x in log if x.get('counted', True)]
        if int((s.get('nav') or {}).get('attempts') or 0) != len(counted):
            bad_attempts.append({'station': s.get('station'),
                                 'attempts': (s.get('nav') or {}).get('attempts'),
                                 'log': len(counted)})
    ok('S06', 'nav attempt counts match the attempt log', not bad_attempts,
       bad_attempts)

    sum_retries = 0
    for s in stations:
        log = [x for x in ((s.get('nav') or {}).get('attempt_log') or [])
               if x.get('counted', True)]
        sum_retries += max(0, len(log) - 1)
        olog = [x for x in ((s.get('manager') or {}).get('obs_attempt_log') or [])
                if x.get('counted', True)]
        sum_retries += max(0, len(olog) - 1)
    home_attempts = int(home.get('attempts') or 1)
    sum_retries += max(0, home_attempts - 1)
    sum_retries += int(mgr.get('vision_restart_requests') or 0)
    ok('S07', 'retries_total equals the sum of counted retries',
       int(mgr.get('retries_total') or 0) == sum_retries,
       {'reported': mgr.get('retries_total'), 'computed': sum_retries})

    lies = []
    for s in stations:
        ms = (s.get('manager') or {}).get('state')
        log = (s.get('nav') or {}).get('attempt_log') or []
        if ms in ('DONE', 'SKIPPED_DONE') and log:
            if not any(x.get('ok') for x in log) and ms == 'DONE':
                lies.append({'station': s.get('station'), 'log': log})
    ok('S08', 'DONE requires a successful navigation attempt', not lies, lies)

    breaker = [e for e in journal if e.get('event') == 'CIRCUIT_BREAKER']
    ok('S09', 'a tripped breaker is followed by a HOME leg',
       (not breaker) or bool(home.get('attempts')),
       {'breaker': bool(breaker), 'home': home})

    if state is not None:
        ck_completed = state.get('completed') or []
        ok('S10', 'checkpoint completed list agrees with summary',
           sorted(ck_completed) == sorted(completed),
           {'checkpoint': ck_completed, 'summary': completed})
        ok('S10b', 'checkpoint phase agrees with summary state',
           state.get('phase') == st, {'checkpoint': state.get('phase'),
                                      'summary': st})
    else:
        ok('S10', 'checkpoint exists', False, run / 'manager')

    names = {e.get('event') for e in journal}
    ok('S11', 'journal has mission boundaries',
       {'MISSION_START', 'MISSION_END'} <= names, sorted(names)[:20])

    faults = mgr.get('faults') or []
    bad_faults = [f for f in faults if not f.get('station') or not f.get('reason')]
    ok('S12', 'every fault has station + reason', not bad_faults, bad_faults)

    blob = json.dumps(summary, ensure_ascii=False)
    ok('S13', 'summary carries no inventory verdicts',
       '"EMPTY"' not in blob and '"OCCUPIED"' not in blob)

    _emit(a, run, checks)
    return 0 if all(c['ok'] for c in checks) else 1


def _emit(a, run, checks):
    passed = sum(1 for c in checks if c['ok'])
    total = len(checks)
    print('\n%d/%d checks passed' % (passed, total))
    out = {'schema': 'w260.manager.evaluation.v1', 'run': run.name,
           'checks': checks, 'summary': {'passed': passed, 'total': total,
                                         'ok': passed == total}}
    if a.json:
        with Path(a.json).open('x', encoding='utf-8') as stream:
            json.dump(out, stream, ensure_ascii=False, indent=2)
        print('json -> %s' % a.json)


if __name__ == '__main__':
    raise SystemExit(main())
