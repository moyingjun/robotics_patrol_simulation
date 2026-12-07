#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.60 offline tests + fault injection.  No ROS, no Gazebo, no WSL needed.

Every test drives the REAL engine (src/w260_manager.py) through a simulated
driver (tools/sim_driver.py) with a virtual clock.  The same engine code is
what w260_patrol_node.py runs against Nav2 / the camera.

  python tools/test_w260_offline.py            # all tests
  python tools/test_w260_offline.py -k resume  # subset by name substring
  python tools/test_w260_offline.py --json out.json

Exit 0 = every test passed.  The JSON report is what the W2.60 report quotes.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
import tempfile
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
W260 = HERE.parent
sys.path.insert(0, str(W260 / 'src'))
sys.path.insert(0, str(HERE))

import w260_manager as M  # noqa: E402
from sim_driver import SimControl, SimCrash, SimDriver, fast_policy, small_route  # noqa: E402

CASES = []


def case(fn):
    CASES.append(fn)
    return fn


class Ctx:
    """One isolated run directory + control + driver + engine."""

    def __init__(self, name, script=None, policy=None, resume=False,
                 pre_state=None, pre_write=None):
        self.root = Path(tempfile.mkdtemp(prefix='w260_' + name + '_'))
        self.run_dir = self.root / name
        self.run_dir.mkdir(parents=True)
        self.control = SimControl()
        if pre_state is not None:
            (self.run_dir / M.MANAGER_DIRNAME).mkdir(exist_ok=True)
            (self.run_dir / M.MANAGER_DIRNAME / 'mission_state.json').write_text(
                json.dumps(pre_state, ensure_ascii=False), encoding='utf-8')
        if pre_write is not None:
            (self.run_dir / M.MANAGER_DIRNAME).mkdir(exist_ok=True)
            pre_write(self.run_dir / M.MANAGER_DIRNAME)
        self.driver = SimDriver(script or {}, control=self.control)
        self.route = small_route()
        self.engine = M.MissionEngine(
            self.route, self.run_dir, policy=policy or fast_policy(),
            driver=self.driver, resume=resume)
        self.engine.watch = self.control.watch()

    def run(self):
        return self.engine.run()

    def summary(self):
        return json.loads((self.run_dir / 'patrol' / 'summary.json').read_text(encoding='utf-8'))

    def state(self):
        return json.loads((self.run_dir / M.MANAGER_DIRNAME / 'mission_state.json')
                          .read_text(encoding='utf-8'))

    def events(self):
        out = []
        for line in (self.run_dir / M.MANAGER_DIRNAME / 'manager_events.jsonl') \
                .read_text(encoding='utf-8').splitlines():
            line = line.strip()
            if line:
                out.append(json.loads(line))
        return out

    def event_names(self):
        return [e['event'] for e in self.events()]

    def cleanup(self):
        shutil.rmtree(self.root, ignore_errors=True)


class Check:
    def __init__(self, name):
        self.name = name
        self.items = []

    def ok(self, label, cond, detail=''):
        self.items.append({'check': label, 'ok': bool(cond), 'detail': str(detail)})
        return bool(cond)

    @property
    def passed(self):
        return all(i['ok'] for i in self.items)

    def failures(self):
        return [i for i in self.items if not i['ok']]


# ------------------------------------------------------------------ tests ---
@case
def test_happy_path_completed(c):
    ctx = Ctx('happy')
    s = ctx.run()
    ctx.engine.close()
    c.ok('terminal state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('4 stations completed', len(s['manager']['completed']) == 4,
         s['manager']['completed'])
    c.ok('0 retries', s['manager']['retries_total'] == 0, s['manager']['retries_total'])
    c.ok('HOME leg ok', bool((s.get('home_leg') or {}).get('ok')),
         s.get('home_leg'))
    c.ok('summary keeps console schema w257.run.summary.v1',
         s['schema'] == 'w257.run.summary.v1', s['schema'])
    c.ok('station summary carries nav status 4',
         all((st['nav'] or {}).get('status') == 4 for st in s['stations']))
    ctx.cleanup()


@case
def test_nav_retry_then_success(c):
    """Req 1: a nav failure is retried, and the retry really re-plans."""
    ctx = Ctx('nav_retry', script={'nav': {'obs_A2': ['FAIL', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    calls = [x for x in ctx.driver.nav_calls if x['name'] == 'obs_A2']
    c.ok('obs_A2 navigated twice', len(calls) == 2, len(calls))
    a2 = s['manager']['completed']
    c.ok('obs_A2 eventually completed', 'obs_A2' in a2, a2)
    ev = ctx.events()
    c.ok('FAULT NAV recorded once',
         sum(1 for e in ev if e['event'] == 'FAULT' and e['station'] == 'obs_A2') == 1)
    c.ok('attempt 2 logged as a re-plan',
         any(e['event'] == 'NAV_ATTEMPT' and e.get('station') == 'obs_A2'
             and e.get('attempt') == 2 and e.get('strategy') == 'REPLAN' for e in ev),
         [e for e in ev if e['event'] == 'NAV_ATTEMPT'])
    c.ok('retry counter = 1', s['manager']['retries_total'] == 1,
         s['manager']['retries_total'])
    ctx.cleanup()


@case
def test_nav_third_attempt_uses_via_home(c):
    """Req 1: the last attempt is a genuinely different route (via HOME)."""
    ctx = Ctx('nav_via_home', script={'nav': {'obs_B1': ['FAIL', 'FAIL', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    calls = [x for x in ctx.driver.nav_calls if x['name'] == 'obs_B1']
    c.ok('3 attempts', len(calls) == 3, len(calls))
    transit = [x for x in ctx.driver.nav_calls
               if x['name'] == 'HOME' and x.get('via_home')]
    c.ok('a HOME transit happened before the last attempt', len(transit) >= 1,
         ctx.driver.nav_calls)
    idx_home = ctx.driver.nav_calls.index(transit[0]) if transit else -1
    idx_last = ctx.driver.nav_calls.index(calls[-1]) if calls else -1
    c.ok('transit precedes the final obs_B1 attempt', 0 <= idx_home < idx_last,
         (idx_home, idx_last))
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    ctx.cleanup()


@case
def test_nav_exhausted_station_failed_but_patrol_continues(c):
    """Req 1/5: one station may fail without killing the patrol (below breaker)."""
    ctx = Ctx('nav_exhaust', script={'nav': {'obs_A2': ['FAIL', 'FAIL', 'FAIL']}})
    s = ctx.run()
    ctx.engine.close()
    st = next(x for x in s['stations'] if x['station'] == 'obs_A2')
    c.ok('obs_A2 marked FAILED_NAV', st['manager']['state'] == 'FAILED_NAV',
         st['manager']['state'])
    c.ok('obs_A2 not completed', 'obs_A2' not in s['manager']['completed'])
    c.ok('other stations completed',
         set(s['manager']['completed']) == {'obs_A1', 'obs_B1', 'obs_B2'},
         s['manager']['completed'])
    c.ok('terminal INCOMPLETE (not COMPLETED)', s['state'] == 'INCOMPLETE', s['state'])
    c.ok('safe HOME reached', bool((s.get('home_leg') or {}).get('ok')))
    ctx.cleanup()


@case
def test_observation_retry(c):
    """Req 2: a camera/vision data gap is retried (bounded)."""
    ctx = Ctx('obs_retry', script={'obs': {'obs_B1': ['NO_FRAMES', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('obs_B1 observed twice',
         len([x for x in ctx.driver.obs_calls if x['name'] == 'obs_B1']) == 2)
    c.ok('OBS fault recorded',
         any(e['event'] == 'FAULT' and e.get('kind') == 'OBSERVATION'
             and e.get('station') == 'obs_B1' for e in ctx.events()))
    ctx.cleanup()


@case
def test_obs_raw_missing_is_a_fault(c):
    """Req 2: saved camera frames are part of the observation contract."""
    ctx = Ctx('obs_raw', script={'obs': {'obs_A1': ['NO_RAW', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('obs_A1 observed twice',
         len([x for x in ctx.driver.obs_calls if x['name'] == 'obs_A1']) == 2)
    ctx.cleanup()


@case
def test_vision_stale_recovery_via_restart(c):
    """Req 2: stale vision -> bounded launcher restart request -> observe."""
    ctx = Ctx('vision_stale',
              script={'vision_down': [(0.0, 20.0)], 'vision_restart_heals': True})
    s = ctx.run()
    ctx.engine.close()
    c.ok('restart requested at least once', len(ctx.driver.restart_requests) >= 1,
         ctx.driver.restart_requests)
    c.ok('VISION_RESTART_REQUEST journaled',
         'VISION_RESTART_REQUEST' in ctx.event_names())
    c.ok('state COMPLETED after recovery', s['state'] == 'COMPLETED', s['state'])
    c.ok('restart requests are bounded (<= 8)',
         len(ctx.driver.restart_requests) <= 8, len(ctx.driver.restart_requests))
    ctx.cleanup()


@case
def test_vision_never_recovers_is_bounded(c):
    """Req 2/5: a vision node that never returns must not loop forever."""
    ctx = Ctx('vision_dead',
              script={'vision_down': [(0.0, 1e9)], 'vision_restart_heals': False})
    s = ctx.run()
    ctx.engine.close()
    c.ok('terminal state', s['state'] in (M.INCOMPLETE, M.ABORTED_SAFE_HOME, M.FAILED),
         s['state'])
    c.ok('not COMPLETED', s['state'] != 'COMPLETED', s['state'])
    c.ok('restart requests bounded (<= 6 total)',
         len(ctx.driver.restart_requests) <= 6, len(ctx.driver.restart_requests))
    c.ok('no station ever marked DONE',
         not s['manager']['completed'], s['manager']['completed'])
    ctx.cleanup()


@case
def test_pause_resume_no_fault_no_repeat(c):
    """Req 3: pause cancels the goal, is not a fault, and the station re-runs once."""
    ctx = Ctx('pause')
    seen = {'paused': False}

    def hook(ev):
        # The operator pauses just as obs_B1's goal is issued; the goal comes
        # back canceled and the engine blocks in its pause loop.  Two ticks
        # later the operator resumes.
        if ev['kind'] == 'NAV' and ev['name'] == 'obs_B1' and ev['attempt'] == 1:
            ctx.control.pause = True
            seen['paused'] = True
            seen['ticks'] = 0
        elif ev['kind'] == 'SLEEP' and seen.get('paused'):
            seen['ticks'] = seen.get('ticks', 0) + 1
            if seen['ticks'] >= 2:
                ctx.control.pause = False
                seen['paused'] = False

    ctx.control.hooks.append(hook)
    s = ctx.run()
    ctx.engine.close()
    names = ctx.event_names()
    c.ok('PAUSE_ACK journaled', 'PAUSE_ACK' in names)
    c.ok('RESUME_ACK journaled', 'RESUME_ACK' in names)
    c.ok('no NAV fault for the paused attempt',
         not any(e['event'] == 'FAULT' and e.get('station') == 'obs_B1'
                 for e in ctx.events()))
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('obs_B1 observed exactly once',
         len([x for x in ctx.driver.obs_calls if x['name'] == 'obs_B1']) == 1,
         ctx.driver.obs_calls)
    c.ok('zero retries', s['manager']['retries_total'] == 0,
         s['manager']['retries_total'])
    ctx.cleanup()


@case
def test_manual_stop_is_stopped_never_completed(c):
    """Constraint: operator stop must never be recorded as COMPLETED."""
    ctx = Ctx('stop')
    seen = {'hit': False}

    def hook(ev):
        if ev['kind'] == 'NAV' and ev['name'] == 'obs_B1' and not seen['hit']:
            seen['hit'] = True
            ctx.control.stop = True

    ctx.control.hooks.append(hook)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state STOPPED', s['state'] == 'STOPPED', s['state'])
    c.ok('not COMPLETED', s['state'] != 'COMPLETED')
    c.ok('no HOME leg claimed', not (s.get('home_leg') or {}).get('ok'),
         s.get('home_leg'))
    c.ok('completed list has only stations finished before the stop',
         set(s['manager']['completed']) <= {'obs_A1', 'obs_A2'},
         s['manager']['completed'])
    ctx.cleanup()


@case
def test_stop_during_home_is_stopped(c):
    """Constraint: a stop during the HOME leg is STOPPED, not COMPLETED."""
    ctx = Ctx('stop_home')
    seen = {'hit': False}

    def hook(ev):
        if ev['kind'] == 'NAV' and ev['name'] == 'HOME' and not seen['hit']:
            seen['hit'] = True
            ctx.control.stop = True

    ctx.control.hooks.append(hook)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state STOPPED', s['state'] == 'STOPPED', s['state'])
    ctx.cleanup()


@case
def test_circuit_breaker_aborts_and_returns_home(c):
    """Req 5: 3 consecutive failures -> abort the patrol, go HOME safely."""
    # Three stations in a row exhaust their navigation budget -> 3 consecutive
    # station failures -> circuit breaker.  A 4th station that would still be
    # reachable must never be attempted.
    route = small_route()
    route['stations'].append({'name': 'obs_C1', 'map': [3.0, 2.0], 'yaw': 0.0,
                              'observe_s': 2.0, 'slots': ['C1-L1-C1']})
    script = {'nav': {'obs_A2': ['FAIL', 'FAIL', 'FAIL'],
                      'obs_B1': ['FAIL', 'FAIL', 'FAIL'],
                      'obs_B2': ['FAIL', 'FAIL', 'FAIL']}}
    ctx = Ctx('breaker', script=script)
    ctx.route = route
    ctx.engine = M.MissionEngine(route, ctx.run_dir, policy=fast_policy(),
                                 driver=ctx.driver)
    ctx.engine.watch = ctx.control.watch()
    s = ctx.run()
    ctx.engine.close()
    c.ok('state ABORTED_SAFE_HOME', s['state'] == M.ABORTED_SAFE_HOME, s['state'])
    c.ok('CIRCUIT_BREAKER journaled', 'CIRCUIT_BREAKER' in ctx.event_names())
    navd = [x['name'] for x in ctx.driver.nav_calls]
    c.ok('4th station obs_C1 never attempted (patrol aborted)',
         'obs_C1' not in navd, navd)
    c.ok('obs_C1 left PENDING in the checkpoint',
         s['stations'][4]['manager']['state'] == M.ST_PENDING,
         s['stations'][4]['manager']['state'])
    c.ok('HOME leg succeeded', bool((s.get('home_leg') or {}).get('ok')),
         s.get('home_leg'))
    c.ok('three stations exhausted their 3 navigation attempts',
         navd.count('obs_A2') == 3 and navd.count('obs_B1') == 3
         and navd.count('obs_B2') == 3, navd)
    c.ok('breaker tripped flag set', bool(s['manager'].get('breaker_tripped')),
         s['manager'].get('breaker_tripped'))
    c.ok('breaker fired on the 3rd consecutive station failure',
         s['manager']['consecutive_failures'] == 3,
         s['manager']['consecutive_failures'])
    c.ok('terminal reason names the breaker',
         'circuit_breaker' in str(s['manager'].get('reason')),
         s['manager'].get('reason'))
    ctx.cleanup()


@case
def test_home_failure_is_failed(c):
    """Req 5: if safe HOME itself fails, the terminal state says so."""
    # The breaker aborts, then every HOME attempt fails too.  The two HOME
    # transits of the via-HOME re-plan strategy are NOT the safe-HOME leg, so
    # only the real HOME leg counts toward the home retry budget.
    script = {'nav': {'obs_A1': ['FAIL', 'FAIL', 'FAIL'],
                      'obs_A2': ['FAIL', 'FAIL', 'FAIL'],
                      'obs_B1': ['FAIL', 'FAIL', 'FAIL'],
                      'HOME': ['FAIL']}}
    ctx = Ctx('home_fail', script=script)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state FAILED', s['state'] == M.FAILED, s['state'])
    c.ok('home attempts bounded (3)', (s['home_leg'] or {}).get('attempts') == 3,
         (s.get('home_leg') or {}).get('attempts'))
    real_home = [x for x in ctx.driver.nav_calls
                 if x['name'] == 'HOME' and not x.get('via_home')]
    c.ok('safe HOME attempted 3 times', len(real_home) == 3, real_home)
    c.ok('no station completed', not s['manager']['completed'],
         s['manager']['completed'])
    ctx.cleanup()


@case
def test_resume_skips_completed_stations(c):
    """Req 4: a resume never re-executes a station that already completed."""
    first = Ctx('resume_a')
    seen = {'hit': False}

    def hook(ev):
        if ev['kind'] == 'OBS' and ev['name'] == 'obs_A2' and not seen['hit']:
            seen['hit'] = True
            raise SimCrash('simulated kill after obs_A2 observation')

    first.control.hooks.append(hook)
    try:
        first.run()
    except SimCrash:
        pass
    first.engine.close()
    st = first.state()
    c.ok('first attempt died mid-run (not terminal)',
         st['phase'] not in M.TERMINAL, st['phase'])
    c.ok('obs_A1 checkpointed complete', 'obs_A1' in st['completed'], st['completed'])

    # resume in the SAME run dir
    ctx = Ctx.__new__(Ctx)
    ctx.root = first.root
    ctx.run_dir = first.run_dir
    ctx.control = SimControl()
    ctx.route = small_route()
    ctx.driver = SimDriver({}, control=ctx.control)
    ctx.engine = M.MissionEngine(ctx.route, ctx.run_dir,
                                 policy=fast_policy(), driver=ctx.driver, resume=True)
    ctx.engine.watch = ctx.control.watch()
    s = ctx.run()
    ctx.engine.close()
    c.ok('resume state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    navd = [x['name'] for x in ctx.driver.nav_calls]
    c.ok('obs_A1 not navigated again on resume', 'obs_A1' not in navd, navd)
    c.ok('resume ran obs_A2..B2', set(navd) == {'obs_A2', 'obs_B1', 'obs_B2', 'HOME'},
         navd)
    c.ok('CHECKPOINT_LOADED journaled', 'CHECKPOINT_LOADED' in ctx.event_names())
    c.ok('SKIPPED_DONE state recorded for obs_A1',
         s['stations'][0]['manager']['state'] == M.ST_SKIPPED_DONE,
         s['stations'][0]['manager']['state'])
    c.ok('completed list has all four stations',
         len(s['manager']['completed']) == 4, s['manager']['completed'])
    first.cleanup()


@case
def test_resume_from_corrupt_checkpoint_falls_back(c):
    """Req 4 robustness: a corrupt state file must not brick the patrol.

    The .bak copy written on the last good persist is preferred, so the
    checkpoint's completed station is honoured rather than silently lost.
    """
    pre = {'schema': M.STATE_SCHEMA, 'phase': 'RUNNING', 'completed': ['obs_A1'],
           'stations': {}, 'retries_total': 0, 'started_sim': 1.0}

    def write(md):
        # mission_state.json got truncated; .bak is the last good copy
        (md / 'mission_state.json.bak').write_text(
            json.dumps(pre, ensure_ascii=False), encoding='utf-8')
        (md / 'mission_state.json').write_text('{ this is not json', encoding='utf-8')

    ctx = Ctx('corrupt', resume=True, pre_write=write)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('CHECKPOINT_UNREADABLE journaled',
         'CHECKPOINT_UNREADABLE' in ctx.event_names(), ctx.event_names()[:6])
    c.ok('fell back to the .bak checkpoint (obs_A1 not repeated)',
         not any(x['name'] == 'obs_A1' for x in ctx.driver.nav_calls),
         ctx.driver.nav_calls)
    ctx.cleanup()


@case
def test_resume_with_both_checkpoints_corrupt_starts_fresh(c):
    """Req 4 robustness: when no checkpoint is readable, patrol from scratch."""
    def write(md):
        for name in ('mission_state.json', 'mission_state.json.bak'):
            (md / name).write_text('garbage', encoding='utf-8')

    ctx = Ctx('corrupt_both', resume=True, pre_write=write)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    c.ok('two CHECKPOINT_UNREADABLE journal entries',
         ctx.event_names().count('CHECKPOINT_UNREADABLE') == 2, ctx.event_names()[:8])
    c.ok('CHECKPOINT_NONE_FRESH_START journaled',
         'CHECKPOINT_NONE_FRESH_START' in ctx.event_names())
    c.ok('all four stations executed',
         len([x for x in ctx.driver.nav_calls if x['name'].startswith('obs_')]) == 4,
         ctx.driver.nav_calls)
    ctx.cleanup()


@case
def test_resume_on_terminal_state_does_not_rewrite_history(c):
    """Constraint: a STOPPED checkpoint stays STOPPED on a later resume."""
    pre = {'schema': M.STATE_SCHEMA, 'phase': M.STOPPED, 'completed': ['obs_A1'],
           'stations': {}}
    ctx = Ctx('terminal_resume', pre_state=pre, resume=True)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state stays STOPPED', s['state'] == M.STOPPED, s['state'])
    c.ok('no navigation happened', not ctx.driver.nav_calls, ctx.driver.nav_calls)
    ctx.cleanup()


@case
def test_unknown_never_becomes_empty(c):
    """Constraint: the manager has no inventory vocabulary at all."""
    src = (W260 / 'src' / 'w260_manager.py').read_text(encoding='utf-8')
    node = (W260 / 'src' / 'w260_patrol_node.py').read_text(encoding='utf-8')
    for word in ('EMPTY', 'OCCUPIED', 'UNKNOWN_OBJECT', 'unknown_reason'):
        c.ok('engine source has no %r inventory concept' % word, word not in src, word)
        c.ok('node source has no %r inventory concept' % word, word not in node, word)
    ctx = Ctx('verdicts', script={'obs': {'obs_A1': ['OK']}})
    s = ctx.run()
    ctx.engine.close()
    blob = json.dumps(s, ensure_ascii=False)
    c.ok('summary contains no inventory state field',
         '"EMPTY"' not in blob and '"OCCUPIED"' not in blob)
    ctx.cleanup()


@case
def test_checkpoint_atomic_and_journaled(c):
    """Req 4: state is written atomically and the journal is append-only."""
    ctx = Ctx('journal')
    ctx.run()
    ctx.engine.close()
    md = ctx.run_dir / M.MANAGER_DIRNAME
    c.ok('mission_state.json exists', (md / 'mission_state.json').exists())
    c.ok('journal exists', (md / 'manager_events.jsonl').exists())
    names = ctx.event_names()
    for need in ('MISSION_START', 'STATION_BEGIN', 'NAV_ATTEMPT', 'OBS_ATTEMPT',
                 'STATION_DONE', 'MISSION_END', 'PHASE'):
        c.ok('journal contains %s' % need, need in names)
    st = ctx.state()
    c.ok('state schema', st['schema'] == M.STATE_SCHEMA)
    c.ok('state has retries_total', 'retries_total' in st)
    c.ok('no leftover .tmp', not list(md.glob('*.tmp')))
    c.ok('backup file kept', (md / 'mission_state.json.bak').exists())
    ctx.cleanup()


@case
def test_station_progress_is_persisted_mid_run(c):
    """Req 4: a kill mid-station leaves that station PENDING, not DONE."""
    script = {'crash_at': ('obs', 'obs_B1', 1)}
    ctx = Ctx('midkill', script=script)
    try:
        ctx.run()
    except SimCrash:
        pass
    ctx.engine.close()
    st = ctx.state()
    c.ok('run not terminal', st['phase'] not in M.TERMINAL, st['phase'])
    c.ok('obs_A1 + obs_A2 completed',
         set(st['completed']) == {'obs_A1', 'obs_A2'}, st['completed'])
    b1 = st['stations']['obs_B1']
    c.ok('obs_B1 not completed', b1['state'] not in (M.ST_DONE, M.ST_SKIPPED_DONE),
         b1['state'])
    c.ok('obs_B2 untouched', st['stations']['obs_B2']['state'] == M.ST_PENDING,
         st['stations']['obs_B2']['state'])
    ctx.cleanup()


@case
def test_retry_budget_is_finite_and_reported(c):
    """Req 6: retry counts and fault reasons are visible to the console."""
    ctx = Ctx('report', script={'nav': {'obs_A2': ['FAIL', 'OK'],
                                        'obs_B1': ['OK']},
                                'obs': {'obs_B2': ['NO_FRAMES', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    mgr = s['manager']
    c.ok('retries_total = 2', mgr['retries_total'] == 2, mgr['retries_total'])
    c.ok('faults list is non-empty', len(mgr['faults']) == 2, mgr['faults'])
    reasons = {(f['kind'], f['station'], f['reason']) for f in mgr['faults']}
    c.ok('nav fault reason recorded',
         ('NAV', 'obs_A2', 'NAV_STATUS_6') in reasons, reasons)
    c.ok('obs fault reason recorded',
         any(k == 'OBSERVATION' and st == 'obs_B2' for k, st, _ in reasons), reasons)
    a2 = next(x for x in s['stations'] if x['station'] == 'obs_A2')
    c.ok('per-station nav attempt log present',
         [a['attempt'] for a in a2['nav']['attempt_log']] == [1, 2],
         a2['nav']['attempt_log'])
    c.ok('per-station obs attempt log present',
         len(next(x for x in s['stations'] if x['station'] == 'obs_B2')
             ['manager']['obs_attempt_log']) == 2)
    ctx.cleanup()


@case
def test_policy_limits_are_enforced(c):
    """Policy file values actually gate the engine."""
    pol = M.load_policy(W260 / 'config' / 'w260_manager.yaml')
    c.ok('policy loads from YAML', pol.nav.max_attempts == 3, pol.nav.max_attempts)
    c.ok('observation attempts = 2', pol.observation.max_attempts == 2)
    c.ok('breaker = 3', pol.faults.max_consecutive == 3)
    pol2 = fast_policy(nav__max_attempts=1)
    ctx = Ctx('policy1', script={'nav': {'obs_A1': ['FAIL', 'OK']}}, policy=pol2)
    s = ctx.run()
    ctx.engine.close()
    c.ok('one-attempt policy fails the station immediately',
         next(x for x in s['stations'] if x['station'] == 'obs_A1')
         ['manager']['state'] == M.ST_FAILED_NAV)
    ctx.cleanup()


@case
def test_stop_flag_precedence_over_retry(c):
    """Constraint: a stop arriving during backoff never yields COMPLETED."""
    ctx = Ctx('stop_backoff', script={'nav': {'obs_A2': ['FAIL', 'FAIL', 'FAIL']}})
    seen = {'n': 0}

    def hook(ev):
        if ev['kind'] == 'NAV' and ev['name'] == 'obs_A2':
            seen['n'] += 1
            if seen['n'] == 1:
                ctx.control.stop = True

    ctx.control.hooks.append(hook)
    s = ctx.run()
    ctx.engine.close()
    c.ok('state STOPPED', s['state'] == M.STOPPED, s['state'])
    c.ok('obs_A2 nav attempts == 1', len([x for x in ctx.driver.nav_calls
                                          if x['name'] == 'obs_A2']) == 1,
         ctx.driver.nav_calls)
    ctx.cleanup()


@case
def test_console_reader_compatibility(c):
    """The W2.57 console's nav_mission() reader still finds its events."""
    ctx = Ctx('console_compat')
    ctx.run()
    ctx.engine.close()
    events = []
    for line in (ctx.run_dir / 'patrol' / 'events.jsonl').read_text(encoding='utf-8') \
            .splitlines():
        if line.strip():
            events.append(json.loads(line))
    names = [e.get('event') for e in events]
    c.ok('events.jsonl exists with depart/nav result',
         'depart' in names and 'nav result' in names, names)
    c.ok('every station has a nav result 4',
         sum(1 for e in events if e.get('event') == 'nav result'
             and e.get('status') == 4) == 4,
         [e for e in events if e.get('event') == 'nav result'])
    c.ok('mission complete written for a COMPLETED run', 'mission complete' in names,
         names)
    s = json.loads((ctx.run_dir / 'patrol' / 'summary.json').read_text(encoding='utf-8'))
    c.ok('summary station list keeps nav.status',
         all('status' in (x.get('nav') or {}) for x in s['stations']))
    c.ok('manager block present next to legacy fields',
         'manager' in s and s['manager']['schema'] == M.SUMMARY_SCHEMA)
    ctx.cleanup()


@case
def test_station_ordering_and_no_repeats_in_summary(c):
    """Req 4/6: the summary lists stations once, in route order."""
    ctx = Ctx('order')
    s = ctx.run()
    ctx.engine.close()
    names = [x['station'] for x in s['stations']]
    c.ok('route order preserved', names == ['obs_A1', 'obs_A2', 'obs_B1', 'obs_B2'],
         names)
    c.ok('no duplicate station entries', len(names) == len(set(names)))
    c.ok('completed list in route order',
         s['manager']['completed'] == ['obs_A1', 'obs_A2', 'obs_B1', 'obs_B2'],
         s['manager']['completed'])
    ctx.cleanup()


@case
def test_no_ros_imports_in_engine(c):
    """The engine must stay importable without ROS (offline testability)."""
    src = (W260 / 'src' / 'w260_manager.py').read_text(encoding='utf-8')
    for bad in ('import rclpy', 'import tf2_ros', 'from rclpy', 'import cv2'):
        c.ok('engine has no %r' % bad, bad not in src)
    c.ok('engine exposes MissionEngine', hasattr(M, 'MissionEngine'))
    c.ok('terminal state set is explicit',
         M.TERMINAL == {'COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME',
                        'STOPPED', 'FAILED'}, M.TERMINAL)


@case
def test_terminal_state_clears_recovery(c):
    """A finished run must not still advertise an in-progress recovery."""
    ctx = Ctx('recovery_clear', script={'nav': {'obs_A2': ['FAIL', 'OK']}})
    s = ctx.run()
    ctx.engine.close()
    st = ctx.state()
    c.ok('final recovery state is NONE', st['recovery']['state'] == 'NONE',
         st['recovery'])
    c.ok('state COMPLETED', s['state'] == 'COMPLETED', s['state'])
    ctx.cleanup()


@case
def test_resumable_flag_for_interrupted_run(c):
    """Req 4: an interrupted run is offered for resume; a finished one is not."""
    sys.path.insert(0, str(W260 / 'web'))
    import importlib
    from unittest.mock import patch
    srv = importlib.import_module('server_w260')
    import history_paths
    # interrupted
    ctx = Ctx('w260_resumable', script={'crash_at': ('obs', 'obs_B1', 1)})
    try:
        ctx.run()
    except SimCrash:
        pass
    ctx.engine.close()
    srv.RUNS = ctx.root
    with patch.object(history_paths, 'WORKING', ctx.root.resolve()):
        mgr = srv.load_manager(ctx.run_dir.name)
    c.ok('interrupted run loads manager snapshot', bool(mgr), mgr)
    c.ok('interrupted run is resumable', bool(mgr and mgr['resumable']),
         mgr and mgr['resumable'])
    c.ok('resumable report names the missing stations',
         mgr and set(x for x in [(s or {}).get('station') for s in mgr['stations']]
                     if x) >= {'obs_B1', 'obs_B2'})
    # finished
    ctx2 = Ctx('w260_finished')
    ctx2.run()
    ctx2.engine.close()
    srv.RUNS = ctx2.root
    with patch.object(history_paths, 'WORKING', ctx2.root.resolve()):
        mgr2 = srv.load_manager(ctx2.run_dir.name)
    c.ok('COMPLETED run is not resumable', mgr2 and not mgr2['resumable'],
         mgr2 and mgr2['resumable'])
    ctx.cleanup()
    ctx2.cleanup()


@case
def test_scorer_rejects_a_lying_summary(c):
    """The offline scorer must FAIL a summary that claims COMPLETED falsely."""
    import subprocess
    # a real run, then tamper: claim COMPLETED while a station failed
    ctx = Ctx('scorer_bad', script={'nav': {'obs_A2': ['FAIL', 'FAIL', 'FAIL']}})
    s = ctx.run()
    ctx.engine.close()
    good = subprocess.run(
        [sys.executable, str(HERE / 'score_w260.py'), '--run', str(ctx.run_dir)],
        capture_output=True, text=True)
    c.ok('honest run scores 14/14 and exits 0', good.returncode == 0,
         good.stdout[-400:])
    p = ctx.run_dir / 'patrol' / 'summary.json'
    tampered = json.loads(p.read_text(encoding='utf-8'))
    tampered['state'] = 'COMPLETED'          # the lie
    p.write_text(json.dumps(tampered, ensure_ascii=False), encoding='utf-8')
    bad = subprocess.run(
        [sys.executable, str(HERE / 'score_w260.py'), '--run', str(ctx.run_dir)],
        capture_output=True, text=True)
    c.ok('tampered COMPLETED is rejected (exit != 0)', bad.returncode != 0,
         bad.returncode)
    c.ok('scorer names the S03 failure', 'FAIL] S03' in bad.stdout, bad.stdout[-600:])
    ctx.cleanup()


@case
def test_scorer_rejects_stop_recorded_as_completed(c):
    """A stop whose summary says COMPLETED must fail S04."""
    import subprocess
    ctx = Ctx('scorer_stop')
    seen = {'hit': False}

    def hook(ev):
        if ev['kind'] == 'NAV' and ev['name'] == 'obs_B1' and not seen['hit']:
            seen['hit'] = True
            ctx.control.stop = True

    ctx.control.hooks.append(hook)
    ctx.run()
    ctx.engine.close()
    p = ctx.run_dir / 'patrol' / 'summary.json'
    tampered = json.loads(p.read_text(encoding='utf-8'))
    tampered['state'] = 'COMPLETED'
    p.write_text(json.dumps(tampered, ensure_ascii=False), encoding='utf-8')
    bad = subprocess.run(
        [sys.executable, str(HERE / 'score_w260.py'), '--run', str(ctx.run_dir)],
        capture_output=True, text=True)
    c.ok('stop-as-COMPLETED is rejected', bad.returncode != 0, bad.returncode)
    c.ok('scorer names the S04 failure', 'FAIL] S04' in bad.stdout, bad.stdout[-600:])
    ctx.cleanup()


# ------------------------------------------------------------------- main ---
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-k', default=None, help='only tests whose name contains this')
    ap.add_argument('--json', default=None)
    args = ap.parse_args()
    cases = [f for f in CASES if not args.k or args.k in f.__name__]
    results = []
    for fn in cases:
        c = Check(fn.__name__)
        err = None
        try:
            fn(c)
        except Exception as exc:
            err = '%s: %s' % (type(exc).__name__, exc)
            c.ok('test raised no exception', False, traceback.format_exc()[-1200:])
        passed = c.passed
        results.append({'test': fn.__name__, 'passed': passed,
                        'checks': c.items, 'error': err})
        tag = 'PASS' if passed else 'FAIL'
        print('[%s] %s (%d checks%s)'
              % (tag, fn.__name__, len(c.items),
                 '' if passed else ', %d failed' % len(c.failures())))
        for f in c.failures():
            print('       - %s  %s' % (f['check'], f['detail'][:300]))
        if err:
            print('       ! %s' % err)
    total = sum(len(r['checks']) for r in results)
    failed = sum(1 for r in results if not r['passed'])
    bad = sum(1 for r in results for i in r['checks'] if not i['ok'])
    print('\n%d tests, %d checks, %d failed checks, %d failed tests'
          % (len(results), total, bad, failed))
    if args.json:
        Path(args.json).write_text(json.dumps(
            {'schema': 'w260.offline.tests.v1',
             'tests': results,
             'summary': {'tests': len(results), 'checks': total,
                         'failed_checks': bad, 'failed_tests': failed}},
            ensure_ascii=False, indent=1), encoding='utf-8')
        print('json -> %s' % args.json)
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
