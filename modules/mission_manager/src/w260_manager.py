#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.60 — autonomous patrol task manager / fault-recovery engine.

This module contains **all** mission decisions and no ROS imports, so the same
code path is exercised by the real patrol node (src/w260_patrol_node.py) and by
the offline fault-injection tests (tools/test_w260_offline.py).  The node is a
thin adapter that executes the commands the engine asks for.

What the engine owns
  * station sequencing and the completed-station checkpoint
  * bounded navigation retry, including a genuinely different plan on the last
    attempt (transit via HOME) and an explicit re-plan marker per attempt
  * bounded observation retry when the camera / vision node is not producing
    fresh frames (wait grace, then ask the launcher to restart the vision node,
    then wait again; bounded)
  * pause / resume (pause cancels the in-flight Nav2 goal; a paused station is
    NOT counted as a fault and is re-executed on resume)
  * consecutive-failure circuit breaker -> abort patrol, attempt safe HOME
  * terminal states that never lie: manual stop is STOPPED, a patrol with
    failed stations is INCOMPLETE, a breaker abort is ABORTED_SAFE_HOME and a
    failed HOME leg is FAILED.  COMPLETED requires every station DONE **and**
    HOME reached.

What the engine deliberately does NOT do
  * it never inspects or rewrites inventory verdicts.  A slot the perception
    layer could not decide stays undecided; an observation is judged
    "sufficient" only by frame counts / vision health, never by what the slots
    were classified as.  There is no code path here that can promote an
    undecided slot to a negative (absence) verdict.
  * it never publishes velocity; all motion is the adapter's NavigateToPose.

Durability
  * <run>/manager/mission_state.json is rewritten atomically (tmp + fsync +
    os.replace) after every transition; <run>/manager/manager_events.jsonl is
    an append-only journal (flushed per line).  A process kill leaves a
    resumable state file; a corrupt state file falls back to the .bak copy and
    then to a fresh start, and says so in the journal.
"""
from __future__ import annotations

import json
import math
import os
import time
import traceback
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path

STATE_SCHEMA = 'w260.manager.state.v1'
SUMMARY_SCHEMA = 'w260.manager.summary.v1'
MANAGER_DIRNAME = 'manager'

# ---------------------------------------------------------------- phases ----
IDLE = 'IDLE'
RUNNING = 'RUNNING'
PAUSED = 'PAUSED'
RETURNING_HOME = 'RETURNING_HOME'
COMPLETED = 'COMPLETED'                 # every station DONE + HOME reached
INCOMPLETE = 'INCOMPLETE'               # safe HOME, but >=1 station failed
ABORTED_SAFE_HOME = 'ABORTED_SAFE_HOME'  # circuit breaker, HOME reached
STOPPED = 'STOPPED'                     # operator stop, never COMPLETED
FAILED = 'FAILED'                       # could not finish safely (HOME failed)
TERMINAL = {COMPLETED, INCOMPLETE, ABORTED_SAFE_HOME, STOPPED, FAILED}

# ------------------------------------------------------------ station -------
ST_PENDING = 'PENDING'
ST_NAVIGATING = 'NAVIGATING'
ST_NAV_RETRY = 'NAV_RETRY'
ST_OBSERVING = 'OBSERVING'
ST_VISION_WAIT = 'VISION_WAIT'
ST_OBS_RETRY = 'OBS_RETRY'
ST_DONE = 'DONE'
ST_SKIPPED_DONE = 'SKIPPED_DONE'        # completed in an earlier attempt (resume)
ST_FAILED_NAV = 'FAILED_NAV'
ST_OBS_DEGRADED = 'OBS_DEGRADED'
ST_CANCELED = 'CANCELED'
ST_FAILED = 'FAILED'

FAULT_NAV = 'NAV'
FAULT_VISION = 'VISION'
FAULT_OBSERVATION = 'OBSERVATION'
FAULT_INTERNAL = 'INTERNAL'


def _now_iso():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


# ----------------------------------------------------------------- policy ---
@dataclass
class NavPolicy:
    max_attempts: int = 3
    # attempt >= this value is logged as a re-plan (a fresh NavigateToPose goal
    # makes NavFn plan again from the current pose)
    replan_from_attempt: int = 2
    # attempt >= this value transits via HOME first: a genuinely different
    # route, not just the same goal sent again
    via_home_from_attempt: int = 3
    backoff_s: list = field(default_factory=lambda: [0.5, 1.5, 3.0])


@dataclass
class ObservationPolicy:
    max_attempts: int = 2
    min_frames: int = 8            # perception messages inside the window
    min_raw: int = 1               # camera frames saved inside the window
    vision_stale_s: float = 5.0    # sim seconds without a processed frame
    vision_recover_wait_s: float = 30.0
    vision_restart_requests: int = 1   # launcher restart requests per station
    vision_restart_total: int = 6      # launcher restart requests per run


@dataclass
class FaultPolicy:
    max_consecutive: int = 3
    home_max_attempts: int = 3


@dataclass
class Policy:
    nav: NavPolicy = field(default_factory=NavPolicy)
    observation: ObservationPolicy = field(default_factory=ObservationPolicy)
    faults: FaultPolicy = field(default_factory=FaultPolicy)
    poll_s: float = 0.2

    @classmethod
    def from_dict(cls, d):
        d = d or {}
        nav = NavPolicy(**{k: v for k, v in (d.get('nav') or {}).items()
                           if k in NavPolicy.__dataclass_fields__})
        obs = ObservationPolicy(**{k: v for k, v in (d.get('observation') or {}).items()
                                   if k in ObservationPolicy.__dataclass_fields__})
        flt = FaultPolicy(**{k: v for k, v in (d.get('faults') or {}).items()
                             if k in FaultPolicy.__dataclass_fields__})
        poll = float((d.get('mission') or {}).get('poll_s', 0.2))
        return cls(nav=nav, observation=obs, faults=flt, poll_s=poll)

    def to_dict(self):
        return {'nav': vars(self.nav), 'observation': vars(self.observation),
                'faults': vars(self.faults), 'mission': {'poll_s': self.poll_s}}


# -------------------------------------------------------------- outcomes ----
@dataclass
class NavOutcome:
    ok: bool = False
    status: int | None = None          # Nav2 action status (4 = SUCCEEDED)
    paused: bool = False               # canceled because the operator paused
    stopped: bool = False              # canceled because the operator stopped
    timed_out: bool = False
    rejected: bool = False
    duration_s: float | None = None
    pose: dict | None = None
    recoveries: int | None = None
    cancel_ack: bool | None = None       # CancelGoal response matched this goal
    cancel_return_code: int | None = None
    result_pending: bool = False         # terminal Action result not yet received
    detail: dict = field(default_factory=dict)

    def reason(self):
        if self.detail.get('reason'):
            return self.detail['reason']
        if self.timed_out:
            return 'NAV_TIMEOUT'
        if self.rejected:
            return 'NAV_REJECTED'
        if self.status is None:
            return 'NAV_NO_RESULT'
        return 'NAV_STATUS_%s' % self.status


@dataclass
class ObsOutcome:
    ok: bool = False                   # data sufficient (never a verdict)
    frames: int = 0
    raw_saved: int = 0
    decidable_slots: int | None = None
    vision_ok: bool = True
    vision_age_s: float | None = None
    paused: bool = False
    stopped: bool = False
    window: dict = field(default_factory=dict)
    detail: dict = field(default_factory=dict)

    def reason(self):
        if not self.vision_ok:
            return 'VISION_STALE'
        if self.frames < 0:
            return 'VISION_UNAVAILABLE'
        return 'OBS_EVIDENCE_INSUFFICIENT'


@dataclass
class VisionHealth:
    ok: bool = True
    http_ok: bool = True
    processed: int | None = None
    last_sim: float | None = None
    age_s: float | None = None
    note: str = ''


@dataclass
class HomeOutcome:
    ok: bool = False
    attempts: int = 0
    nav: dict = field(default_factory=dict)
    pose: dict | None = None


class Driver:
    """Everything the engine needs from the outside world.

    The ROS adapter (w260_patrol_node.RosDriver) and the offline simulator
    (tools/sim_driver.SimDriver) both implement this.  Methods must not raise
    for ordinary mission faults; they return outcomes instead.
    """

    def now(self):
        raise NotImplementedError

    def navigate(self, goal, *, watch=None, timeout_s=240.0, via_home=False):
        raise NotImplementedError

    def settle(self, *, watch=None, max_s=12.0):
        """Let the robot stop moving before the observation window (adapter)."""
        return 0.0

    def observe(self, station, *, watch=None, attempt=1):
        raise NotImplementedError

    def vision_health(self):
        raise NotImplementedError

    def request_vision_restart(self, station=None):
        return {'ok': False, 'note': 'restart not supported by this driver'}

    def sleep(self, seconds):
        time.sleep(max(0.0, float(seconds)))


class Watch:
    """The adapter polls the operator's control file through this object."""

    def __init__(self, pause_fn=None, stop_fn=None):
        self._pause = pause_fn or (lambda: False)
        self._stop = stop_fn or (lambda: False)

    def pause_requested(self):
        try:
            return bool(self._pause())
        except Exception:
            return False

    def stop_requested(self):
        try:
            return bool(self._stop())
        except Exception:
            return False


class MissionError(RuntimeError):
    pass


# ------------------------------------------------- console-compat events ----
# The W2.57 console reads patrol/events.jsonl (depart / nav result /
# observation window / mission complete) and patrol/summary.json.  The engine
# writes those legacy events itself so the adapter cannot drift from the
# mission decisions, and the console keeps working without any change.
def _legacy_event_sink(run_dir):
    fh = {'f': None}

    def emit(event_name, /, **kw):
        if fh['f'] is None:
            try:
                d = Path(run_dir) / 'patrol'
                d.mkdir(parents=True, exist_ok=True)
                fh['f'] = open(d / 'events.jsonl', 'a', encoding='utf-8')
            except Exception:
                return
        rec = {'t_wall': _now_iso(), 'event': event_name, **kw}
        try:
            fh['f'].write(json.dumps(rec, ensure_ascii=False) + '\n')
            fh['f'].flush()
        except Exception:
            pass

    def close():
        try:
            if fh['f'] is not None:
                fh['f'].close()
        except Exception:
            pass
    emit.close = close
    return emit


# ---------------------------------------------------------------- engine ----
class MissionEngine:
    def __init__(self, route, run_dir, policy=None, driver=None,
                 resume=False, log=None):
        self.route = route
        self.stations = list(route.get('stations') or [])
        self.home = route.get('home') or {'name': 'HOME', 'map': [0.0, 0.0], 'yaw': 0.0}
        self.run_dir = Path(run_dir)
        self.manager_dir = self.run_dir / MANAGER_DIRNAME
        self.manager_dir.mkdir(parents=True, exist_ok=True)
        (self.run_dir / 'patrol').mkdir(parents=True, exist_ok=True)
        self.policy = policy or Policy()
        self.driver = driver
        self.watch = Watch()
        self.log = log or (lambda *a, **k: None)
        self.state_path = self.manager_dir / 'mission_state.json'
        self.events_path = self.manager_dir / 'manager_events.jsonl'
        self._events_fh = open(self.events_path, 'a', encoding='utf-8')
        self.started = False
        self.started_sim = None
        self.error = None
        self.home_leg = None
        self.vision_restart_requests = 0
        self._station_restarts = {}
        self.emit_legacy = _legacy_event_sink(self.run_dir)
        self.phase = IDLE
        self.resumed = bool(resume)
        self.completed = []
        self.failed = []
        self.stations_state = {}
        for i, st in enumerate(self.stations):
            self.stations_state[st['name']] = {
                'station': st['name'], 'index': i, 'state': ST_PENDING,
                'nav_attempts': 0, 'obs_attempts': 0, 'nav_attempt_log': [],
                'obs_attempt_log': [], 'consecutive_failures_at_start': 0,
                'last_fault': None, 'arrival_pose': None, 'settle_sim_s': None,
                'window': None,
            }
        self.retries_total = 0
        self.consecutive_failures = 0
        self.breaker_tripped = False
        self.faults = []
        self.recovery = {'state': 'NONE', 'station': None, 'since_sim': None,
                         'note': ''}
        self._checkpoint_ok = True
        if self.resumed:
            self._load_checkpoint()
        self._persist()

    # ------------------------------------------------------------- journal --
    def _journal(self, event, **kw):
        rec = {'t_wall': _now_iso(), 't_sim': self._t_sim(),
               'event': event, 'phase': self.phase, **kw}
        try:
            self._events_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self._events_fh.flush()
            os.fsync(self._events_fh.fileno())
        except Exception:
            pass
        self.log('manager: %s %s' % (event, json.dumps(kw, ensure_ascii=False)
                                     if kw else ''))

    def _t_sim(self):
        try:
            v = self.driver.now() if self.driver else time.time()
            return round(float(v), 3)
        except Exception:
            return round(time.time(), 3)

    def close(self):
        for closer in (getattr(self.emit_legacy, 'close', None),
                       self._events_fh.close):
            try:
                if closer:
                    closer()
            except Exception:
                pass

    # ---------------------------------------------------------- persistence --
    def _snapshot(self):
        return {
            'schema': STATE_SCHEMA,
            'run_id': self.run_dir.name,
            'updated_at': _now_iso(),
            'phase': self.phase,
            'error': self.error,
            'resumed': self.resumed,
            'started_sim': self.started_sim,
            'sim_now': self._t_sim(),
            'stations_order': [s['name'] for s in self.stations],
            'completed': list(self.completed),
            'failed': list(self.failed),
            'stations': {k: dict(v) for k, v in self.stations_state.items()},
            'retries_total': self.retries_total,
            'consecutive_failures': self.consecutive_failures,
            'breaker_tripped': self.breaker_tripped,
            'max_consecutive': self.policy.faults.max_consecutive,
            'faults': self.faults[-40:],
            'recovery': dict(self.recovery),
            'vision_restart_requests': self.vision_restart_requests,
            'station_restarts': dict(self._station_restarts),
            'policy': self.policy.to_dict(),
            'home_leg': self.home_leg,
        }

    def _persist(self):
        snap = self._snapshot()
        tmp = self.state_path.with_suffix('.json.tmp')
        try:
            with open(tmp, 'w', encoding='utf-8') as fh:
                json.dump(snap, fh, ensure_ascii=False, indent=1)
                fh.flush()
                os.fsync(fh.fileno())
            if self.state_path.exists():
                try:
                    os.replace(self.state_path, self.state_path.with_suffix('.json.bak'))
                except Exception:
                    pass
            os.replace(tmp, self.state_path)
            self._checkpoint_ok = True
        except Exception as exc:
            self._checkpoint_ok = False
            self.log('manager: checkpoint write failed: %r' % (exc,))

    def _load_checkpoint(self):
        for cand in (self.state_path, self.state_path.with_suffix('.json.bak')):
            try:
                raw = json.loads(cand.read_text(encoding='utf-8'))
            except FileNotFoundError:
                continue
            except Exception as exc:
                self._journal('CHECKPOINT_UNREADABLE', file=str(cand), error=repr(exc))
                continue
            if raw.get('schema') != STATE_SCHEMA:
                self._journal('CHECKPOINT_SCHEMA_MISMATCH',
                              file=str(cand), schema=raw.get('schema'))
                continue
            self._apply_checkpoint(raw, cand)
            return
        self.resumed = False
        self._journal('CHECKPOINT_NONE_FRESH_START')

    def _apply_checkpoint(self, raw, src):
        prev_phase = raw.get('phase')
        self.completed = [s for s in raw.get('completed') or []
                          if any(x['name'] == s for x in self.stations)]
        self.failed = [s for s in raw.get('failed') or []
                       if any(x['name'] == s for x in self.stations)]
        for name, rec in (raw.get('stations') or {}).items():
            if name in self.stations_state and isinstance(rec, dict):
                base = self.stations_state[name]
                base.update({k: rec.get(k, base.get(k)) for k in base})
                if name in self.completed:
                    base['state'] = ST_SKIPPED_DONE
                elif base['state'] in (ST_NAVIGATING, ST_OBSERVING, ST_NAV_RETRY,
                                       ST_OBS_RETRY, ST_VISION_WAIT):
                    base['state'] = ST_PENDING     # interrupted mid-station
                    # The attempt that was in flight when the process died never
                    # produced an outcome: like an operator pause it must not
                    # consume retry budget.  Counters are re-derived from the
                    # journaled attempt logs (real-run fix, W2.60-R1: a resumed
                    # station ran "attempt 2" with only one logged attempt).
                    base['nav_attempts'] = len(
                        [x for x in (base.get('nav_attempt_log') or [])
                         if x.get('counted', True)])
                    base['obs_attempts'] = len(
                        [x for x in (base.get('obs_attempt_log') or [])
                         if x.get('counted', True)])
        self.retries_total = int(raw.get('retries_total') or 0)
        self.consecutive_failures = int(raw.get('consecutive_failures') or 0)
        self.breaker_tripped = bool(raw.get('breaker_tripped'))
        self.vision_restart_requests = int(raw.get('vision_restart_requests') or 0)
        self._station_restarts = dict(raw.get('station_restarts') or {})
        self.faults = list(raw.get('faults') or [])
        self.home_leg = raw.get('home_leg')
        self.started_sim = raw.get('started_sim')
        if prev_phase in TERMINAL:
            self.phase = prev_phase
        self._journal('CHECKPOINT_LOADED', file=str(src), previous_phase=prev_phase,
                      completed=len(self.completed), retries_total=self.retries_total)

    # --------------------------------------------------------------- phase --
    def _set_phase(self, phase, **kw):
        if phase != self.phase:
            self._journal('PHASE', was=self.phase, now=phase, **kw)
        self.phase = phase
        self._persist()

    def _set_recovery(self, state, station=None, note=''):
        self.recovery = {'state': state, 'station': station,
                         'since_sim': self._t_sim(), 'note': note}
        self._persist()

    def _fault(self, klass, station, reason, attempt=None, **extra):
        rec = {'kind': klass, 'station': station, 'reason': reason,
               'attempt': attempt, 't_sim': self._t_sim(), **extra}
        self.faults.append(rec)
        st = self.stations_state.get(station)
        if st is not None:
            st['last_fault'] = rec
        self._journal('FAULT', **rec)
        self._persist()
        return rec

    # ------------------------------------------------------------ operator --
    def pause_requested(self):
        return self.watch.pause_requested()

    def stop_requested(self):
        return self.watch.stop_requested()

    def _wait_if_paused(self, station=None):
        """Block while paused.  Returns True if a stop arrived meanwhile.

        Pausing is not a fault: the in-flight goal was canceled by the adapter
        (paused outcome), the station stays unfinished, and the caller re-runs
        the same attempt after resume.  The phase before the pause is restored
        on resume (RUNNING, or RETURNING_HOME for the HOME leg).
        """
        if not self.pause_requested():
            return False
        prev_phase = self.phase
        self._set_phase(PAUSED, station=station)
        st = self.stations_state.get(station) if station else None
        if st is not None:
            st['state'] = ST_PENDING
            self._persist()
        self._journal('PAUSE_ACK', station=station)
        while self.pause_requested():
            if self.stop_requested():
                self._journal('STOP_WHILE_PAUSED', station=station)
                return True
            self.driver.sleep(self.policy.poll_s)
        self._journal('RESUME_ACK', station=station, phase=prev_phase)
        self.phase = prev_phase if prev_phase not in (PAUSED, IDLE) else RUNNING
        self._persist()
        return False

    # ----------------------------------------------------------- navigation --
    def _nav_once(self, name, goal, attempt, via_home):
        self._journal('NAV_ATTEMPT', station=name, attempt=attempt,
                      strategy=('VIA_HOME' if via_home else
                                ('REPLAN' if attempt >= self.policy.nav.replan_from_attempt
                                 else 'SAME_GOAL')))
        if via_home:
            hgoal = {'name': 'HOME', 'map': self.home.get('map'), 'yaw': self.home.get('yaw')}
            # via_home=True marks this HOME call as a transit, so evidence can
            # tell it apart from the real HOME leg of _go_home().
            hout = self.driver.navigate(hgoal, watch=self.watch,
                                        timeout_s=goal.get('nav_timeout_s', 240.0),
                                        via_home=True)
            self._journal('NAV_VIA_HOME_LEG', station=name, status=hout.status,
                          ok=bool(hout.ok), paused=bool(hout.paused),
                          stopped=bool(hout.stopped))
            if hout.paused or hout.stopped:
                return hout
        # A route without nav_timeout_s carries the key with value None: `.get`
        # with a default is not enough (real-run failure, W2.60-R1).
        return self.driver.navigate(goal, watch=self.watch,
                                    timeout_s=goal.get('nav_timeout_s') or 240.0,
                                    via_home=via_home)

    def _navigate_station(self, st, rec):
        name = st['name']
        goal = {'name': name, 'map': st['map'], 'yaw': st.get('yaw', 0.0),
                'nav_timeout_s': st.get('nav_timeout_s')}
        max_att = max(1, int(self.policy.nav.max_attempts))
        while True:
            if self.stop_requested():
                rec['state'] = ST_CANCELED
                self._persist()
                return NavOutcome(stopped=True)
            if self.pause_requested():
                if self._wait_if_paused(name):
                    rec['state'] = ST_CANCELED
                    self._persist()
                    return NavOutcome(stopped=True)
            attempt = int(rec['nav_attempts']) + 1
            if attempt > max_att:
                rec['state'] = ST_FAILED_NAV
                self._persist()
                return NavOutcome(ok=False, status=None, detail={'exhausted': True})
            if attempt > 1:
                self.retries_total += 1
                backoff = self.policy.nav.backoff_s
                delay = backoff[min(attempt - 2, len(backoff) - 1)] if backoff else 0.0
                self._set_recovery('NAV_RETRY', name,
                                   '第 %d/%d 次导航尝试（%s）'
                                   % (attempt, max_att,
                                      '经 HOME 重新规划' if attempt >= self.policy.nav.via_home_from_attempt
                                      else '重新下发目标，NavFn 重新规划'))
                self.driver.sleep(delay)
                if self.stop_requested():
                    rec['state'] = ST_CANCELED
                    self._persist()
                    return NavOutcome(stopped=True)
            via_home = attempt >= self.policy.nav.via_home_from_attempt
            rec['state'] = ST_NAVIGATING if attempt == 1 else ST_NAV_RETRY
            rec['nav_attempts'] = attempt
            self.emit_legacy('depart', station=name, goal=st['map'],
                             yaw=st.get('yaw'), attempt=attempt,
                             strategy=('VIA_HOME' if via_home else
                                       ('REPLAN' if attempt >= self.policy.nav.replan_from_attempt
                                        else 'SAME_GOAL')))
            self._persist()
            out = self._nav_once(name, goal, attempt, via_home)
            if not (out.paused or out.stopped):
                # A pause/stop cancel is not a navigation result; the console
                # must not count it as a reached station.
                self.emit_legacy('nav result', name=name, status=out.status,
                                 dur_sim_s=out.duration_s, attempt=attempt)
            rec['nav_attempt_log'].append({
                'attempt': attempt,
                'strategy': 'VIA_HOME' if via_home else
                            ('REPLAN' if attempt >= self.policy.nav.replan_from_attempt
                             else 'SAME_GOAL'),
                'ok': bool(out.ok), 'status': out.status,
                'paused': bool(out.paused), 'stopped': bool(out.stopped),
                'timed_out': bool(out.timed_out), 'rejected': bool(out.rejected),
                'cancel_ack': out.cancel_ack,
                'cancel_return_code': out.cancel_return_code,
                'result_pending': bool(out.result_pending),
                'duration_s': out.duration_s, 't_sim': self._t_sim()})
            self._persist()
            if out.stopped:
                self._journal('NAV_CANCEL_CONFIRMED', station=name,
                              cancel_ack=out.cancel_ack,
                              cancel_return_code=out.cancel_return_code,
                              status=out.status,
                              result_pending=bool(out.result_pending))
                rec['state'] = ST_CANCELED
                self._persist()
                return out
            if out.paused:
                # Operator pause: the attempt is not a fault and does not count
                # against the retry budget.
                rec['nav_attempts'] = attempt - 1
                rec['nav_attempt_log'][-1]['counted'] = False
                self._persist()
                if self._wait_if_paused(name):
                    rec['state'] = ST_CANCELED
                    self._persist()
                    return NavOutcome(stopped=True)
                continue
            if out.ok:
                rec['arrival_pose'] = out.pose
                rec['last_fault'] = None
                self._set_recovery('NONE', None, '')
                self._persist()
                return out
            self._fault(FAULT_NAV, name, out.reason(), attempt=attempt,
                        status=out.status, timed_out=out.timed_out,
                        rejected=out.rejected)
            if attempt >= max_att:
                rec['state'] = ST_FAILED_NAV
                self._persist()
                return out

    # ---------------------------------------------------------- observation --
    def _vision_wait(self, name):
        """Wait for the vision pipeline to come back.  Bounded restart request.

        Two independent budgets: per station (a flapping vision node may only
        be restarted N times per station) and per run (a node that keeps dying
        must not be restarted without limit for the whole patrol).
        """
        pol = self.policy.observation
        wait_s = float(pol.vision_recover_wait_s)
        deadline = self._t_sim() + wait_s
        wall_deadline = time.monotonic() + wait_s
        station_used = self._station_restarts.get(name, 0)
        requested = False
        while self._t_sim() < deadline and time.monotonic() < wall_deadline:
            if self.stop_requested() or self.pause_requested():
                return {'ok': False, 'paused': self.pause_requested(),
                        'stopped': self.stop_requested()}
            h = self.driver.vision_health()
            if h.ok:
                self._journal('VISION_RECOVERED', station=name, health=vars(h))
                return {'ok': True, 'paused': False, 'stopped': False}
            if (not requested and station_used < pol.vision_restart_requests
                    and self.vision_restart_requests < pol.vision_restart_total):
                station_used += 1
                self._station_restarts[name] = station_used
                self.vision_restart_requests += 1
                # A restart request is a recovery action and is reported in the
                # retry total (tools/score_w260.py S07 counts it).
                self.retries_total += 1
                requested = True
                r = self.driver.request_vision_restart(name)
                self._journal('VISION_RESTART_REQUEST', station=name,
                              result=r, station_count=station_used,
                              run_count=self.vision_restart_requests)
                self._set_recovery('VISION_RESTART', name,
                                   '视觉节点无新帧，已请求启动器重启视觉节点'
                                   '（本观察位第 %d 次）' % station_used)
            self.driver.sleep(1.0)
        return {'ok': False, 'paused': False, 'stopped': False}

    def _observe_station(self, st, rec):
        name = st['name']
        pol = self.policy.observation
        max_att = max(1, int(pol.max_attempts))
        while True:
            if self.stop_requested():
                return ObsOutcome(stopped=True)
            if self.pause_requested():
                if self._wait_if_paused(name):
                    return ObsOutcome(stopped=True)
            h = self.driver.vision_health()
            if not h.ok:
                self._fault(FAULT_VISION, name, 'VISION_STALE', attempt=rec['obs_attempts'] + 1,
                            health=vars(h))
                rec['state'] = ST_VISION_WAIT
                self._persist()
                self._set_recovery('VISION_WAIT', name,
                                   '视觉数据陈旧（%.1f s），等待恢复'
                                   % (h.age_s if h.age_s is not None else -1))
                w = self._vision_wait(name)
                if w['stopped']:
                    return ObsOutcome(stopped=True)
                if w['paused']:
                    if self._wait_if_paused(name):
                        return ObsOutcome(stopped=True)
                h = self.driver.vision_health()
                if not h.ok:
                    rec['obs_attempts'] = int(rec['obs_attempts']) + 1
                    rec['obs_attempt_log'].append({
                        'attempt': rec['obs_attempts'], 'ok': False,
                        'reason': 'VISION_STALE', 'frames': 0,
                        't_sim': self._t_sim()})
                    self._persist()
                    if rec['obs_attempts'] >= max_att:
                        rec['state'] = ST_OBS_DEGRADED
                        self._persist()
                        return ObsOutcome(ok=False, vision_ok=False, frames=0)
                    continue
            attempt = int(rec['obs_attempts']) + 1
            if attempt > max_att:
                rec['state'] = ST_OBS_DEGRADED
                self._persist()
                return ObsOutcome(ok=False, frames=0)
            if attempt > 1:
                self.retries_total += 1
                self._set_recovery('OBS_RETRY', name,
                                   '第 %d/%d 次观察尝试（重新观察 %s）'
                                   % (attempt, max_att, name))
            rec['state'] = ST_OBSERVING if attempt == 1 else ST_OBS_RETRY
            rec['obs_attempts'] = attempt
            self._persist()
            self._journal('OBS_ATTEMPT', station=name, attempt=attempt)
            out = self.driver.observe(st, watch=self.watch, attempt=attempt)
            rec['obs_attempt_log'].append({
                'attempt': attempt, 'ok': bool(out.ok), 'frames': out.frames,
                'raw_saved': out.raw_saved, 'decidable_slots': out.decidable_slots,
                'vision_ok': bool(out.vision_ok), 'paused': bool(out.paused),
                'stopped': bool(out.stopped), 't_sim': self._t_sim()})
            rec['window'] = out.window or rec.get('window')
            win = out.window or {}
            if not (out.paused or out.stopped):
                self.emit_legacy('observation window', station=name,
                                 frames=out.frames, raw=out.raw_saved,
                                 t0=win.get('t0_sim'), t1=win.get('t1_sim'),
                                 attempt=attempt)
            self._persist()
            if out.stopped:
                return out
            if out.paused:
                rec['obs_attempts'] = attempt - 1
                rec['obs_attempt_log'][-1]['counted'] = False
                self._persist()
                if self._wait_if_paused(name):
                    return ObsOutcome(stopped=True)
                continue
            if out.ok:
                rec['last_fault'] = None
                self._set_recovery('NONE', None, '')
                self._persist()
                return out
            self._fault(FAULT_OBSERVATION, name, out.reason(), attempt=attempt,
                        frames=out.frames, raw_saved=out.raw_saved,
                        vision_ok=out.vision_ok)
            if attempt >= max_att:
                rec['state'] = ST_OBS_DEGRADED
                self._persist()
                return out

    # ---------------------------------------------------------------- home --
    def _navigate_home_attempt(self, goal, attempt):
        return self.driver.navigate(goal, watch=self.watch,
                                    timeout_s=goal.get('nav_timeout_s') or 240.0,
                                    via_home=False)

    def _go_home(self, reason):
        self._set_phase(RETURNING_HOME, reason=reason)
        hgoal = {'name': self.home.get('name', 'HOME'),
                 'map': self.home.get('map'), 'yaw': self.home.get('yaw', 0.0),
                 'nav_timeout_s': self.home.get('nav_timeout_s')}
        max_att = max(1, int(self.policy.faults.home_max_attempts))
        attempts = 0
        self._set_recovery('SAFE_HOME', None, '尝试安全返回 HOME（%s）' % reason)
        while attempts < max_att:
            if self.stop_requested():
                self._journal('STOP_BEFORE_HOME_ATTEMPT', attempts=attempts)
                self.home_leg = {'reason': reason, 'attempts': attempts,
                                 'nav': {'status': None, 'stopped': True},
                                 'final_pose': None, 'ok': False}
                return HomeOutcome(ok=False, attempts=attempts,
                                   nav={'stopped': True})
            if self.pause_requested():
                if self._wait_if_paused(self.home.get('name', 'HOME')):
                    self.home_leg = {'reason': reason, 'attempts': attempts,
                                     'nav': {'stopped': True}, 'ok': False}
                    return HomeOutcome(ok=False, attempts=attempts,
                                       nav={'stopped': True})
            attempts += 1
            if attempts > 1:
                self.retries_total += 1
            self._journal('HOME_ATTEMPT', reason=reason, attempt=attempts)
            out = self._navigate_home_attempt(hgoal, attempts)
            self.home_leg = {'reason': reason, 'attempts': attempts,
                             'nav': {'status': out.status, 'ok': bool(out.ok),
                                     'timed_out': bool(out.timed_out),
                                     'rejected': bool(out.rejected),
                                     'paused': bool(out.paused),
                                     'stopped': bool(out.stopped),
                                     'duration_s': out.duration_s,
                                     'reason': None if out.ok else out.reason()},
                             'final_pose': out.pose, 'ok': bool(out.ok)}
            self._persist()
            if out.stopped or out.paused:
                self._journal('HOME_INTERRUPTED', paused=bool(out.paused),
                              stopped=bool(out.stopped))
                return HomeOutcome(ok=False, attempts=attempts,
                                   nav={'stopped': True, 'result_pending': out.result_pending,
                                        'reason': out.reason()}, pose=out.pose)
            if out.ok:
                return HomeOutcome(ok=True, attempts=attempts, pose=out.pose,
                                   nav={'status': out.status})
            self._fault(FAULT_NAV, 'HOME', out.reason(), attempt=attempts,
                        status=out.status)
            self.driver.sleep(1.0)
        return HomeOutcome(ok=False, attempts=attempts,
                           nav={'status': None, 'exhausted': True},
                           pose=self.home_leg.get('final_pose') if self.home_leg else None)

    # ----------------------------------------------------------------- run --
    def run(self):
        if self.driver is None:
            raise MissionError('driver is required')
        self.started = True
        if self.started_sim is None:
            self.started_sim = self._t_sim()
        try:
            if self.phase in TERMINAL:
                # A completed/aborted run resumed: nothing to do, but never
                # silently rewrite STOPPED or FAILED as COMPLETED.
                self._journal('RESUME_ON_TERMINAL', phase=self.phase)
                return self._finish(self.phase)
            self._set_phase(RUNNING, resumed=self.resumed,
                            completed=len(self.completed))
            self._journal('MISSION_START', stations=len(self.stations),
                          completed_already=list(self.completed),
                          max_consecutive=self.policy.faults.max_consecutive)
            aborted = None
            for i, st in enumerate(self.stations):
                name = st['name']
                if name in self.completed:
                    rec = self.stations_state[name]
                    rec['state'] = ST_SKIPPED_DONE
                    self._journal('STATION_SKIPPED_COMPLETED', station=name)
                    continue
                if self.stop_requested():
                    return self._finish(STOPPED, reason='operator_stop')
                if self.pause_requested():
                    if self._wait_if_paused(name):
                        return self._finish(STOPPED, reason='operator_stop')
                rec = self.stations_state[name]
                rec['state'] = ST_PENDING
                rec['consecutive_failures_at_start'] = self.consecutive_failures
                self._journal('STATION_BEGIN', station=name, index=i,
                              attempt_nav=rec['nav_attempts'])
                nav = self._navigate_station(st, rec)
                if nav.stopped:
                    if nav.result_pending and nav.detail.get('reason'):
                        return self._finish(FAILED, reason=nav.reason())
                    return self._finish(STOPPED, reason='operator_stop')
                if not nav.ok:
                    self._register_failure(name)
                    if self.consecutive_failures >= self.policy.faults.max_consecutive:
                        aborted = ('consecutive_nav_failures', name)
                        break
                    continue
                rec['state'] = ST_OBSERVING
                self._persist()
                try:
                    rec['settle_sim_s'] = self.driver.settle(
                        watch=self.watch, max_s=float(st.get('settle_s', 12.0)))
                except Exception as exc:
                    self._journal('SETTLE_ERROR', station=name, error=repr(exc))
                obs = self._observe_station(st, rec)
                if obs.stopped:
                    return self._finish(STOPPED, reason='operator_stop')
                if obs.ok:
                    rec['state'] = ST_DONE
                    self._persist()
                    self.completed.append(name)
                    self.consecutive_failures = 0
                    self._set_recovery('NONE', None, '')
                    self._journal('STATION_DONE', station=name,
                                  nav_attempts=rec['nav_attempts'],
                                  obs_attempts=rec['obs_attempts'],
                                  frames=(rec.get('window') or {}).get('frames'))
                    self._persist()
                else:
                    rec['state'] = ST_OBS_DEGRADED
                    self._register_failure(name)
                    if self.consecutive_failures >= self.policy.faults.max_consecutive:
                        aborted = ('consecutive_failures', name)
                        break
            if aborted:
                reason, station = aborted
                self.breaker_tripped = True
                self._journal('CIRCUIT_BREAKER', reason=reason, station=station,
                              consecutive=self.consecutive_failures,
                              threshold=self.policy.faults.max_consecutive)
                home = self._go_home('circuit_breaker:%s' % reason)
                if home.nav.get('stopped'):
                    return self._finish(STOPPED, reason='operator_stop')
                return self._finish(ABORTED_SAFE_HOME if home.ok else FAILED,
                                    reason='circuit_breaker:%s' % reason,
                                    safe_home=bool(home.ok))
            missing = [s['name'] for s in self.stations if s['name'] not in self.completed]
            home = self._go_home('mission_end' if not missing else 'mission_partial')
            if home.nav.get('stopped') and not home.nav.get('result_pending'):
                return self._finish(STOPPED, reason='operator_stop')
            if not home.ok:
                return self._finish(FAILED, reason='home_failed',
                                    missing=missing)
            if missing:
                return self._finish(INCOMPLETE if self.completed else FAILED, reason='stations_failed',
                                    missing=missing, safe_home=True)
            return self._finish(COMPLETED, safe_home=True)
        except Exception as exc:
            self.error = '%s: %s' % (type(exc).__name__, exc)
            self._journal('ENGINE_ERROR', error=self.error,
                          traceback=traceback.format_exc())
            try:
                self._persist()
            except Exception:
                pass
            raise
        finally:
            self.close()

    def _register_failure(self, name):
        if name not in self.failed:
            self.failed.append(name)
        self.consecutive_failures += 1
        self._persist()

    # -------------------------------------------------------------- finish --
    def _finish(self, state, reason=None, **extra):
        if state == COMPLETED:
            self.consecutive_failures = 0
            self.emit_legacy('mission complete')
        # Terminal: no recovery is in progress any more; leaving the last
        # recovery state here would show "安全返回 HOME" on a finished run.
        self.recovery = {'state': 'NONE', 'station': None,
                         'since_sim': self._t_sim(), 'note': ''}
        self._set_phase(state, reason=reason, **extra)
        self._journal('MISSION_END', state=state, reason=reason, **extra,
                      completed=list(self.completed), failed=list(self.failed),
                      retries_total=self.retries_total,
                      checkpoint_ok=self._checkpoint_ok)
        summary = self._write_summary(state, reason, **extra)
        return summary

    def _write_summary(self, state, reason=None, **extra):
        stations = []
        for st in self.stations:
            rec = self.stations_state[st['name']]
            nav_log = rec.get('nav_attempt_log') or []
            last = nav_log[-1] if nav_log else {}
            entry = {
                'station': st['name'], 'index': rec['index'],
                'nav': {'name': st['name'], 'goal_map': st['map'],
                        'goal_yaw': st.get('yaw'),
                        'accepted': last.get('status') is not None,
                        'status': last.get('status'),
                        'dur_sim_s': last.get('duration_s'),
                        'timed_out': bool(last.get('timed_out')),
                        'recoveries': None,
                        'attempts': rec['nav_attempts'],
                        'attempt_log': nav_log},
                'arrival_pose': rec.get('arrival_pose'),
                'settle_sim_s': rec.get('settle_sim_s'),
                'window': rec.get('window'),
                'manager': {'state': rec['state'],
                            'obs_attempts': rec['obs_attempts'],
                            'obs_attempt_log': rec.get('obs_attempt_log'),
                            'last_fault': rec.get('last_fault')},
            }
            stations.append(entry)
        summary = {
            'schema': 'w257.run.summary.v1',       # console compatibility
            'run_id': self.run_dir.name,
            'ended_at': _now_iso(),
            'route': str(self.route.get('_source') or ''),
            'started_sim': self.started_sim,
            'ended_sim': self._t_sim(),
            'duration_sim_s': (round(self._t_sim() - self.started_sim, 2)
                               if self.started_sim is not None else None),
            'state': state, 'error': self.error,
            'stations': stations,
            'home_leg': self.home_leg,
            'manager': {
                'schema': SUMMARY_SCHEMA,
                'reason': reason,
                'completed': list(self.completed),
                'failed': list(self.failed),
                'retries_total': self.retries_total,
                'consecutive_failures': self.consecutive_failures,
                'breaker_tripped': self.breaker_tripped,
                'max_consecutive': self.policy.faults.max_consecutive,
                'vision_restart_requests': self.vision_restart_requests,
                'faults': self.faults,
                'checkpoint_ok': self._checkpoint_ok,
                **extra,
            },
        }
        out = self.run_dir / 'patrol' / 'summary.json'
        tmp = out.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                       encoding='utf-8')
        os.replace(tmp, out)
        return summary


def load_policy(path):
    import yaml
    raw = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    return Policy.from_dict(raw)


def is_terminal_state(state):
    return state in TERMINAL


# ------------------------------------------------------------------ misc ----
def human_reason(reason):
    table = {
        'NAV_TIMEOUT': '导航超时', 'NAV_REJECTED': 'Nav2 拒绝目标',
        'NAV_NO_RESULT': 'Nav2 无结果', 'VISION_STALE': '视觉数据陈旧',
        'OBS_EVIDENCE_INSUFFICIENT': '观察证据不足',
        'operator_stop': '操作员安全停止',
        'consecutive_nav_failures': '连续导航失败触发熔断',
        'consecutive_failures': '连续失败触发熔断',
        'home_failed': '返回 HOME 失败',
        'mission_end': '巡检结束返回 HOME',
        'mission_partial': '部分观察位失败，返回 HOME',
    }
    if reason is None:
        return ''
    s = str(reason)
    if s.startswith('NAV_STATUS_'):
        return 'Nav2 状态 %s' % s.rsplit('_', 1)[-1]
    if s.startswith('circuit_breaker:'):
        return '熔断：%s（已尝试安全返回 HOME）' % human_reason(s.split(':', 1)[1])
    return table.get(s, s)


def _dist(a, b):
    try:
        return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))
    except Exception:
        return float('inf')
