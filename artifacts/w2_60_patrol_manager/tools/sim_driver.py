#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Deterministic simulated driver for W2.60 fault injection (no ROS, no Gazebo).

A virtual clock advances with sleep(), so a 4-station mission with retries runs
in milliseconds.  Faults are scripted per station/attempt so every engine
branch gets a reproducible input:

  SimDriver(script={
      'nav':  {'obs_A2': ['FAIL', 'FAIL', 'OK']},     # per attempt
      'obs':  {'obs_B1': ['FATAL', 'OK']},            # frames/vision faults
      'vision_down': [(0, 40)],                       # virtual-time windows
      'vision_restart_heals': True,
      'crash_at': ('nav', 'obs_B1', 1),               # simulated kill
  })

nav outcome codes: OK, FAIL (status 6), TIMEOUT, REJECT, CANCELED
obs outcome codes: OK, NO_FRAMES, NO_RAW, VISION_STALE, FATAL
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'src'))

import w260_manager as M  # noqa: E402


class SimCrash(RuntimeError):
    """Simulated process kill: the engine never gets to finish the run."""


class SimControl:
    def __init__(self):
        self.pause = False
        self.stop = False
        self.hooks = []          # callables(event: dict)

    def emit(self, **ev):
        for h in list(self.hooks):
            h(ev)

    def watch(self):
        return M.Watch(pause_fn=lambda: self.pause, stop_fn=lambda: self.stop)


class SimDriver(M.Driver):
    def __init__(self, script=None, control=None, start_t=0.0):
        self.script = script or {}
        self.control = control or SimControl()
        self.t = float(start_t)
        self.nav_calls = []
        self.obs_calls = []
        self.restart_requests = []
        self.settle_calls = []
        self._nav_used = {}
        self._obs_used = {}
        self.vision_restart_heals = bool(self.script.get('vision_restart_heals', True))
        self.vision_down = [tuple(w) for w in (self.script.get('vision_down') or [])]
        self._vision_healed_at = None
        self._last_processed = 0.0
        self.crashed = False

    # ------------------------------------------------------------- clock ----
    def now(self):
        return round(self.t, 3)

    def sleep(self, seconds):
        self.t += max(0.0, float(seconds))
        # Lets a test act as "the operator" while the engine blocks (pause,
        # backoff, vision wait).  Not every sleep is interesting, so the hook
        # gets the virtual time and decides.
        self.control.emit(kind='SLEEP', t=self.t)

    # ------------------------------------------------------------- vision ---
    def _vision_alive(self):
        if self._vision_healed_at is not None:
            return True
        for t0, t1 in self.vision_down:
            if t0 <= self.t < t1:
                return False
        return True

    def vision_health(self):
        h = M.VisionHealth()
        if self._vision_alive():
            h.ok = True
            h.age_s = 0.2
            h.last_sim = self.t
            h.processed = 100
        else:
            h.ok = False
            h.http_ok = True
            h.age_s = 99.0
            h.last_sim = self.t - 99.0
            h.note = 'simulated stale vision'
        return h

    def request_vision_restart(self, station=None):
        self.restart_requests.append({'station': station, 't': self.t})
        self.control.emit(kind='VISION_RESTART', station=station, t=self.t)
        if self.vision_restart_heals:
            # the restarted node is healthy from the next wait tick onward
            self._vision_healed_at = self.t
        return {'ok': True, 'sim': True, 'heals': self.vision_restart_heals}

    # --------------------------------------------------------- navigation ---
    def _code(self, table, name, attempt, default):
        seq = table.get(name)
        if not seq:
            return default
        return seq[min(attempt - 1, len(seq) - 1)]

    def navigate(self, goal, *, watch=None, timeout_s=240.0, via_home=False):
        name = goal.get('name')
        attempt = self._nav_used.get(name, 0) + 1
        self._nav_used[name] = attempt
        self.nav_calls.append({'name': name, 'attempt': attempt,
                               'via_home': bool(via_home), 't': self.t})
        self.control.emit(kind='NAV', name=name, attempt=attempt,
                          via_home=bool(via_home), t=self.t)
        crash = self.script.get('crash_at')
        if crash and crash[0] == 'nav' and crash[1] == name and crash[2] == attempt:
            self.crashed = True
            raise SimCrash('simulated kill during nav %s attempt %d' % (name, attempt))
        if self.control.stop:
            return M.NavOutcome(stopped=True)
        if self.control.pause:
            return M.NavOutcome(paused=True, status=-4)
        code = self._code(self.script.get('nav') or {}, name, attempt,
                          'OK' if not via_home else 'OK')
        out = M.NavOutcome()
        if code == 'OK':
            self.t += 6.0
            out.ok = True
            out.status = 4
            out.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        elif code == 'FAIL':
            self.t += 4.0
            out.status = 6
        elif code == 'TIMEOUT':
            self.t += float(timeout_s)
            out.status = -4
            out.timed_out = True
        elif code == 'REJECT':
            self.t += 1.0
            out.status = -3
            out.rejected = True
        elif code == 'CANCELED':
            self.t += 1.0
            out.status = 5
        else:
            raise AssertionError('unknown nav code %r' % code)
        out.duration_s = 6.0
        return out

    def settle(self, *, watch=None, max_s=12.0):
        self.settle_calls.append(self.t)
        self.t += 0.5
        return 0.5

    # -------------------------------------------------------- observation ---
    def observe(self, station, *, watch=None, attempt=1):
        name = station['name']
        self._obs_used[name] = self._obs_used.get(name, 0) + 1
        self.obs_calls.append({'name': name, 'attempt': attempt, 't': self.t})
        self.control.emit(kind='OBS', name=name, attempt=attempt, t=self.t)
        crash = self.script.get('crash_at')
        if crash and crash[0] == 'obs' and crash[1] == name and crash[2] == attempt:
            self.crashed = True
            raise SimCrash('simulated kill during obs %s attempt %d' % (name, attempt))
        if self.control.stop:
            return M.ObsOutcome(stopped=True)
        if self.control.pause:
            return M.ObsOutcome(paused=True)
        code = self._code(self.script.get('obs') or {}, name, attempt, 'OK')
        dur = float(station.get('observe_s', 18.0))
        self.t += dur
        out = M.ObsOutcome()
        out.window = {'t0_sim': self.t - dur, 't1_sim': self.t,
                      'frames': 0, 'raw_saved': 0}
        if code == 'OK':
            out.frames = max(8, int(dur * 7))
            out.raw_saved = max(1, int(dur))
            out.decidable_slots = 4
            out.vision_ok = True
            out.ok = True
        elif code == 'NO_FRAMES':
            out.frames = 0
            out.raw_saved = 0
            out.vision_ok = True
        elif code == 'NO_RAW':
            out.frames = max(8, int(dur * 7))
            out.raw_saved = 0
            out.vision_ok = True
        elif code == 'VISION_STALE':
            out.frames = 0
            out.vision_ok = False
            out.vision_age_s = 99.0
        elif code == 'FATAL':
            out.frames = 0
            out.raw_saved = 0
            out.vision_ok = False
        else:
            raise AssertionError('unknown obs code %r' % code)
        out.window.update({'frames': out.frames, 'raw_saved': out.raw_saved})
        return out


def fast_policy(**over):
    pol = M.Policy()
    pol.poll_s = 0.001
    pol.nav.backoff_s = [0.0, 0.0, 0.0]
    pol.observation.vision_recover_wait_s = 4.0
    pol.observation.min_frames = 8
    pol.observation.min_raw = 1
    for k, v in (over or {}).items():
        sec, field = k.split('__', 1)
        setattr(getattr(pol, sec), field, v)
    return pol


def small_route():
    return {
        'schema': 'w260.test.route',
        'stations': [
            {'name': 'obs_A1', 'map': [1.25, -0.6], 'yaw': 1.5708, 'observe_s': 2.0,
             'slots': ['A1-L1-C1', 'A1-L1-C2', 'A1-L2-C1', 'A1-L2-C2']},
            {'name': 'obs_A2', 'map': [3.95, -0.6], 'yaw': 1.5708, 'observe_s': 2.0,
             'slots': ['A2-L1-C1', 'A2-L1-C2', 'A2-L2-C1', 'A2-L2-C2']},
            {'name': 'obs_B1', 'map': [3.95, 0.6], 'yaw': -1.5708, 'observe_s': 2.0,
             'slots': ['B1-L1-C1', 'B1-L1-C2', 'B1-L2-C1', 'B1-L2-C2']},
            {'name': 'obs_B2', 'map': [1.25, 0.6], 'yaw': -1.5708, 'observe_s': 2.0,
             'slots': ['B2-L1-C1', 'B2-L1-C2', 'B2-L2-C1', 'B2-L2-C2']},
        ],
        'home': {'name': 'HOME', 'map': [0.0, 0.0], 'yaw': 0.0},
    }
