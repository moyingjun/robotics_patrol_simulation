"""Three-mode switch coordinator (pure Python, no ROS imports).

The coordinator never publishes velocity and never talks to ROS directly.
Every effect goes through the injected Backend, which is the C4 host inside the
isolated Phase A namespace.  The switch is deliberately *not* an emergency
stop: it uses the existing patrol pause, Nav2 cancel, lease release and
physical-settle evidence.

States: SWITCH_REQUESTED -> QUIESCING -> SETTLING -> AUTHORITY_TRANSFER -> READY
Failure: SWITCH_FAILED (the previous mode stays in force).
"""
from math import isfinite
from threading import RLock
from time import monotonic

MODES = ("PATROL", "TELEOP", "AI")
MODE_LABEL = {"PATROL": "自动巡检", "TELEOP": "人工驾驶", "AI": "AI 自主任务"}
SWITCH_PHASES = ("SWITCH_REQUESTED", "QUIESCING", "SETTLING", "AUTHORITY_TRANSFER",
                 "READY", "SWITCH_FAILED")


class SwitchError(RuntimeError):
    def __init__(self, step, reason, detail=None):
        super().__init__(f"{step}: {reason}")
        self.step, self.reason, self.detail = step, reason, detail


def _finite(value):
    return type(value) in (int, float) and isfinite(value)


class Coordinator:
    """Serialise one mode switch at a time and record every step."""

    def __init__(self, backend, *, mode="PATROL", generation=0, clock=monotonic, sleep=None,
                 quiesce_timeout=25.0, settle_timeout=16.0, poll=0.1):
        self.backend = backend
        self.clock = clock
        self._sleep = sleep
        self.quiesce_timeout = quiesce_timeout
        self.settle_timeout = settle_timeout
        self.poll = poll
        self.lock = RLock()
        self.mode = mode
        self.generation = int(generation)
        self.phase = "READY"
        self.origin = None
        self.target = None
        self.steps = []
        self.error = None
        self.started = None
        self.finished = None
        self.request_count = 0
        self.backend.set_mode(self.mode, self.generation, "boot")

    # ------------------------------------------------------------- helpers --
    def _record(self, event, **fields):
        row = {"event": event, "monotonic": self.clock(), **fields}
        self.steps.append(row)
        try:
            self.backend.log_switch(row)
        except Exception:            # logging must never break a switch
            pass

    def _sleep_once(self):
        if self._sleep is not None:
            self._sleep(self.poll)
            return
        import time
        time.sleep(self.poll)

    def snapshot(self):
        with self.lock:
            return {"mode": self.mode, "generation": self.generation, "phase": self.phase,
                    "origin": self.origin, "target": self.target,
                    "error": self.error, "steps": self.steps[-40:],
                    "started": self.started, "finished": self.finished,
                    "request_count": self.request_count}

    # ------------------------------------------------------------ requests --
    def request(self, target, reason="operator"):
        """Blocking switch.  Call from a worker thread, never the RPC loop."""
        if target not in MODES:
            return {"ok": False, "error": f"unknown mode {target}"}
        with self.lock:
            if self.phase in ("SWITCH_REQUESTED", "QUIESCING", "SETTLING",
                              "AUTHORITY_TRANSFER"):
                return {"ok": False, "error": "另一个模式切换正在进行"}
            origin = self.mode
            self.request_count += 1
            self.error = None
            self.steps = []
            self.origin, self.target = origin, target
            self.started, self.finished = self.clock(), None
            if target == origin:
                self.phase = "READY"
                self._record("noop", mode=origin, reason=reason)
                self.finished = self.clock()
                return {"ok": True, "mode": self.mode, "noop": True}
            if self.backend.stop_latched():
                self.phase = "SWITCH_FAILED"
                self.error = {"step": "PRECHECK", "reason": "STOP_LATCHED",
                              "detail": "安全停止已锁存，普通模式切换不能解除它。"}
                self._record("failed", **self.error)
                self.finished = self.clock()
                return {"ok": False, **self.error}
            self.phase = "SWITCH_REQUESTED"
            self._record("requested", origin=origin, target=target, reason=reason,
                         generation=self.generation)
        try:
            self._quiesce(origin)
            self._settle()
            self._transfer(origin, target)
        except SwitchError as error:
            with self.lock:
                self.phase = "SWITCH_FAILED"
                self.error = {"step": error.step, "reason": error.reason,
                              "detail": error.detail}
                self._record("failed", **self.error)
                self.finished = self.clock()
            # A failed QUIESCING step may have paused/canceled the origin mode;
            # restoring the origin's authority must not leave it silently idle.
            if origin == "PATROL":
                try:
                    self.backend.ensure_patrol_paused("switch_failed")
                except Exception:      # reported via the switch record only
                    pass
            return {"ok": False, **self.error}
        with self.lock:
            self.mode = target
            self.generation += 1
            self.phase = "READY"
            self._record("ready", mode=target, generation=self.generation)
            self.finished = self.clock()
            return {"ok": True, "mode": target, "generation": self.generation}

    # -------------------------------------------------------------- phases --
    def _wait(self, label, predicate, timeout):
        end = self.clock() + timeout
        last = None
        while self.clock() < end:
            if self.backend.stop_latched():
                raise SwitchError(label, "STOP_LATCHED",
                                  "切换过程中触发安全停止，已中止切换。")
            try:
                ok, last = predicate()
            except Exception as error:      # reported, never hidden
                last = {"probe_error": f"{type(error).__name__}: {error}"}
                ok = False
            if ok:
                return last
            self._sleep_once()
        raise SwitchError(label, "TIMEOUT", last)

    def _operator_quiet(self):
        state = self.backend.operator_state()
        quiet = (state.get("owner") is None and state.get("active_uuid") is None
                 and state.get("restful") is True
                 and state.get("phase") in {"ready", "arrived", "review_required",
                                            "draft", "preview"})
        return bool(quiet), state

    def _motion_quiet(self):
        motion = self.backend.motion_state()
        quiet = (motion.get("ok") is not False and motion.get("owner") is None
                 and motion.get("restful") is True and motion.get("ready") is True)
        return bool(quiet), motion

    def _quiesce(self, origin):
        with self.lock:
            self.phase = "QUIESCING"
        self._record("quiescing", origin=origin)
        if origin == "PATROL":
            result = self.backend.pause_patrol("mode_switch")
            self._record("patrol_paused", result=result)
        elif origin == "TELEOP":
            result = self.backend.release_teleop("mode_switch")
            self._record("teleop_released", result=result)
        elif origin == "AI":
            result = self.backend.cancel_ai("mode_switch")
            self._record("ai_cancelled", result=result)

        def both_quiet():
            op_ok, op_state = self._operator_quiet()
            mo_ok, mo_state = self._motion_quiet()
            drained = self.backend.task_quiet(origin)
            return op_ok and mo_ok and drained, {"operator": op_state, "motion": mo_state,
                                                  "task_drained": drained}

        self._wait("QUIESCING", both_quiet, self.quiesce_timeout)

    def _settle(self):
        with self.lock:
            self.phase = "SETTLING"
        self._record("settling")
        samples = []

        def stationary():
            state = self.backend.operator_state()
            motion = self.backend.motion_state()
            velocity = state.get("velocity") or {}
            linear = velocity.get("linear", 0.0)
            angular = velocity.get("angular", 0.0)
            now = self.clock()
            zero = (_finite(linear) and _finite(angular)
                    and abs(linear) <= 1e-3 and abs(angular) <= 1e-3)
            quiet = (state.get("owner") is None and state.get("active_uuid") is None
                     and motion.get("owner") is None and state.get("restful") is True
                     and motion.get("restful") is True)
            if zero and quiet:
                samples.append(now)
            else:
                samples.clear()
            held = bool(samples) and now - samples[0] >= 0.6
            return held, {"velocity": velocity, "held_s": (now - samples[0]) if samples else 0.0,
                          "operator_restful": state.get("restful"),
                          "motion_restful": motion.get("restful")}

        proof = self._wait("SETTLING", stationary, self.settle_timeout)
        self._record("settled", held_s=proof.get("held_s"))

    def _transfer(self, origin, target):
        with self.lock:
            self.phase = "AUTHORITY_TRANSFER"
        if self.backend.stop_latched():
            raise SwitchError("AUTHORITY_TRANSFER", "STOP_LATCHED",
                              "安全停止已锁存，不授予新的模式权限。")
        ready, reason = self.backend.mode_ready(target)
        if not ready:
            raise SwitchError("AUTHORITY_TRANSFER", "MODE_NOT_READY", reason)
        if self.backend.set_mode(target, self.generation + 1, "switch") is False:
            raise SwitchError("AUTHORITY_TRANSFER", "STOP_LATCHED", "安全停止已请求，未授予新权限。")
        self._record("authority_transferred", mode=target, detail=reason)
        # The transferred mode never starts moving by itself:
        #   PATROL stays paused until an explicit resume click;
        #   TELEOP has no lease until an explicit claim;
        #   AI has no goal until preview+confirm.
        if target == "PATROL":
            self.backend.ensure_patrol_paused("await_resume")
        # STOP after the atomic grant still locks all motion; retain the new
        # mode in both backend and coordinator rather than claiming rollback.
