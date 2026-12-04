"""W2.67-16 motion arbiter: the C6 adapter plus manual point navigation in TELEOP.

Copied from modules/ros_telemetry/integration/host/c5_arbiter.py (itself a copy of
the frozen modules/navigation_preview/map_arbiter.py).  The frozen engine and
safety contract are untouched; only the adapter gate changes, and only to let
the operator service dispatch a Nav2 goal while the top-level mode is TELEOP
and no human driving lease is held.  The frozen MotionArbiter still enforces a
single owner, standstill hand-over and its own stop/lease timeouts.

Kept exactly as received:
  * one MotionArbiter / GuardedMotion instance (no second arbiter);
  * Phase A navigation admission: `nav_arm` needs a fresh confirmed plan
    (control/admission.json) whose uuid, run_id, plan_hash and age match;
  * the R3 STOP latch and the frozen teleop gateway semantics.

Added here (adapter only):
  * TELEOP claim/key/gamepad/release operations are accepted only while
    control/w2_mode.json says the workbench transferred authority to TELEOP;
  * browser gamepad claim + input ops that call the frozen TeleopGateway.
"""
import fcntl
import json
import os
from pathlib import Path
import runpy
import sys
from threading import Thread
from time import monotonic

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[2]
PHASE_A = ARTIFACTS / "navigation_preview"
sys.path.insert(0, str(PHASE_A))

from shared import atomic_json, read_json          # noqa: E402
from common import LOCK, file_hash, pinned_runtime, process_start  # noqa: E402

runtime, teleop_path = pinned_runtime()
sys.path.insert(0, str(ARTIFACTS / "workbench_runtime"))
import control_binding
from motion import Denied, Owner

# `control_binding.MotionIO` is replaced by MapIO below; keep the frozen base
# so the C6 trace wrappers forward to it instead of recursing into themselves.
_BASE_IO = control_binding.MotionIO

TELEOP_OPS = {"claim", "claim_browser_gamepad", "claim_gamepad", "gamepad", "keys", "release"}


def mode_gate(run):
    try:
        record = read_json(run / "control/w2_mode.json")
    except (OSError, ValueError):
        return "PATROL", 0
    if record.get("run_id") not in (None, run.name):
        return "PATROL", 0
    mode = record.get("mode")
    return (mode if mode in {"PATROL", "TELEOP", "AI"} else "PATROL"), int(record.get("generation") or 0)


class MapIO(control_binding.MotionIO):
    def __init__(self, node, run):
        self.meta = read_json(run / "run_meta.json")
        self.permit = None
        self.enabled = False
        atomic_json(run / "teleop-loaded.json", {"path": str(teleop_path),
                                                 "sha256": file_hash(teleop_path)})
        # C6 liveness fix: the frozen 30 Hz loop runs on its own thread instead
        # of the single-threaded executor.  C6 evidence (run
        # w267s2c6_20261130T080059_e147fb82 and the stack-only trace run) shows
        # the executor's C rcl_wait stalling ~0.8 s every ~32.5 s; a gap above
        # the frozen 0.5 s LIVE_TIMEOUT_S expires the Live frame and _expire()
        # brakes the NAV2 lease permanently (Nav2 "Failed to make progress").
        # Every gate (ready, stack lock, topology, stop latch, active goals,
        # input freshness) stays inside the same frozen tick; only the thread
        # that calls it changes.  The ROS timer keeps its deadline (so rcl_wait
        # still wakes every 33 ms) but its callback becomes a no-op.
        timers = []
        schedule = node.create_timer

        def capture_timer(period, callback, *args, **kwargs):
            timer = schedule(period, callback, *args, **kwargs)
            timers.append(timer)
            return timer

        node.create_timer = capture_timer
        super().__init__(node, run)
        for timer in timers:
            timer.callback = lambda: None
        Thread(target=self.watch_permission, daemon=True).start()
        self.ticker = Thread(target=self.tick_loop, name="arbiter-tick", daemon=True)
        self.ticker.start()
        self.evidence("tick_driver", timers_detached=len(timers), thread=True, period_s=1 / 30)
        if os.environ.get("C6_ARBITER_TRACE") == "1":
            self.trace_stalls()

    def tick_loop(self):
        # AsyncMotionIO.__init__ installs engine/teleop right after the frozen
        # __init__ returns, i.e. after this thread is started; wait for them.
        while not self.end.is_set() and getattr(self, "engine", None) is None:
            self.end.wait(.01)
        while not self.end.is_set():
            started = monotonic()
            try:
                self.tick()
            except Exception as error:      # keep the safety loop alive
                self.evidence("tick_error", error=f"{type(error).__name__}: {error}")
            self.end.wait(max(0.0, 1 / 30 - (monotonic() - started)))

    # C6 diagnosis only (C6_ARBITER_TRACE=1): samples the tick thread's stack
    # (safe inside pybind11 calls, unlike faulthandler, which crashed this
    # process), so a slow tick is attributed to a Python callback or to the
    # publisher C call instead of the executor's C wait.
    def trace_stalls(self):
        import sys
        main = self.ticker.ident
        publish = self.publisher.publish

        def timed_publish(message):
            started = monotonic()
            publish(message)
            elapsed = monotonic() - started
            if elapsed > .05:
                self.evidence("publish_slow", seconds=elapsed)

        self.publisher.publish = timed_publish

        def watch():
            last = None
            since = monotonic()
            reported = 0.0
            while not self.end.is_set():
                frame = sys._current_frames().get(main)
                stack = []
                while frame is not None and len(stack) < 8:
                    stack.append(f"{Path(frame.f_code.co_filename).name}:"
                                 f"{frame.f_lineno}:{frame.f_code.co_name}")
                    frame = frame.f_back
                key = tuple(stack)
                now = monotonic()
                if key != last:
                    last, since = key, now
                elif now - since > .3 and now - reported > 1.0:
                    self.evidence("tick_frame_stuck", seconds=now - since, stack=list(key))
                    reported = now
                self.end.wait(.05)

        Thread(target=watch, name="tick-frame-watch", daemon=True).start()

    def _timed(self, name, call, *args):
        started = monotonic()
        try:
            return call(*args)
        finally:
            elapsed = monotonic() - started
            if elapsed > .05:
                self.evidence("callback_slow", callback=name, seconds=elapsed)

    def on_nav(self, message):
        self._timed("on_nav", _BASE_IO.on_nav, self, message)

    def on_cmd(self, message):
        self._timed("on_cmd", _BASE_IO.on_cmd, self, message)

    def on_odom(self, message):
        self._timed("on_odom", _BASE_IO.on_odom, self, message)

    def on_status(self, name, message):
        self._timed("on_status", _BASE_IO.on_status, self, name, message)

    def on_joy(self, message):
        self._timed("on_joy", _BASE_IO.on_joy, self, message)

    def on_joy_intent(self, message):
        self._timed("on_joy_intent", _BASE_IO.on_joy_intent, self, message)

    def owns_stack_lock(self):
        try:
            pid = self.meta["pid"]
            if process_start(pid) != self.meta["supervisor_start"]:
                return False
            args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            # C6 reuses this adapter under its own supervisor name; the
            # ownership proof stays identical (same pid/start, same run, same
            # locked file descriptor), only the supervisor filename is added.
            if not any(arg.endswith(suffix) for arg in args for suffix in
                       (b"/stage_a_run.py", b"/c5_stage.py", b"/c6_stage.py",
                        b"/w267_16_stage.py", b"/w267_17_b_stage.py", b"/w267_16_arbiter.py")):
                return False
            if self.run.name.encode() not in args:
                return False
            held = Path(f"/proc/{pid}/fd/{self.meta['lock_fd']}").stat()
            if not os.path.samestat(held, LOCK.stat()):
                return False
            with LOCK.open("rb") as fd:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    return True
            return False
        except OSError:
            return False

    def watch_permission(self):
        while not self.end.is_set():
            try:
                permit = read_json(self.run / "route-permit.json")
                self.permit = permit if permit["run_id"] == self.run.name else None
            except (KeyError, OSError, ValueError):
                self.permit = None
            self.end.wait(.025)

    def tick(self):
        permit = self.permit
        valid = bool(self.nav and permit and permit["uuid"] == self.nav[0]
                     and permit["valid"] is True and 0 <= monotonic() - permit["monotonic"] <= .26)
        if valid != self.enabled:
            self.enabled = valid
            self.event("phase_a_path_permission", enabled=valid,
                       uuid=self.nav[0] if self.nav else None,
                       path_hash=permit.get("path_hash") if permit else None)
        if not valid:
            self.nav_at = 0
        super().tick()

    # ------------------------------------------------------------ commands --
    def own_gamepad(self, data):
        lease = self.lease
        if not lease or lease.token != data.get("token") or lease.owner is not Owner.TELEOP:
            raise Denied("inactive TELEOP token")
        if not lease.client.startswith("browser_gamepad/"):
            raise Denied("gamepad does not own this lease")
        buttons = data.get("buttons")
        if not isinstance(buttons, list) or any(not isinstance(name, str) for name in buttons):
            raise Denied("invalid gamepad buttons")
        if data.get("seq") is None:
            raise Denied("missing gamepad sequence")
        result = self.teleop.gamepad(lease, data["seq"], data.get("forward", 0.0),
                                     data.get("left", 0.0), set(buttons),
                                     low=data.get("low") is True,
                                     connected=data.get("connected") is True,
                                     focused=data.get("focused") is True)
        self.joy_seq = 0
        return {"ok": True, "twist": list(result) if isinstance(result, tuple) else None}

    def command(self, data):
        op = data.get("op")
        if op == "state":
            with self.guard:
                mode, generation = mode_gate(self.run)
                return {**super().command(data), "topology_verified": self.topology.verified(),
                        "lease_handle_present": self.lease is not None,
                        "armed_action": self.nav is not None,
                        "mode_gate": mode, "mode_generation": generation,
                        "lease_client": self.lease.client if self.lease else None}
        if op in TELEOP_OPS:
            mode, generation = mode_gate(self.run)
            if mode != "TELEOP":
                raise Denied(f"当前模式 {mode} 未授予人工驾驶权限")
            if op == "gamepad":
                return self.own_gamepad(data)
            if op == "claim_browser_gamepad":
                if data.get("run_id") != self.run.name or (self.run / "control/stop_state.json").exists():
                    raise Denied("run mismatch or STOP latched")
                client = data.get("client")
                if not isinstance(client, str) or not client:
                    raise Denied("invalid teleop client")
                self.lease = self.teleop.claim(self.run_key, "browser_gamepad", client)
                self.event("teleop_claim", source="browser_gamepad")
                return {"ok": True, "token": self.lease.token}
            return super().command(data)
        if op != "nav_arm":
            raise Denied("phase A does not enable this motion endpoint")
        mode, generation = mode_gate(self.run)
        if mode == "TELEOP":
            # W2.67-16: map point navigation runs inside the TELEOP page, but it
            # is still Nav2 control, not a fourth top-level mode.  Admit nav_arm
            # only when no TELEOP driving lease exists; the frozen engine then
            # performs its own single-owner / standstill checks.
            with self.guard:
                lease = self.lease
            if lease is not None and lease.owner is Owner.TELEOP:
                raise Denied("人工驾驶租约仍持有，不能同时执行导航")
        approved = read_json(self.run / "control/admission.json")
        if (data["uuid"] != approved["uuid"] or data["run_id"] != approved["run_id"]
                or not approved.get("plan_hash") or not 0 <= monotonic() - approved["monotonic"] <= .5):
            raise Denied("navigation requires a current confirmed plan")
        return super().command(data)


control_binding.MotionIO = MapIO
sys.modules["arbiter"] = control_binding
sys.path.insert(0, str(ARTIFACTS / "mission_ui"))
runpy.run_path(str(ARTIFACTS / "mission_ui/arbiter11.py"), run_name="__main__")
