"""W2.67-17-B run supervisor: the C6 stack with the W2.67-17-B arbiter adapter.

The C5/C6 architecture is kept verbatim (frozen bringup, operator socket,
patrol worker, graded STOP).  The only replaced child is the motion arbiter,
which now admits Nav2 point goals in TELEOP while no human lease exists.
The two read-only C6 children are unchanged:

  c6_codex_bridge.py   imports the accepted W2.67-16 Codex TelemetryCollector
                       in place (never copied) as the only ROS subscriber,
                       verifies its SHA256 manifest, and writes
                       atomic layer JSON into <run>/telemetry/ after transforming
                       scan/path/MPPI/costmap samples through the collector's
                       own /tf and /tf_static events at each message stamp.
                       The collector exposes no publisher, service or action.
  c6_obstacle_agent.py spawns/removes the W2.59 demo obstacle on request from
                       the host workbench (runtime only, World files untouched)

Neither process can command motion: the collector is read-only, and the
obstacle agent only speaks to Gazebo's create/remove/set_pose services.
"""
import fcntl
import importlib.util
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from time import monotonic, sleep

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[2]
PHASE_A = ARTIFACTS / "navigation_preview"
sys.path.insert(0, str(PHASE_A))

_spec = importlib.util.spec_from_file_location("phase_a_stage", PHASE_A / "stage_a_run.py")
phase_a = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(phase_a)

from shared import P2, atomic_json, read_json       # noqa: E402
from common import LOCK, current_status              # noqa: E402

C2_HOST = ARTIFACTS / "navigation_operator/host"

TELEMETRY_SCHEMA = "w26715.c6.telemetry.1"
TELEMETRY_SNAPSHOT_TIMEOUT_S = 120.0


def telemetry_snapshot_ready(run):
    """True only for a complete LIVE snapshot of this run, not an empty file."""
    run = Path(run)
    try:
        document = read_json(run / "telemetry/latest.json")
    except (OSError, ValueError):
        return False
    return (isinstance(document, dict)
            and document.get("schema") == TELEMETRY_SCHEMA
            and document.get("run_id") == run.name
            and document.get("source") == "LIVE"
            and isinstance(document.get("collector"), dict)
            and type(document.get("sequence")) is int
            and document["sequence"] >= 1)


def telemetry_error_tail(run, limit=2000):
    """Small read-only excerpt of the bridge log or its own error document."""
    run = Path(run)
    chunks = []
    for path in (run / "logs/telemetry.stdout", run / "telemetry/bridge_error.json"):
        try:
            data = path.read_bytes()[-limit:]
        except OSError:
            continue
        text = data.decode("utf-8", "replace").strip()
        if text:
            chunks.append(f"{path.name}: {text}")
    return " | ".join(chunks)


def wait_for_telemetry_snapshot(cycle, name="telemetry",
                                timeout=TELEMETRY_SNAPSHOT_TIMEOUT_S,
                                poll_interval=0.1):
    """Wait for the first real snapshot, failing fast if the bridge exits.

    The readiness gate still requires a complete latest.json (schema, run_id,
    LIVE source, collector health and a positive sequence).  An exited child
    raises immediately instead of burning the full 120 s budget; the exception
    propagates to the existing acceptance error path and its graded cleanup.
    """
    child = cycle.children.get(name)
    if child is None:
        raise RuntimeError("telemetry bridge was not started")
    deadline = monotonic() + timeout
    while True:
        if telemetry_snapshot_ready(cycle.run):
            return
        code = child.poll()
        if code is not None:
            detail = telemetry_error_tail(cycle.run)
            suffix = f": {detail}" if detail else ""
            raise RuntimeError(
                "telemetry bridge exited before the first snapshot "
                f"(exit={code}){suffix}")
        if monotonic() >= deadline:
            raise RuntimeError(
                "telemetry collector produced no latest.json snapshot within "
                f"{timeout:.0f}s")
        sleep(poll_interval)


class StageRun(phase_a.StageRun):
    def start(self, name, args, **kwargs):
        if name in {"arbiter", "observer", "stop_worker"}:
            scripts = {"arbiter": "w267_16_arbiter.py", "observer": "b_motion_observer.py",
                       "stop_worker": "b_stop_worker.py"}
            args = list(args)
            args[-2] = HERE / scripts[name]
            return phase_a.Acceptance.start(self, name, args, **kwargs)
        child = super().start(name, args, **kwargs)
        if name == "gazebo":
            # Start before standby needs GT, and keep the same collector alive through STOP.
            super().start("gt_stream", [sys.executable, "-B", P2 / "gt_stream.py",
                                        self.run / "gt.jsonl"], critical=True)
        return child

    def check_children(self):
        if "obstacle" in self.critical:
            code = self.children["obstacle"].poll()
            if code is not None:
                expected = code == 0 and (self.run / "control/finalize").is_file()
                self.record("obstacle_agent_exit", code=code, expected=expected)
                if expected:
                    self.critical.remove("obstacle")
        return super().check_children()

    def cleanup(self):
        self.record("teardown_start", physical_proof=self.stop_result is not None
                    and self.stop_result.get("phase") == "STOPPED_SETTLED")
        for sig, budget in ((signal.SIGINT, 12.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            remaining = list(phase_a.scoped_processes(self.run.name))
            if not remaining:
                break
            for pid in remaining:
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            end = monotonic() + budget
            while monotonic() < end:
                for child in self.children.values():
                    child.poll()
                if not list(phase_a.scoped_processes(self.run.name)):
                    break
                from time import sleep
                sleep(0.15)
            self.record("teardown_signal", signal=sig.name, pids=len(remaining))
        survivors = list(phase_a.scoped_processes(self.run.name))
        self.record("teardown_complete", survivor_pid_count=len(survivors))
        return survivors


def acceptance(cycle, dest):
    run = cycle.run
    atomic_json(run / "control/operator_gate_open.json", {"run_id": run.name, "case": "w267-17-b"})
    cycle.start("operator", [sys.executable, "-B", HERE / "task_operator.py", run],
                critical=True)
    cycle.start("watch", [sys.executable, "-B", C2_HOST / "c2_watch.py", run])
    cycle.wait(lambda: (run / "operator.sock").exists(), 60, "Phase A operator unavailable")
    cycle.start("preflight", [sys.executable, "-B", C2_HOST / "c2_probe.py", run])
    # C6 read-only telemetry: started before preflight so the first plan and
    # the first /scan are already recorded when the page opens.
    collector_log = (cycle.run / "logs/telemetry.stdout").open("ab")
    collector = subprocess.Popen(
        [sys.executable, "-u", "-B", str(HERE / "c6_codex_bridge.py"), str(run)],
        stdout=collector_log, stderr=subprocess.STDOUT, start_new_session=True)
    cycle.children["telemetry"] = collector
    cycle.record("telemetry_bridge_started", pid=collector.pid,
                 collector="ros_telemetry/workstreams/ros_telemetry/telemetry_collector.py",
                 provisional=False)
    # This isolated stack-only candidate does not start the obstacle agent.
    cycle.finish_one("preflight", 180)
    proof = read_json(run / "c2-preflight.json")
    if not proof.get("ok"):
        raise RuntimeError(f"C6 preflight failed: {proof.get('failed')}")
    cycle.record("preflight_ready", checks=proof.get("checks"), map=proof.get("map"),
                 motion=proof.get("motion"), stop_chain=proof.get("stop_chain"))
    wait_for_telemetry_snapshot(cycle)
    latest_sequence = read_json(run / "telemetry/latest.json").get("sequence")
    cycle.record("telemetry_first_snapshot", latest=latest_sequence)
    cycle.start("patrol", [sys.executable, "-u", "-B", HERE / "patrol_worker.py", run])
    cycle.wait(lambda: (run / "control/patrol_worker_ready.json").is_file(), 180,
               "patrol worker did not become ready")
    cycle.record("patrol_worker_ready")
    if os.environ.get("W26717B_JOY_BRIDGE") == "1":
        gamepad = HERE.parent / "vendor" / "gamepad"
        cycle.start("joy", ["ros2", "run", "joy", "game_controller_node", "--ros-args",
                            "-r", "__node:=c5_game_controller",
                            "-p", "device_id:=0", "-p", "deadzone:=0.0",
                            "-p", "autorepeat_rate:=30.0", "-p", "sticky_buttons:=false"])
        cycle.start("joy_bridge", [sys.executable, "-B", gamepad / "joy_bridge.py", run,
                                   "--device-id", "0"])
        cycle.record("joy_bridge_started", simulated=False)
    (dest / "live.path").write_text(str(run) + "\n")
    budget = float(os.environ.get("W26717B_ACCEPTANCE_S", "3600"))
    cycle.wait(lambda: (run / "control/finalize").is_file(), budget,
               "W2.67-17-B acceptance time budget ended")


def main(run_id, dest):
    dest.mkdir(parents=True, exist_ok=False)
    if os.environ.get("W260_RUN_ID") != run_id or os.environ.get("GZ_PARTITION") != run_id:
        raise ValueError("use the private launcher")
    temporary = tempfile.mkdtemp(prefix="w213a-w26717b-")
    run = Path(temporary) / run_id
    for name in ("control", "logs", "vision", "ai", "telemetry"):
        (run / name).mkdir(parents=True)
    failure = stop_error = None
    with LOCK.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        cycle = StageRun(run, "phase_a", None, lock)
        try:
            cycle.bringup()
            cycle.wait(lambda: current_status(run)["state"] == "STANDBY", 150,
                       "standby proof did not converge")
            atomic_json(run / "startup-proof.json", current_status(run))
            cycle.record("zero_target_standby")
            atomic_json(run / "control/w2_mode.json",
                        {"mode": "PATROL", "generation": 0, "why": "boot",
                         "run_id": run.name, "written_at": monotonic()})
            acceptance(cycle, dest)
        except (Exception, KeyboardInterrupt) as error:
            failure = f"{type(error).__name__}: {error}"
            cycle.record("runtime_error", error=failure)
        finally:
            try:
                if (run / "control/stop_worker_ready.json").is_file():
                    cycle.stop_stack()
            except (Exception, KeyboardInterrupt) as error:
                stop_error = f"{type(error).__name__}: {error}"
                cycle.record("physical_stop_unconfirmed", error=stop_error)
            try:
                private_before = subprocess.check_output(["ss", "-ltnH"], text=True).splitlines()
            except (OSError, subprocess.SubprocessError) as error:
                private_before = []
                failure = failure or f"listener inspection failed: {error}"
            survivors = cycle.cleanup()
            try:
                private_after = subprocess.check_output(["ss", "-ltnH"], text=True).splitlines()
            except (OSError, subprocess.SubprocessError) as error:
                private_after = []
                failure = failure or f"listener inspection failed: {error}"
            cycle.record("private_listeners", before_count=len(private_before),
                         after_count=len(private_after))
            cycle.log.close()
    with LOCK.open("rb") as probe:
        try:
            fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            released = True
        except BlockingIOError:
            released = False
    atomic_json(run / "cleanup.json", {
        "run_id": run_id, "profile": "w267-17-b", "failure": failure, "stop_error": stop_error,
        "lock_released_and_reacquired": released,
        "remaining_token_pids": survivors, "private_listeners_after_count": len(private_after),
    })
    def skip_runtime_and_frames(directory, names):
        ignored = shutil.ignore_patterns("operator.sock", "*.tmp", "motion-sock")(directory, names)
        if Path(directory) == run / "vision":
            ignored.add("frames")
        return ignored

    shutil.copytree(run, dest, dirs_exist_ok=True, ignore=skip_runtime_and_frames)
    # One archive avoids thousands of cross-filesystem writes on a Windows mount.
    # Keep task photos under patrol/raw for the existing collector.
    frames = run / "vision/frames"
    if frames.is_dir():
        target = dest / "vision/frames"
        temporary_archive = shutil.make_archive(str(target) + ".partial", "tar", frames.parent, frames.name)
        Path(temporary_archive).replace(target.with_suffix(".tar"))
    shutil.rmtree(temporary)
    return int(bool(failure or stop_error or survivors or not released))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))
