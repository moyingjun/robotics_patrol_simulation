"""C4 run supervisor: the frozen Phase A stack plus the three-mode services.

Inside the isolated namespace and the shared stack lock it starts, in order:
  frozen bringup (Gazebo + W2.57 scene + Nav2 + vision + arbiter + STOP)
  gt_stream, Phase A operator service (draft/preview/confirm, pause, stop)
  c2_watch (read-only command-chain recorder)
  patrol_worker (W2.60 MissionEngine with file-based pause/start, resume)
  the C4 HTTP workbench (loopback :8884) is started outside by run_c5.sh
and it tears everything down with the frozen graded STOP when control/finalize
appears or the time budget ends.

Nothing here is a second motion controller: the arbiter started by bringup is
replaced through StageRun's existing hook (map_arbiter.py -> c5_arbiter.py),
and patrol legs only use the frozen operator socket.
"""
import fcntl
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from time import monotonic

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[2]
PHASE_A = ARTIFACTS / "navigation_preview"
sys.path.insert(0, str(PHASE_A))

# StageRun's arbiter replacement, imported from the frozen candidate's runner.
_spec = None
import importlib.util
_spec = importlib.util.spec_from_file_location("phase_a_stage", PHASE_A / "stage_a_run.py")
phase_a = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(phase_a)

from shared import P2, atomic_json, read_json       # noqa: E402
from common import LOCK, current_status              # noqa: E402

C2_HOST = ARTIFACTS / "navigation_operator/host"
C3_HOST = ARTIFACTS / "station_observation"


class StageRun(phase_a.StageRun):
    def start(self, name, args, **kwargs):
        if name == "arbiter":
            args = list(args)
            args[-2] = HERE / "c5_arbiter.py"
            # phase_a.StageRun.start would overwrite args[-2] back to the frozen
            # map_arbiter.py, so go straight to the base launcher for this child.
            return phase_a.Acceptance.start(self, name, args, **kwargs)
        return super().start(name, args, **kwargs)

    def cleanup(self):
        # Let the run's own STOP proof stand; the frozen teardown follows it.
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
    atomic_json(run / "control/operator_gate_open.json", {"run_id": run.name, "case": "c4"})
    cycle.start("gt_stream", [sys.executable, "-B", P2 / "gt_stream.py", run / "gt.jsonl"],
                critical=True)
    cycle.wait(lambda: (run / "gt.jsonl").is_file(), 8, "Gazebo GT stream unavailable")
    cycle.start("operator", [sys.executable, "-B", PHASE_A / "operator_service.py", run],
                critical=True)
    cycle.start("watch", [sys.executable, "-B", C2_HOST / "c2_watch.py", run])
    cycle.wait(lambda: (run / "operator.sock").exists(), 60, "Phase A operator unavailable")
    cycle.start("preflight", [sys.executable, "-B", C2_HOST / "c2_probe.py", run])
    cycle.finish_one("preflight", 180)
    proof = read_json(run / "c2-preflight.json")
    if not proof.get("ok"):
        raise RuntimeError(f"C4 preflight failed: {proof.get('failed')}")
    cycle.record("preflight_ready", checks=proof.get("checks"), map=proof.get("map"),
                 motion=proof.get("motion"), stop_chain=proof.get("stop_chain"))
    cycle.start("patrol", [sys.executable, "-u", "-B", HERE / "patrol_worker.py", run])
    cycle.wait(lambda: (run / "control/patrol_worker_ready.json").is_file(), 180,
               "patrol worker did not become ready")
    cycle.record("patrol_worker_ready")
    if os.environ.get("C5_JOY_BRIDGE") == "1":
        # Optional USB path: joy driver plus the Codex bridge, both in this
        # namespace.  The bridge only publishes /operator/joy and
        # /operator/gamepad_intent; the arbiter remains the only motion owner.
        gamepad = HERE.parent / "vendor" / "gamepad"
        cycle.start("joy", ["ros2", "run", "joy", "game_controller_node", "--ros-args",
                            "-r", "__node:=c5_game_controller",
                            "-p", "device_id:=0", "-p", "deadzone:=0.0",
                            "-p", "autorepeat_rate:=30.0", "-p", "sticky_buttons:=false"])
        cycle.start("joy_bridge", [sys.executable, "-B", gamepad / "joy_bridge.py", run,
                                   "--device-id", "0"])
        cycle.record("joy_bridge_started", simulated=False)
    (dest / "live.path").write_text(str(run) + "\n")
    budget = float(os.environ.get("C5_ACCEPTANCE_S", "3600"))
    cycle.wait(lambda: (run / "control/finalize").is_file(), budget,
               "C4 acceptance time budget ended")


def main(run_id, dest):
    dest.mkdir(parents=True, exist_ok=False)
    if os.environ.get("W260_RUN_ID") != run_id or os.environ.get("GZ_PARTITION") != run_id:
        raise ValueError("use the private launcher")
    temporary = tempfile.mkdtemp(prefix="w213a-c4-")
    run = Path(temporary) / run_id
    for name in ("control", "logs", "vision", "ai"):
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
            private_before = subprocess.check_output(["ss", "-ltnH"], text=True).splitlines()
            survivors = cycle.cleanup()
            private_after = subprocess.check_output(["ss", "-ltnH"], text=True).splitlines()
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
        "run_id": run_id, "profile": "c4", "failure": failure, "stop_error": stop_error,
        "lock_released_and_reacquired": released,
        "remaining_token_pids": survivors, "private_listeners_after_count": len(private_after),
    })
    shutil.copytree(run, dest, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("operator.sock", "*.tmp", "motion-sock"))
    shutil.rmtree(temporary)
    return int(bool(failure or stop_error or survivors or not released))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))
