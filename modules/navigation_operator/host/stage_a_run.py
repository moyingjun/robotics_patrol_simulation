"""W2.67-15-S2-C2 stage: frozen Phase A supervisor plus read-only C2 additions.

Reused unmodified from modules/w2_67_13_phase_a:
  bringup, lifecycle, Nav2 launch adaptation, arbiter lease, operator service,
  physical STOP worker, cleanup.
Added here only:
  a command/state watch recorder (c2_watch.py) and an in-namespace preflight
  probe (c2_probe.py); the acceptance window is longer for real driving.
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
from time import monotonic

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[1]
PHASE_A = ARTIFACTS / "navigation_preview"
sys.path.insert(0, str(PHASE_A))

_spec = importlib.util.spec_from_file_location("phase_a_stage", PHASE_A / "stage_a_run.py")
phase_a = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(phase_a)

from shared import P2, atomic_json, read_json  # noqa: E402
from common import LOCK, current_status  # noqa: E402


class StageRun(phase_a.StageRun):
    def acceptance(self, dest):
        run = self.run
        atomic_json(run / "control/operator_gate_open.json",
                    {"run_id": run.name, "monotonic": monotonic(), "case": "c2"})
        self.start("gt_stream", [sys.executable, "-B", P2 / "gt_stream.py", run / "gt.jsonl"], critical=True)
        self.wait(lambda: (run / "gt.jsonl").is_file(), 5, "Gazebo GT stream unavailable")
        # Phase A operator service, deliberately without the test fixture.
        self.start("operator", [sys.executable, "-B", PHASE_A / "operator_service.py", run], critical=True)
        self.start("watch", [sys.executable, "-B", HERE / "c2_watch.py", run], critical=False)
        self.wait(lambda: (run / "operator.sock").exists(), 60, "workbench service unavailable")
        # Preflight runs inside the isolated namespace and writes only its own receipt.
        self.start("preflight", [sys.executable, "-B", HERE / "c2_probe.py", run], critical=False)
        self.finish_one("preflight", 150)
        proof = read_json(run / "c2-preflight.json")
        if not proof.get("ok"):
            raise RuntimeError(f"preflight did not pass: {proof.get('failed')}")
        (dest / "live.path").write_text(str(run) + "\n")
        self.record("c2_preflight_ready", checks=proof.get("checks"), map=proof.get("map"),
                    motion=proof.get("motion"), lifecycle=proof.get("lifecycle"),
                    stop_chain=proof.get("stop_chain"))
        self.wait(lambda: (run / "control/finalize").is_file(), 900, "acceptance time budget ended")


def main(run_id, dest):
    dest.mkdir(parents=True, exist_ok=False)
    if os.environ["W260_RUN_ID"] != run_id or os.environ["GZ_PARTITION"] != run_id:
        raise ValueError("use the private launcher")
    temporary = tempfile.mkdtemp(prefix="w213a-c2-")
    run = Path(temporary) / run_id
    for name in ("control", "logs", "vision"):
        (run / name).mkdir(parents=True)
    failure = stop_error = None
    startup_complete = False
    with LOCK.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        cycle = StageRun(run, "phase_a", None, lock)
        try:
            cycle.bringup()
            cycle.wait(lambda: current_status(run)["state"] == "STANDBY", 120,
                       "standby proof did not converge")
            atomic_json(run / "startup-proof.json", current_status(run))
            cycle.record("zero_target_standby")
            startup_complete = True
            cycle.acceptance(dest)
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
            cycle.record("private_listeners", before=private_before, after=private_after)
            cycle.log.close()
    with LOCK.open("rb") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            lock_reacquired = True
        except BlockingIOError:
            lock_reacquired = False
    atomic_json(run / "cleanup.json", {
        "run_id": run_id, "profile": "c2", "failure": failure, "stop_error": stop_error,
        "startup_complete": startup_complete, "lock_released_and_reacquired": lock_reacquired,
        "remaining_token_pids": survivors, "private_listeners_after": private_after,
    })
    shutil.copytree(run, dest, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("operator.sock", "*.tmp"))
    shutil.rmtree(temporary)
    return int(bool(failure or stop_error or survivors or private_after or not lock_reacquired))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))
