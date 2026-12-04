"""Run the frozen Phase A supervisor with C2 readiness and C3 observation."""
import fcntl
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
C2_HOST = HERE.parent / "navigation_operator/host"
sys.path.insert(0, str(C2_HOST))
from stage_a_run import StageRun, PHASE_A, P2, LOCK, atomic_json, current_status, read_json


def acceptance(cycle, dest, mode):
    run = cycle.run
    atomic_json(run / "control/operator_gate_open.json", {"run_id": run.name, "case": "c3"})
    cycle.start("gt_stream", [sys.executable, "-B", P2 / "gt_stream.py", run / "gt.jsonl"], critical=True)
    cycle.wait(lambda: (run / "gt.jsonl").is_file(), 8, "Gazebo GT stream unavailable")
    cycle.start("operator", [sys.executable, "-B", PHASE_A / "operator_service.py", run], critical=True)
    cycle.start("watch", [sys.executable, "-B", C2_HOST / "c2_watch.py", run])
    cycle.wait(lambda: (run / "operator.sock").exists(), 60, "Phase A operator unavailable")
    cycle.start("preflight", [sys.executable, "-B", C2_HOST / "c2_probe.py", run])
    cycle.finish_one("preflight", 150)
    proof = read_json(run / "c2-preflight.json")
    if not proof.get("ok"):
        raise RuntimeError(f"C2 preflight failed: {proof.get('failed')}")
    cycle.record("preflight_ready", checks=proof["checks"])
    feed = HERE / "live_feed.py"
    if feed.is_file():
        cycle.start("live_feed", [sys.executable, "-B", feed, run, dest])
    cycle.start("mission", [sys.executable, "-u", "-B", HERE / "mission.py", run, dest, mode])
    cycle.record("mission_started", mode=mode)
    cycle.wait(lambda: cycle.children["mission"].poll() is not None, 900, "C3 mission time budget ended")
    cycle.finish_one("mission", 1)


def listeners():
    return subprocess.check_output(["ss", "-ltnH"], text=True).splitlines()


def execute(mode, dest):
    if any(os.environ.get(key) != dest.name for key in ("W260_RUN_ID", "W260_RUN_TOKEN", "GZ_PARTITION")):
        raise RuntimeError("use run_c3.sh")
    failure = stop_error = None
    with LOCK.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        temporary = Path(tempfile.mkdtemp(prefix="w213a-c3-"))
        run = temporary / dest.name
        for child in ("control", "logs", "vision", "navfn-receipts"):
            (run / child).mkdir(parents=True)
        (run / "navfn-receipts").chmod(0o700)
        os.environ["W26715_NAVFN_RECEIPTS"] = str(run / "navfn-receipts")
        cycle = StageRun(run, "phase_a", None, lock)
        try:
            cycle.bringup()
            cycle.wait(lambda: current_status(run)["state"] == "STANDBY", 120, "standby proof unavailable")
            atomic_json(run / "startup-proof.json", current_status(run))
            acceptance(cycle, dest, mode)
        except (Exception, KeyboardInterrupt) as error:
            failure = f"{type(error).__name__}: {error}"
            cycle.record("runtime_error", error=failure)
        finally:
            if (run / "control/stop_worker_ready.json").is_file():
                try:
                    cycle.stop_stack()
                except (Exception, KeyboardInterrupt) as error:
                    stop_error = f"{type(error).__name__}: {error}"
                    cycle.record("physical_stop_unconfirmed", error=stop_error)
            else:
                stop_error = "Physical STOP worker was unavailable"
            survivors = cycle.cleanup()
            remaining = listeners()
            cycle.log.close()
    with LOCK.open("rb") as probe:
        try:
            fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            released = True
        except BlockingIOError:
            released = False
    cleanup = {"run_id": run.name, "mode": mode, "failure": failure, "stop_error": stop_error,
               "remaining_token_pids": survivors, "private_listeners_after": remaining,
               "lock_released_and_reacquired": released}
    try:
        shutil.copytree(run, dest, dirs_exist_ok=True,
                        ignore=shutil.ignore_patterns("operator.sock", "*.sock", "*.tmp"))
    except OSError:
        print(f"Uncopied run evidence remains at {run}", flush=True)
        raise
    atomic_json(dest / "cleanup.json", cleanup)
    shutil.rmtree(temporary)
    print(cleanup, flush=True)
    return int(bool(failure or stop_error or survivors or remaining or not released))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    assert sys.argv[1] == Path(sys.argv[3]).name
    raise SystemExit(execute(sys.argv[2], Path(sys.argv[3])))
