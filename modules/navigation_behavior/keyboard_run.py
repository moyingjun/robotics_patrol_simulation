"""Operate the P1 stack with a run-scoped P2 keyboard adapter."""
import fcntl
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile
from time import monotonic

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "simulation_standby"))
from common import LOCK, atomic_json, current_status
from standby import Acceptance, scoped_processes


class KeyboardRun(Acceptance):
    def start(self, name, args, **kwargs):
        args = list(args)
        if name == "observer":
            args[2] = HERE / "record_keyboard.py"
        elif name == "arbiter":
            args[-2] = HERE / "keyboard_motion.py"
        return super().start(name, args, **kwargs)


def main(run_id, dest):
    dest.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="w212p2-keyboard-", delete=False) as temp:
        run = Path(temp) / run_id
        for sub in ("logs", "control", "vision"):
            (run / sub).mkdir(parents=True)
        error = None
        with LOCK.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cycle = KeyboardRun(run, "keyboard", None, lock)
            try:
                cycle.bringup()
                cycle.start("gt_stream", [sys.executable, "-B", HERE / "gt_stream.py", run / "gt.jsonl"],
                            critical=True)
                cycle.wait(lambda: current_status(run)["state"] == "STANDBY", 100, "startup proof missing")
                (dest / "live.path").write_text(str(run) + "\n", encoding="utf-8")
                cycle.record("keyboard_acceptance_ready", runtime=str(run))
                cycle.wait(lambda: (run / "control/browser-stop").exists(), 260, "browser did not finish")
                cycle.stop()
            except (Exception, KeyboardInterrupt) as exc:
                error = f"{type(exc).__name__}: {exc}"
                cycle.record("acceptance_error", error=error)
                if cycle.stop_result is None and (run / "control/stop_worker_ready.json").exists():
                    try:
                        cycle.stop()
                    except Exception as stop_error:
                        cycle.record("fallback_stop_unconfirmed", error=str(stop_error))
            finally:
                survivors = cycle.cleanup()
                cycle.log.close()
        try:
            with LOCK.open("rb") as probe:
                fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
                released = True
        except BlockingIOError:
            released = False
        atomic_json(run / "cleanup.json", {"lock_released": released,
                    "remaining_token_pids": list(scoped_processes(run_id)), "error": error})
        try:
            shutil.copytree(run, dest, dirs_exist_ok=True)
        except OSError:
            print(f"Archive failed; files remain at {run}", flush=True)
            raise
        shutil.rmtree(Path(temp))
    return int(bool(error or survivors or not released))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))
