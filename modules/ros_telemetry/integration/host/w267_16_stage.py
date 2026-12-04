"""W2.67-16 run supervisor: the C6 stack with the W2.67-16 arbiter adapter.

The C5/C6 architecture is kept verbatim (frozen bringup, operator socket,
patrol worker, graded STOP).  The only replaced child is the motion arbiter,
which now admits Nav2 point goals in TELEOP while no human lease exists.
The two read-only C6 children are unchanged:

  c6_codex_bridge.py   imports the Codex TelemetryCollector (the only ROS
                       subscriber), verifies its SHA256 manifest, and writes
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
from time import monotonic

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


class StageRun(phase_a.StageRun):
    def start(self, name, args, **kwargs):
        if name == "arbiter":
            args = list(args)
            args[-2] = HERE / "w267_16_arbiter.py"
            return phase_a.Acceptance.start(self, name, args, **kwargs)
        return super().start(name, args, **kwargs)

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
    atomic_json(run / "control/operator_gate_open.json", {"run_id": run.name, "case": "w267-16"})
    cycle.start("gt_stream", [sys.executable, "-B", P2 / "gt_stream.py", run / "gt.jsonl"],
                critical=True)
    cycle.wait(lambda: (run / "gt.jsonl").is_file(), 8, "Gazebo GT stream unavailable")
    cycle.start("operator", [sys.executable, "-B", PHASE_A / "operator_service.py", run],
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
                 collector="workstreams/ros_telemetry/telemetry_collector.py",
                 provisional=False)
    obstacle_log = (cycle.run / "logs/obstacle_agent.stdout").open("ab")
    obstacle = subprocess.Popen(
        [sys.executable, "-u", "-B", str(HERE / "c6_obstacle_agent.py"), str(run)],
        stdout=obstacle_log, stderr=subprocess.STDOUT, start_new_session=True)
    cycle.children["obstacle"] = obstacle
    cycle.record("obstacle_agent_started", pid=obstacle.pid)
    cycle.finish_one("preflight", 180)
    proof = read_json(run / "c2-preflight.json")
    if not proof.get("ok"):
        raise RuntimeError(f"C6 preflight failed: {proof.get('failed')}")
    cycle.record("preflight_ready", checks=proof.get("checks"), map=proof.get("map"),
                 motion=proof.get("motion"), stop_chain=proof.get("stop_chain"))
    cycle.wait(lambda: (run / "telemetry/latest.json").is_file(), 120,
               "telemetry collector produced no latest.json")
    try:
        latest_sequence = read_json(run / "telemetry/latest.json").get("sequence")
    except (OSError, ValueError):
        latest_sequence = None
    cycle.record("telemetry_first_snapshot", latest=latest_sequence)
    cycle.start("patrol", [sys.executable, "-u", "-B", HERE / "patrol_worker.py", run])
    cycle.wait(lambda: (run / "control/patrol_worker_ready.json").is_file(), 180,
               "patrol worker did not become ready")
    cycle.record("patrol_worker_ready")
    if os.environ.get("W26716_JOY_BRIDGE") == "1":
        gamepad = HERE.parent / "vendor" / "gamepad"
        cycle.start("joy", ["ros2", "run", "joy", "game_controller_node", "--ros-args",
                            "-r", "__node:=c5_game_controller",
                            "-p", "device_id:=0", "-p", "deadzone:=0.0",
                            "-p", "autorepeat_rate:=30.0", "-p", "sticky_buttons:=false"])
        cycle.start("joy_bridge", [sys.executable, "-B", gamepad / "joy_bridge.py", run,
                                   "--device-id", "0"])
        cycle.record("joy_bridge_started", simulated=False)
    (dest / "live.path").write_text(str(run) + "\n")
    budget = float(os.environ.get("W26716_ACCEPTANCE_S", "3600"))
    cycle.wait(lambda: (run / "control/finalize").is_file(), budget,
               "W2.67-16 acceptance time budget ended")


def main(run_id, dest):
    dest.mkdir(parents=True, exist_ok=False)
    if os.environ.get("W260_RUN_ID") != run_id or os.environ.get("GZ_PARTITION") != run_id:
        raise ValueError("use the private launcher")
    temporary = tempfile.mkdtemp(prefix="w213a-w26716-")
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
        "run_id": run_id, "profile": "w267-16", "failure": failure, "stop_error": stop_error,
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
