"""Reuse Phase 1 bringup and perform run-scoped physical teardown."""
import fcntl
from pathlib import Path
import re
import shutil
import signal
import sys
import tempfile

import yaml
from shared import HERE, P2, atomic_json, read_json
from common import LOCK, current_status, file_hash
from standby import Acceptance, request_stop, scoped_processes


class StageRun(Acceptance):
    def start(self, name, args, **kwargs):
        args = list(args)
        if name == "observer":
            args[2] = P2/"record_keyboard.py"
        elif name == "arbiter":
            args[-2] = HERE/"map_arbiter.py"
        elif name == "nav2":
            params = self.run/"derived/nav2_closeout.yaml"
            launch = self.run/"derived/navigation_closeout.launch.py"
            planner = r"(executable='planner_server',(?:(?!\bNode\().)*?remappings=remappings),"
            adapted, edits = re.subn(planner, r"\1 + [('plan', '/w213a/executed_plan')],",
                                     launch.read_text(), flags=re.S)
            if edits != 1:
                raise RuntimeError("cannot isolate the installed Nav2 planner topic")
            launch.write_text(adapted)
            nav = yaml.safe_load(params.read_text())
            nav["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False
            nav["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] = .09
            nav["controller_server"]["ros__parameters"]["general_goal_checker"]["yaw_goal_tolerance"] = .10
            params.write_text(yaml.safe_dump(nav, sort_keys=False))
            inputs = read_json(self.run/"inputs.json")
            inputs["nav"]["sha256"] = file_hash(params)
            inputs["navigation_launch"] = {"path": str(launch), "sha256": file_hash(launch)}
            atomic_json(self.run/"inputs.json", inputs)
        return super().start(name, args, **kwargs)

    def stop_stack(self):
        request_id, first = request_stop(self.run, self.meta)
        self.record("stop_requested", request_id=request_id, first_request=first)
        receipt = self.run/"control/cancel_result.json"
        self.stop_result = self.wait(lambda: read_json(receipt) if receipt.is_file() else None,
                                     28, "R3 physical STOP proof missing", check_children=False)
        self.record("stop_result", phase=self.stop_result["phase"], active=self.stop_result.get("active_before"),
                    joint_window_s=self.stop_result.get("joint_window_s"))
        if not self.stop_result.get("ok"):
            raise RuntimeError("R3 physical STOP did not pass")


def main(run_id, dest, fixture):
    dest.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="w213a-", delete=False) as tmp:
        run = Path(tmp)/run_id
        for child in ("control","vision","logs"):
            (run/child).mkdir(parents=True)
        error = None
        with LOCK.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cycle = StageRun(run, "phase_a", None, lock)
            try:
                cycle.bringup()
                cycle.wait(lambda: current_status(run)["state"]=="STANDBY", 120, "standby proof did not converge")
                atomic_json(run/"startup-proof.json", current_status(run))
                cycle.record("zero_target_standby")
                if fixture:
                    (run/"test-fixture").touch()
                cycle.start("gt_stream",[sys.executable,"-B",P2/"gt_stream.py",run/"gt.jsonl"],critical=True)
                cycle.start("operator",[sys.executable,"-B",HERE/"operator_service.py",run],critical=True)
                cycle.wait(lambda: (run/"operator.sock").exists(),25,"workbench service unavailable")
                (dest/"live.path").write_text(str(run)+"\n")
                cycle.record("operator_ready", sandbox_fixture=fixture)
                cycle.wait(lambda: (run/"control/finalize").is_file(),600,"acceptance time budget ended")
            except (Exception, KeyboardInterrupt) as exc:
                error = f"{type(exc).__name__}: {exc}"
                cycle.record("runtime_error", error=error)
            finally:
                try:
                    if (run/"control/stop_worker_ready.json").is_file():
                        cycle.stop_stack()
                except Exception as exc:
                    error = f"{error or ''} {exc}".strip()
                    cycle.record("physical_stop_unconfirmed",error=str(exc))
                survivors = cycle.cleanup()
                cycle.log.close()
        try:
            with LOCK.open("rb") as probe:
                fcntl.flock(probe,fcntl.LOCK_EX|fcntl.LOCK_NB)
                released=True
        except BlockingIOError:
            released=False
        atomic_json(run/"cleanup.json", {"lock_released":released,
                    "remaining_token_pids":list(scoped_processes(run_id)), "error":error})
        try:
            shutil.copytree(run,dest,dirs_exist_ok=True,ignore=shutil.ignore_patterns("operator.sock","*.tmp"))
        except OSError:
            print(f"Evidence remains at {run}",flush=True)
            raise
        shutil.rmtree(tmp)
    return int(bool(error or survivors or not released))


if __name__ == "__main__":
    signal.signal(signal.SIGTERM,lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1],Path(sys.argv[2]),sys.argv[3]=="fixture"))
