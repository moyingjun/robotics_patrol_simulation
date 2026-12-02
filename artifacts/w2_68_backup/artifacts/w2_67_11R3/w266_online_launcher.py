"""Start an isolated online-SLAM run under the same R3 STOP and R1 arbiter."""
from dataclasses import replace
import json
from pathlib import Path
import runpy
from shutil import copyfile
import sys
from time import sleep

from runtime12 import HERE, R1, runtime10

closeout = runtime10.CLOSEOUT
overlay = runpy.run_path(str(closeout / "w266_online_launcher.py"))
launcher = overlay["launcher"]
RunLock = overlay["RunLock"]
BaseRunner = overlay["BaseRunner"]


class Runner(overlay["Runner"]):
    def run(self, step):
        status=super().run(step)
        if step.name!="gate_map":
            return status
        report=self.plan.run_dir/"gate_map.json"
        for attempt in (1,2):
            if status!=8 or not report.is_file():
                break
            gate=json.loads(report.read_text(encoding="utf-8"))
            reasons=set(gate.get("failed",[]))
            layers={x["id"]:x["detail"] for x in gate.get("layers",[])}
            unknown_only=("G7" not in reasons or
                          "count_publishers('/map')=1, publishers=['/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_'], forbidden=[]"
                          in layers.get("G7",""))
            if (not reasons or not reasons<={"G7","G8"} or not unknown_only
                    or gate.get("auto_goals_sent") is not False or gate.get("run_id")!=self.plan.run_dir.name):
                break
            copyfile(report,self.plan.run_dir/f"gate_map-attempt-{attempt}.json")
            log=self.plan.run_dir/"logs/gate_map.log"
            if log.is_file():
                copyfile(log,log.with_name(f"gate_map-attempt-{attempt}.log"))
            sleep(.8)
            status=BaseRunner.run(self,step)
        return status

    def spawn(self, step):
        if step.name == "map_gateway":
            import os
            cpus = os.environ["W11_CONTROL_CPUS"]
            for name, path, log in (("motion_arbiter", R1 / "arbiter11.py", "motion_arbiter.log"),
                                    ("stop_worker", closeout / "stop_worker.py", "stop_worker.log")):
                process = replace(step, name=name,
                                  argv=["taskset", "-c", cpus, sys.executable, "-B", str(path), str(self.plan.run_dir)],
                                  log_name=log)
                BaseRunner.spawn(self, process)
        return BaseRunner.spawn(self, step)


if __name__ == "__main__":
    rid = sys.argv[1]
    run = HERE / "exploration" / rid
    p = launcher.build_plan(rid, workspace=runtime10.PROJECT, artifact_root=overlay["R2"], run_dir=run)
    launcher.SubprocessRunner, launcher.RunLock = Runner, RunLock
    rc = launcher.run_launcher(p)
    try:
        if not rc:
            while not (run / "teardown.json").is_file():
                sleep(.2)
    finally:
        if RunLock.instance:
            RunLock.instance.finish()
    raise SystemExit(rc)
