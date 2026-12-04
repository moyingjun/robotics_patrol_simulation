"""Run the R2 launch plan with a gated, single-publisher velocity chain."""

import argparse
from dataclasses import replace
import os
from pathlib import Path
import sys
from time import sleep

from runtime import HERE, PROJECT, R2
import launch_overlay
import w266_online_launcher as launcher
import yaml

UPSTREAM = Path("/opt/ros/jazzy/share/nav2_bringup/launch/navigation_launch.py")
BaseRunner = launcher.SubprocessRunner
BaseLock = launcher.RunLock


class RunLock(BaseLock):
    instance = None

    def __init__(self, path):
        super().__init__(path)
        RunLock.instance = self

    def release(self):
        # Keep the existing project lock from preflight through physical teardown.
        pass

    def finish(self):
        super().release()


class Runner(BaseRunner):
    def _argv(self, step):
        if step.name == "nav2":
            source = launch_overlay.derive(UPSTREAM.read_text(encoding="utf-8"))
            docking = source.index("package='opennav_docking'")
            at = source.index("remappings=remappings,", docking)
            remap = "remappings=remappings + [('cmd_vel', 'cmd_vel_dock_disabled')],"
            source = source[:at] + remap + source[at + len("remappings=remappings,"):]
            launch = self.plan.run_dir / "navigation_closeout.launch.py"
            launch.write_text(source, encoding="utf-8")
            return ["ros2", "launch", str(launch), *step.argv[4:]]
        if step.name == "map_gateway":
            argv = super()._argv(step)
            for index, arg in enumerate(argv):
                if arg.endswith("/w266_map_gateway.py"):
                    argv[index] = str(HERE / "gateway.py")
                    break
            return argv
        return super()._argv(step)

    def run(self, step):
        if step.name == "gate_map":
            recovery = replace(step, name="slam_activation_guard", background=True,
                               argv=[sys.executable,"-B",str(HERE/"slam_activate.py")],
                               log_name="slam_activation_guard.log")
            super().spawn(recovery)
        rc = super().run(step)
        if rc == 0 and step.name == "derive":
            path = self.plan.derived_params
            params = yaml.safe_load(path.read_text(encoding="utf-8"))
            # Retain the stack's motion/safety limits. Allow ordinary DDS delays
            # on the BT's internal Action acknowledgement and cancellation.
            params["bt_navigator"]["ros__parameters"]["default_server_timeout"] = 250
            params["collision_monitor"]["ros__parameters"]["stop_pub_timeout"] = 60.0
            path.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")
        return rc

    def spawn(self, step):
        if step.name == "map_gateway":
            cmd = replace(step, name="motion_arbiter",
                          argv=[sys.executable, "-B", str(HERE/"arbiter.py"), str(self.plan.run_dir)],
                          log_name="motion_arbiter.log")
            super().spawn(cmd)
            worker = replace(cmd, name="stop_worker", argv=[sys.executable, "-B", str(HERE/"stop_worker.py"), str(self.plan.run_dir)], log_name="stop_worker.log")
            super().spawn(worker)
        return super().spawn(step)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run_id")
    args = cli.parse_args()
    plan = launcher.build_plan(workspace=PROJECT, artifact_root=R2, run_dir=HERE/"runs"/args.run_id, run_id=args.run_id)
    launcher.SubprocessRunner = Runner
    launcher.RunLock = RunLock
    ret = launcher.run_launcher(plan)
    try:
        if ret == 0:
            while not (plan.run_dir / "teardown.json").is_file():
                sleep(0.20)
    finally:
        if RunLock.instance:
            RunLock.instance.finish()
    return ret


if __name__ == "__main__":
    sys.exit(main())

