"""Stage 2 exploration overlay on the frozen R3 online SLAM launcher."""
from dataclasses import replace
from pathlib import Path
import runpy
import sys
from time import sleep

import yaml

HERE = Path(__file__).resolve().parent
R3 = HERE.parent / "control_validation"
sys.path.insert(0, str(R3))
original = runpy.run_path(str(R3 / "w266_online_launcher.py"))
launcher, RunLock, BaseRunner = (original[name] for name in ("launcher", "RunLock", "BaseRunner"))
workspace = HERE.parents[1]


class Runner(original["Runner"]):
    def run(self, step):
        code = super().run(step)
        if code == 0 and step.name == "xacro":
            model = self.plan.run_dir / "robot.sdf"
            sdf = model.read_text()
            start = sdf.index('name="hls_lfcd_lds"')
            end = sdf.index("</sensor>", start)
            lidar = sdf[start:end]
            if lidar.count("<update_rate>5</update_rate>") != 1:
                raise RuntimeError("unexpected frozen LiDAR publication rate")
            # Give the unchanged 0.2 s SLAM TF validity window scan delivery headroom.
            model.write_text(sdf[:start] + lidar.replace("<update_rate>5</update_rate>",
                             "<update_rate>8</update_rate>") + sdf[end:])
        if code == 0 and step.name == "derive":
            path = self.plan.derived_params
            nav = yaml.safe_load(path.read_text())
            nav["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False
            nav["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] = .09
            nav["controller_server"]["ros__parameters"]["general_goal_checker"]["yaw_goal_tolerance"] = .10
            nav["collision_monitor"]["ros__parameters"]["stop_pub_timeout"] = 3600.0
            path.write_text(yaml.safe_dump(nav, sort_keys=False))
        return code

    def spawn(self, step):
        if step.name != "map_gateway":
            return super().spawn(step)
        import os
        commands = [("motion_arbiter", HERE / "route_arbiter.py"),
                    ("stop_worker", HERE.parent / "stop_evidence_tools/stop_worker.py")]
        for name, script in commands:
            cmd = replace(step, name=name, log_name=f"{name}.log",
                          argv=["taskset", "-c", os.environ["W11_CONTROL_CPUS"], sys.executable, "-B",
                                str(script), str(self.plan.run_dir)])
            BaseRunner.spawn(self, cmd)
        return BaseRunner.spawn(self, step)


def main():
    rid = sys.argv[1]
    run = HERE / "exploration" / rid
    run.mkdir(parents=True, exist_ok=True)
    path = run / "slam-live.yaml"
    source = workspace / "indoor_patrol/warehouse/config/mapper_params.original.yaml"
    slam = yaml.safe_load(source.read_text())
    settings = slam["slam_toolbox"]["ros__parameters"]
    settings.update(map_update_interval=1.0, minimum_travel_distance=.14, minimum_travel_heading=.24)
    path.write_text(yaml.safe_dump(slam, sort_keys=False))
    plan = launcher.build_plan(rid, workspace=workspace, artifact_root=original["overlay"]["R2"],
                               run_dir=run, slam_params=path)
    launcher.SubprocessRunner, launcher.RunLock = Runner, RunLock
    code = launcher.run_launcher(plan)
    try:
        if not code:
            while not (run / "teardown.json").is_file():
                sleep(.2)
    finally:
        if RunLock.instance:
            RunLock.instance.finish()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
