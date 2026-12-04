#!/usr/bin/env python3
"""W2.66 online SLAM launcher: plan, guards, run directory and staged stop.

The default mode is ``--plan``: build and validate the exact command sequence,
print it as JSON, and start nothing.  ``--execute`` is the W2.66-A4 entry and is
**not run** by the A3 static gate.

Hard rules encoded in this file:

* Nav2 receives ``params_file:=<runs/<run_id>/nav2_params_online.yaml>``, the
  file derived in this run.  The W2.57 source parameter file is only an input
  to derivation and is never passed to Nav2.
* If derivation fails, Nav2 is not started and the launcher exits 6.
* SLAM Toolbox is the only map owner.  AMCL, ``map_server``, ``bringup_launch``
  and ``localization_launch`` are rejected by plan validation.
* No navigation goal, no W2.60 patrol manager, no teleop and no raw
  ``/cmd_vel`` publisher is part of the plan.  The ready state is STANDBY.
* Teardown only signals processes whose environment carries this run's token,
  in SIGINT -> SIGTERM -> SIGKILL order.  Semaphores are never deleted.
"""

from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import re
import secrets
import signal
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Iterable, Protocol, Sequence

SCHEMA = "w266-online-launch-plan/1"
RUN_ID_PATTERN = re.compile(r"^w266o_[0-9]{8}_[0-9]{6}_[0-9a-f]{10}$")
LOCK_PATH = "/tmp/w260_stack.lock"
MAP_TOPIC = "/map"
ROBOT_DESCRIPTION_PLACEHOLDER = "@ROBOT_DESCRIPTION@"
PREFLIGHT_PATTERN = (
    "gz sim|gz_server|nav2_|ros2 launch|ros_gz_bridge|ros_gz_image|slam_toolbox|"
    "w266_map_gateway|w266_online_supervisor"
)
NAV2_LIFECYCLE_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
    "docking_server",
)
EXIT_OK = 0
EXIT_USAGE = 2
EXIT_XACRO = 3
EXIT_SPAWN = 4
EXIT_PREEXISTING = 5
EXIT_DERIVE = 6
EXIT_GATE = 8
EXIT_LOCK = 11

W266_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = W266_ROOT.parents[1]
W257_ROOT = WORKSPACE / "modules" / "inventory_mapping"
WAREHOUSE = WORKSPACE / "indoor_patrol" / "warehouse"


class LauncherError(RuntimeError):
    def __init__(self, code: int, message: str) -> None:
        super().__init__(message)
        self.code = code


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def new_run_id(now: datetime | None = None, suffix: str | None = None) -> str:
    moment = now or datetime.now()
    token = suffix if suffix is not None else secrets.token_hex(5)
    run_id = f"w266o_{moment.strftime('%Y%m%d_%H%M%S')}_{token}"
    validate_run_id(run_id)
    return run_id


def validate_run_id(run_id: str) -> None:
    if not RUN_ID_PATTERN.match(run_id or ""):
        raise ValueError(f"invalid run_id {run_id!r}; expected {RUN_ID_PATTERN.pattern}")


# ---------------------------------------------------------------------------
# plan model


@dataclass
class CommandStep:
    name: str
    argv: list[str]
    background: bool = False
    critical: bool = True
    timeout_s: float = 0.0
    log_name: str = ""
    env: dict[str, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "argv": list(self.argv),
            "background": self.background,
            "critical": self.critical,
            "timeout_s": self.timeout_s,
            "log_name": self.log_name,
            "env": dict(self.env),
        }


@dataclass
class LaunchPlan:
    run_id: str
    run_dir: Path
    world: Path
    source_params: Path
    overlay: Path
    derived_params: Path
    slam_params: Path
    robot_xacro: Path
    robot_urdf: Path
    robot_sdf: Path
    bridge_config: Path
    lock_path: str
    steps: list[CommandStep]
    state: str = "STANDBY"
    auto_goals: bool = False
    automatic_patrol: bool = False
    map_publisher: str = "slam_toolbox"
    amcl: bool = False
    map_server: bool = False
    teleop: bool = False

    def step(self, name: str) -> CommandStep | None:
        for item in self.steps:
            if item.name == name:
                return item
        return None

    def step_names(self) -> list[str]:
        return [item.name for item in self.steps]

    def validate(self, check_files: bool = True) -> list[str]:
        errors: list[str] = []
        try:
            validate_run_id(self.run_id)
        except ValueError as exc:
            errors.append(str(exc))
        if self.derived_params.parent.resolve() != self.run_dir.resolve():
            errors.append("derived params are not inside the run directory")
        if self.derived_params.name != "nav2_params_online.yaml":
            errors.append(f"unexpected derived filename {self.derived_params.name!r}")
        if self.state != "STANDBY":
            errors.append(f"launch state must be STANDBY, got {self.state!r}")
        if self.auto_goals:
            errors.append("auto_goals must be false")
        if self.automatic_patrol:
            errors.append("automatic_patrol must be false")
        if self.map_publisher != "slam_toolbox":
            errors.append("map publisher must be slam_toolbox")
        if self.amcl or self.map_server or self.teleop:
            errors.append("amcl/map_server/teleop must not be part of the online plan")

        names = self.step_names()
        for required in ("xacro", "gazebo", "spawn", "bridge", "rsp", "slam"):
            if names.count(required) != 1:
                errors.append(f"step {required!r} must appear exactly once")
        for required in (
            "gate_map", "derive", "nav2", "gate_nav2", "gate_stack", "supervisor",
            "map_gateway", "gate_gateway",
        ):
            if names.count(required) != 1:
                errors.append(f"step {required!r} must appear exactly once")

        def index(name: str) -> int:
            try:
                return names.index(name)
            except ValueError:
                return -1

        if index("derive") >= 0 and index("nav2") >= 0 and not index("derive") < index("nav2"):
            errors.append("derive must run before nav2")
        if index("gate_map") >= 0 and index("nav2") >= 0 and not index("gate_map") < index("nav2"):
            errors.append("map gate must pass before nav2")
        if index("gate_nav2") >= 0 and index("supervisor") >= 0 and not (
            index("gate_nav2") < index("supervisor")
        ):
            errors.append("nav2 gate must pass before the supervisor starts")
        if index("supervisor") >= 0 and index("map_gateway") >= 0 and not (
            index("supervisor") < index("map_gateway")
        ):
            errors.append("map gateway must start after the supervisor")
        if index("map_gateway") >= 0 and index("gate_gateway") >= 0 and not (
            index("map_gateway") < index("gate_gateway")
        ):
            errors.append("gateway check must run after the map gateway starts")

        nav2 = self.step("nav2")
        derived_flag = f"params_file:={self.derived_params}"
        source_flag = f"params_file:={self.source_params}"
        if nav2 is None:
            errors.append("nav2 step missing")
        else:
            if "navigation_launch.py" not in nav2.argv:
                errors.append("nav2 step must use nav2_bringup navigation_launch.py")
            if derived_flag not in nav2.argv:
                errors.append(f"nav2 must receive {derived_flag}")
            if source_flag in nav2.argv:
                errors.append("nav2 must not receive the W2.57 source parameter file")
            # navigation_launch.py evaluates ``not <use_composition>`` with
            # PythonExpression, so the value must be a Python literal.
            if "use_composition:=False" not in nav2.argv:
                errors.append("nav2 must set use_composition:=False (Python literal)")
            if nav2.background is not True:
                errors.append("nav2 must run in the background")

        slam = self.step("slam")
        if slam is not None:
            joined = " ".join(slam.argv)
            if "slam_toolbox" not in joined or "online_async_launch.py" not in joined:
                errors.append("slam step must launch slam_toolbox online_async_launch.py")
            if f"slam_params_file:={self.slam_params}" not in slam.argv:
                errors.append("slam step must receive the mapper parameter file")
            if "use_lifecycle_manager:=false" not in slam.argv:
                errors.append("slam step must use use_lifecycle_manager:=false")

        for step in self.steps:
            joined = " ".join(step.argv)
            lower = joined.lower()
            if "bringup_launch.py" in joined:
                errors.append(f"{step.name}: bringup_launch.py is forbidden in online mode")
            if "localization_launch.py" in joined:
                errors.append(f"{step.name}: localization_launch.py is forbidden")
            if "nav2_amcl" in joined or "nav2_map_server" in joined:
                errors.append(f"{step.name}: AMCL/map_server start is forbidden")
            if "send_goal" in joined or "navigate_to_pose" in joined:
                errors.append(f"{step.name}: navigation goals are forbidden at startup")
            if "teleop" in lower or "cmd_vel" in joined:
                errors.append(f"{step.name}: teleop/raw cmd_vel is forbidden at startup")
            if "pkill" in lower or "killall" in lower:
                errors.append(f"{step.name}: process-wide kill is forbidden")
            if "dev/shm" in lower:
                errors.append(f"{step.name}: /dev/shm manipulation is forbidden")

        if check_files:
            for label, path in (
                ("world", self.world),
                ("source_params", self.source_params),
                ("overlay", self.overlay),
                ("slam_params", self.slam_params),
                ("robot_xacro", self.robot_xacro),
                ("robot_urdf", self.robot_urdf),
                ("bridge_config", self.bridge_config),
                ("map_gateway", W266_ROOT / "src" / "w266_map_gateway.py"),
                ("gateway_check", W266_ROOT / "tools" / "w266_gateway_check.py"),
            ):
                if not Path(path).is_file():
                    errors.append(f"missing {label}: {path}")
        return errors

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA,
            "run_id": self.run_id,
            "run_dir": str(self.run_dir),
            "world": str(self.world),
            "source_params": str(self.source_params),
            "overlay": str(self.overlay),
            "derived_params": str(self.derived_params),
            "slam_params": str(self.slam_params),
            "robot_xacro": str(self.robot_xacro),
            "robot_urdf": str(self.robot_urdf),
            "robot_sdf": str(self.robot_sdf),
            "bridge_config": str(self.bridge_config),
            "lock_path": self.lock_path,
            "state": self.state,
            "auto_goals": self.auto_goals,
            "automatic_patrol": self.automatic_patrol,
            "map_publisher": self.map_publisher,
            "amcl": self.amcl,
            "map_server": self.map_server,
            "teleop": self.teleop,
            "ready_path": str(self.run_dir / "READY"),
            "steps": [step.to_dict() for step in self.steps],
        }


def build_plan(
    run_id: str,
    run_dir: str | Path | None = None,
    world: str | Path | None = None,
    source_params: str | Path | None = None,
    overlay: str | Path | None = None,
    slam_params: str | Path | None = None,
    robot_xacro: str | Path | None = None,
    robot_urdf: str | Path | None = None,
    bridge_config: str | Path | None = None,
    include_camera: bool = True,
    lock_path: str = LOCK_PATH,
    gate_timeout: float = 180.0,
    nav2_gate_timeout: float = 240.0,
    workspace: str | Path | None = None,
    artifact_root: str | Path | None = None,
) -> LaunchPlan:
    validate_run_id(run_id)
    root = Path(workspace).resolve() if workspace else WORKSPACE
    w266 = Path(artifact_root).resolve() if artifact_root else root / "modules" / "map_and_control_ui"
    w257 = root / "modules" / "inventory_mapping"
    warehouse = root / "indoor_patrol" / "warehouse"
    out = Path(run_dir).resolve() if run_dir else w266 / "runs" / run_id
    world_path = Path(world).resolve() if world else w257 / "world" / "w257_scn_a.sdf"
    source_path = (
        Path(source_params).resolve()
        if source_params
        else w257 / "config" / "nav2_params_w257_slam.yaml"
    )
    overlay_path = (
        Path(overlay).resolve() if overlay else w266 / "config" / "w266_online_overlay.yaml"
    )
    slam_params_path = (
        Path(slam_params).resolve()
        if slam_params
        else warehouse / "config" / "mapper_params.original.yaml"
    )
    xacro_path = (
        Path(robot_xacro).resolve()
        if robot_xacro
        else warehouse / "robot" / "gz_waffle_rgb.sdf.xacro"
    )
    urdf_path = (
        Path(robot_urdf).resolve()
        if robot_urdf
        else warehouse / "robot" / "turtlebot3_waffle.urdf"
    )
    bridge = (
        Path(bridge_config).resolve()
        if bridge_config
        else Path(
            "/opt/ros/jazzy/share/nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml"
        )
    )
    robot_sdf = out / "robot.sdf"
    derived = out / "nav2_params_online.yaml"
    gate_py = w266 / "src" / "w266_online_gate.py"
    supervisor_py = w266 / "src" / "w266_online_supervisor.py"
    gateway_py = w266 / "src" / "w266_map_gateway.py"
    gateway_check_py = w266 / "tools" / "w266_gateway_check.py"
    derive_py = w266 / "tools" / "w266_make_derived_params.py"

    steps: list[CommandStep] = [
        CommandStep(
            "xacro",
            ["xacro", "namespace:=", str(xacro_path), "-o", str(robot_sdf)],
            log_name="xacro.log",
        ),
        CommandStep(
            "gazebo",
            ["gz", "sim", "-s", "-r", "--iterations", "1000000", str(world_path)],
            background=True,
            log_name="gz_server.log",
        ),
        CommandStep(
            "spawn",
            [
                "ros2",
                "run",
                "ros_gz_sim",
                "create",
                "-name",
                "turtlebot3_waffle",
                "-file",
                str(robot_sdf),
                "-x",
                "-2.60",
                "-y",
                "0",
                "-z",
                "0.01",
                "-R",
                "0",
                "-P",
                "0",
                "-Y",
                "0.0",
            ],
            log_name="spawn.log",
        ),
        CommandStep(
            "bridge",
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "--ros-args",
                "-p",
                f"config_file:={bridge}",
                "-p",
                "expand_gz_topic_names:=true",
                "-p",
                "use_sim_time:=true",
            ],
            background=True,
            log_name="bridge.log",
        ),
        CommandStep(
            "rsp",
            [
                "ros2",
                "run",
                "robot_state_publisher",
                "robot_state_publisher",
                "--ros-args",
                "-p",
                "use_sim_time:=true",
                "-p",
                f"robot_description:={ROBOT_DESCRIPTION_PLACEHOLDER}",
            ],
            background=True,
            log_name="rsp.log",
        ),
    ]
    if include_camera:
        steps.append(
            CommandStep(
                "image_bridge",
                [
                    "ros2",
                    "run",
                    "ros_gz_image",
                    "image_bridge",
                    "/inspection/camera/image",
                    "--ros-args",
                    "-r",
                    "__node:=w266_camera_bridge",
                ],
                background=True,
                log_name="image_bridge.log",
            )
        )
    steps.extend(
        [
            CommandStep(
                "slam",
                [
                    "ros2",
                    "launch",
                    "slam_toolbox",
                    "online_async_launch.py",
                    "use_sim_time:=true",
                    "autostart:=true",
                    "use_lifecycle_manager:=false",
                    f"slam_params_file:={slam_params_path}",
                ],
                background=True,
                log_name="slam.log",
            ),
            CommandStep(
                "gate_map",
                [
                    "python3",
                    "-B",
                    str(gate_py),
                    "--phase",
                    "map",
                    "--out",
                    str(out / "gate_map.json"),
                    "--timeout",
                    str(gate_timeout),
                    "--run-id",
                    run_id,
                    "--run-dir",
                    str(out),
                ],
                timeout_s=gate_timeout + 30.0,
                log_name="gate_map.log",
            ),
            CommandStep(
                "derive",
                [
                    "python3",
                    "-B",
                    str(derive_py),
                    "--source",
                    str(source_path),
                    "--overlay",
                    str(overlay_path),
                    "--out",
                    str(derived),
                ],
                critical=True,
                timeout_s=60.0,
                log_name="derive.log",
            ),
            CommandStep(
                "nav2",
                [
                    "ros2",
                    "launch",
                    "nav2_bringup",
                    "navigation_launch.py",
                    "use_sim_time:=true",
                    "autostart:=true",
                    "use_composition:=False",
                    f"params_file:={derived}",
                ],
                background=True,
                log_name="nav2_navigation.log",
            ),
            CommandStep(
                "gate_nav2",
                [
                    "python3",
                    "-B",
                    str(gate_py),
                    "--phase",
                    "nav2",
                    "--out",
                    str(out / "gate_nav2.json"),
                    "--timeout",
                    str(nav2_gate_timeout),
                    "--run-id",
                    run_id,
                    "--run-dir",
                    str(out),
                ],
                timeout_s=nav2_gate_timeout + 30.0,
                log_name="gate_nav2.log",
            ),
            CommandStep(
                "gate_stack",
                [
                    "python3",
                    "-B",
                    str(gate_py),
                    "--phase",
                    "stack",
                    "--out",
                    str(out / "gate_stack.json"),
                    "--timeout",
                    "30",
                    "--run-id",
                    run_id,
                    "--run-dir",
                    str(out),
                ],
                timeout_s=60.0,
                log_name="gate_stack.log",
            ),
            CommandStep(
                "supervisor",
                [
                    "python3",
                    "-B",
                    str(supervisor_py),
                    "--live",
                    "--run-dir",
                    str(out),
                    "--interval",
                    "1.0",
                ],
                background=True,
                log_name="supervisor.log",
            ),
            CommandStep(
                "map_gateway",
                [
                    "python3",
                    "-B",
                    str(gateway_py),
                    "--run-dir",
                    str(out),
                    "--port",
                    "8848",
                    "--bind",
                    "127.0.0.1",
                    "--stale-after",
                    "12",
                ],
                background=True,
                log_name="map_gateway.log",
            ),
            CommandStep(
                "gate_gateway",
                [
                    "python3",
                    "-B",
                    str(gateway_check_py),
                    "--port",
                    "8848",
                    "--timeout",
                    "60",
                    "--out",
                    str(out / "gate_gateway.json"),
                ],
                timeout_s=90.0,
                log_name="gate_gateway.log",
            ),
        ]
    )
    return LaunchPlan(
        run_id=run_id,
        run_dir=out,
        world=world_path,
        source_params=source_path,
        overlay=overlay_path,
        derived_params=derived,
        slam_params=slam_params_path,
        robot_xacro=xacro_path,
        robot_urdf=urdf_path,
        robot_sdf=robot_sdf,
        bridge_config=bridge,
        lock_path=lock_path,
        steps=steps,
    )


# ---------------------------------------------------------------------------
# run registry and lock


class RunLock:
    def __init__(self, path: str | Path = LOCK_PATH) -> None:
        self.path = str(path)
        self._handle: Any = None

    def acquire(self) -> bool:
        Path(self.path).parent.mkdir(parents=True, exist_ok=True)
        handle = open(self.path, "a+", encoding="utf-8")
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            handle.close()
            return False
        handle.seek(0)
        handle.truncate()
        handle.write(f"pid={os.getpid()} run_token={os.environ.get('W266_RUN_TOKEN', '')}\n")
        handle.flush()
        self._handle = handle
        return True

    def release(self) -> None:
        if self._handle is None:
            return
        try:
            fcntl.flock(self._handle.fileno(), fcntl.LOCK_UN)
        finally:
            self._handle.close()
            self._handle = None


def make_run_meta(plan: LaunchPlan, token: str, pid: int | None = None) -> dict[str, Any]:
    return {
        "schema": "w266-online-run/1",
        "run_id": plan.run_id,
        "run_token": token,
        "pid": pid if pid is not None else os.getpid(),
        "started_utc": utc_now(),
        "state": "STARTING",
        "mode": "online_slam",
        "lock_path": plan.lock_path,
        "world": str(plan.world),
        "source_params": str(plan.source_params),
        "overlay": str(plan.overlay),
        "derived_params": str(plan.derived_params),
        "slam_params": str(plan.slam_params),
        "map_publisher": "slam_toolbox",
        "amcl": False,
        "map_server": False,
        "auto_goals": False,
        "automatic_patrol": False,
    }


def write_json(path: str | Path, payload: dict[str, Any]) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def write_ready(plan: LaunchPlan, extra: dict[str, Any] | None = None) -> None:
    plan.run_dir.mkdir(parents=True, exist_ok=True)
    lines = [
        f"READY run_id={plan.run_id}",
        "state=STANDBY",
        "auto_goals=false",
        "automatic_patrol=false",
        f"map_publisher={plan.map_publisher}",
        f"derived_params={plan.derived_params}",
    ]
    if extra:
        for key, value in extra.items():
            lines.append(f"{key}={value}")
    (plan.run_dir / "READY").write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# execution


@dataclass
class ExecutionReport:
    completed: list[str] = field(default_factory=list)
    spawned: list[str] = field(default_factory=list)
    blocked: str | None = None
    exit_code: int = EXIT_OK
    derived_sha256: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "completed": self.completed,
            "spawned": self.spawned,
            "blocked": self.blocked,
            "exit_code": self.exit_code,
            "derived_sha256": self.derived_sha256,
        }


class Runner(Protocol):
    def run(self, step: CommandStep) -> int: ...

    def spawn(self, step: CommandStep) -> Any: ...


class SubprocessRunner:
    def __init__(self, plan: LaunchPlan, token: str, base_env: dict[str, str] | None = None):
        self.plan = plan
        self.token = token
        self.base_env = dict(base_env or os.environ)
        self.base_env["W266_RUN_TOKEN"] = token
        self.processes: list[Any] = []

    def _env(self, step: CommandStep) -> dict[str, str]:
        env = dict(self.base_env)
        env.update(step.env)
        return env

    def _argv(self, step: CommandStep) -> list[str]:
        argv = list(step.argv)
        if ROBOT_DESCRIPTION_PLACEHOLDER in " ".join(argv):
            urdf = self.plan.robot_urdf.read_text(encoding="utf-8")
            argv = [
                item.replace(f"robot_description:={ROBOT_DESCRIPTION_PLACEHOLDER}",
                             f"robot_description:={urdf}")
                for item in argv
            ]
        return argv

    def run(self, step: CommandStep) -> int:
        timeout = step.timeout_s or None
        result = subprocess.run(
            self._argv(step),
            env=self._env(step),
            cwd=str(self.plan.run_dir),
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        if step.log_name:
            log = self.plan.run_dir / "logs" / step.log_name
            log.parent.mkdir(parents=True, exist_ok=True)
            log.write_text(
                "$ " + " ".join(self._argv(step)) + "\n\n" + result.stdout + result.stderr,
                encoding="utf-8",
            )
        return int(result.returncode)

    def spawn(self, step: CommandStep) -> Any:
        log = self.plan.run_dir / "logs" / (step.log_name or f"{step.name}.log")
        log.parent.mkdir(parents=True, exist_ok=True)
        handle = open(log, "ab")
        process = subprocess.Popen(
            self._argv(step),
            env=self._env(step),
            cwd=str(self.plan.run_dir),
            stdout=handle,
            stderr=subprocess.STDOUT,
            start_new_session=False,
        )
        self.processes.append(process)
        return process


def execute_plan(
    plan: LaunchPlan,
    runner: Runner,
    token: str,
    on_step: Callable[[CommandStep, int], None] | None = None,
    stop_handler: Callable[[], Any] | None = None,
) -> ExecutionReport:
    """Execute foreground steps and start background steps in order.

    A failed ``derive`` raises ``LauncherError(6)`` before the ``nav2`` step is
    ever reached.  Any failure triggers ``stop_handler`` exactly once.
    """
    report = ExecutionReport()
    try:
        for step in plan.steps:
            if step.background:
                runner.spawn(step)
                report.spawned.append(step.name)
                if on_step:
                    on_step(step, 0)
                continue
            rc = runner.run(step)
            if on_step:
                on_step(step, rc)
            if rc != 0:
                code = EXIT_OK
                if step.name == "xacro":
                    code = EXIT_XACRO
                elif step.name == "spawn":
                    code = EXIT_SPAWN
                elif step.name == "derive":
                    code = EXIT_DERIVE
                elif step.name.startswith("gate_"):
                    code = EXIT_GATE
                raise LauncherError(code, f"step {step.name!r} failed with rc={rc}")
            report.completed.append(step.name)
            if step.name == "derive":
                report.derived_sha256 = sha256_file(plan.derived_params)
        write_ready(plan, {"derived_sha256": report.derived_sha256 or ""})
        report.exit_code = EXIT_OK
        return report
    except LauncherError as exc:
        report.blocked = str(exc)
        report.exit_code = exc.code
        if stop_handler is not None:
            stop_handler()
        raise
    except BaseException:
        if stop_handler is not None:
            stop_handler()
        raise


def _ancestor_pids() -> set[int]:
    """PIDs of this process and its parents (Linux /proc only)."""
    pids: set[int] = set()
    pid = os.getpid()
    while pid > 0 and pid not in pids:
        pids.add(pid)
        try:
            status = Path(f"/proc/{pid}/status").read_text(encoding="utf-8")
        except OSError:
            break
        parent = None
        for line in status.splitlines():
            if line.startswith("PPid:"):
                try:
                    parent = int(line.split()[1])
                except (IndexError, ValueError):
                    parent = None
                break
        if parent is None:
            break
        pid = parent
    return pids


def port_in_use(port: int, host: str = "127.0.0.1", timeout_s: float = 0.3) -> bool:
    """True if something already accepts TCP connections on ``port``."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(timeout_s)
        return sock.connect_ex((host, int(port))) == 0


def preflight_count(pattern: str = PREFLIGHT_PATTERN) -> int:
    """Count matching processes, excluding this launcher and its ancestors.

    ``pgrep -f`` also matches a shell whose command line merely contains the
    pattern (for example an evidence wrapper).  Those ancestors are not stack
    processes and must not block startup.
    """
    excluded = _ancestor_pids()
    try:
        result = subprocess.run(
            ["pgrep", "-af", pattern], capture_output=True, text=True, timeout=10, check=False
        )
    except (OSError, subprocess.SubprocessError):
        return 0
    if result.returncode not in (0, 1):
        return 0
    count = 0
    for line in (result.stdout or "").splitlines():
        pid_text, _, _ = line.partition(" ")
        if pid_text.isdigit() and int(pid_text) not in excluded:
            count += 1
    return count


# ---------------------------------------------------------------------------
# staged teardown


@dataclass
class ProcInfo:
    pid: int
    environ: bytes
    cmdline: str = ""


@dataclass
class StopRecord:
    attempts: list[dict[str, Any]] = field(default_factory=list)
    remaining: list[int] = field(default_factory=list)
    duration_s: float = 0.0
    semaphores_deleted: bool = False


def proc_table() -> list[ProcInfo]:
    result: list[ProcInfo] = []
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return result
    for proc in proc_root.iterdir():
        if not proc.name.isdigit():
            continue
        try:
            environ = (proc / "environ").read_bytes()
            cmdline = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                "utf-8", "replace"
            )
        except OSError:
            continue
        result.append(ProcInfo(int(proc.name), environ, cmdline))
    return result


def owned_pids(token: str, table: Iterable[ProcInfo]) -> list[int]:
    needle = f"W266_RUN_TOKEN={token}".encode()
    return [
        item.pid
        for item in table
        if needle in item.environ.split(b"\0") and item.pid not in {os.getpid(), os.getppid()}
    ]


# W2.66_ARCHITECTURE_FREEZE.md §12.3: SIGINT, then a check every 1 s for up to
# 10 s; SIGTERM, then another 10 s; SIGKILL only the run-token processes.  The
# same 10 s window is used after SIGKILL so ``post_teardown_procs=0`` can be
# reported instead of assumed.
STAGED_STOP_GRACE_S = (10.0, 10.0, 10.0)
STOP_POLL_S = 1.0


def staged_stop(
    token: str,
    table: Callable[[], Iterable[ProcInfo]] = proc_table,
    sender: Callable[[int, int], None] | None = None,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
    grace: tuple[float, float, float] = STAGED_STOP_GRACE_S,
    poll_s: float = STOP_POLL_S,
) -> StopRecord:
    """Stop only processes carrying this run token, SIGINT -> SIGTERM -> SIGKILL.

    This implements the frozen §12.3 sequence: 10 s SIGINT window checked every
    1 s, 10 s SIGTERM window, then SIGKILL only for processes carrying this run
    token.  No process-wide kill command is used and no FastDDS semaphore is
    touched.  The total wait is bounded by ``sum(grace)`` plus polling
    granularity.
    """
    if sender is None:
        sender = lambda pid, sig: os.kill(pid, sig)
    record = StopRecord()
    start = clock()
    for sig, limit in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), grace):
        pids = sorted(set(owned_pids(token, table())))
        if not pids:
            break
        for pid in pids:
            try:
                sender(pid, int(sig))
                record.attempts.append({"pid": pid, "signal": int(sig)})
            except ProcessLookupError:
                continue
            except PermissionError as exc:
                record.attempts.append({"pid": pid, "signal": int(sig), "error": str(exc)})
        deadline = clock() + limit
        while clock() < deadline:
            alive = set(owned_pids(token, table()))
            if not any(pid in alive for pid in pids):
                break
            sleep(min(poll_s, max(0.0, deadline - clock())))
    record.remaining = sorted(set(owned_pids(token, table())))
    record.duration_s = clock() - start
    return record


# ---------------------------------------------------------------------------
# execute entry


def run_launcher(plan: LaunchPlan) -> int:
    errors = plan.validate()
    if errors:
        print(json.dumps({"ok": False, "errors": errors}, indent=2, ensure_ascii=False))
        return EXIT_USAGE
    token = secrets.token_hex(16)
    os.environ["W266_RUN_TOKEN"] = token
    lock = RunLock(plan.lock_path)
    if not lock.acquire():
        print(json.dumps({"ok": False, "error": f"lock busy: {plan.lock_path}"}))
        return EXIT_LOCK
    if (plan.run_dir / "run_meta.json").exists() or (plan.run_dir / "control" / "stop_state.json").exists():
        print(json.dumps({"ok": False, "error": "run_id already used; use a new run_id"}))
        lock.release()
        return EXIT_USAGE
    plan.run_dir.mkdir(parents=True, exist_ok=True)
    (plan.run_dir / "logs").mkdir(parents=True, exist_ok=True)
    meta = make_run_meta(plan, token)
    write_json(plan.run_dir / "run_meta.json", meta)
    pre = preflight_count()
    port_busy = port_in_use(8848)
    write_json(
        plan.run_dir / "preflight.json",
        {
            "preflight_procs": pre,
            "port_8848_in_use": port_busy,
            "port_8848_free": not port_busy,
            "preflight_pattern": PREFLIGHT_PATTERN,
        },
    )
    if pre != 0 or port_busy:
        reason = f"preflight_procs={pre}" if pre != 0 else "port 8848 already in use"
        meta.update({"state": "BLOCKED", "reason": reason})
        write_json(plan.run_dir / "run_meta.json", meta)
        lock.release()
        return EXIT_PREEXISTING
    runner = SubprocessRunner(plan, token)
    stop_record: dict[str, Any] = {}

    def on_step(step: CommandStep, rc: int) -> None:
        if step.name == "derive" and rc == 0 and plan.derived_params.is_file():
            meta["derived_sha256"] = sha256_file(plan.derived_params)
            meta["derived_at_utc"] = utc_now()
            write_json(plan.run_dir / "run_meta.json", meta)

    def stop_handler() -> None:
        record = staged_stop(token)
        stop_record.update(record.__dict__)
        write_json(plan.run_dir / "teardown.json", record.__dict__)

    signal.signal(signal.SIGINT, lambda *_: sys.exit(130))
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    try:
        report = execute_plan(
            plan, runner, token, on_step=on_step, stop_handler=stop_handler
        )
        meta.update(
            {
                "state": "READY",
                "ready_state": "STANDBY",
                "derived_sha256": report.derived_sha256,
                "ready_utc": utc_now(),
            }
        )
        write_json(plan.run_dir / "run_meta.json", meta)
        print(
            json.dumps(
                {
                    "ok": True,
                    "run_id": plan.run_id,
                    "run_dir": str(plan.run_dir),
                    "state": "STANDBY",
                    "ready": str(plan.run_dir / "READY"),
                },
                indent=2,
            )
        )
        return EXIT_OK
    except LauncherError as exc:
        meta.update({"state": "BLOCKED", "reason": str(exc), "exit_code": exc.code})
        write_json(plan.run_dir / "run_meta.json", meta)
        write_json(
            plan.run_dir / "BLOCKED.json",
            {"run_id": plan.run_id, "reason": str(exc), "exit_code": exc.code,
             "derived_params": str(plan.derived_params)},
        )
        print(json.dumps({"ok": False, "run_id": plan.run_id, "error": str(exc),
                          "exit_code": exc.code}, indent=2, ensure_ascii=False))
        return exc.code
    except (KeyboardInterrupt, SystemExit):
        meta.update({"state": "STOPPED", "reason": "operator_stop", "stopped_utc": utc_now()})
        write_json(plan.run_dir / "run_meta.json", meta)
        write_json(
            plan.run_dir / "STOPPED.json",
            {"run_id": plan.run_id, "reason": "operator_stop", "teardown": stop_record},
        )
        return 130
    finally:
        lock.release()


# ---------------------------------------------------------------------------
# CLI


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", action="store_true", help="build and print the plan only")
    parser.add_argument("--execute", action="store_true", help="execute the plan (A4)")
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--runs-root", default=None)
    parser.add_argument("--world", default=None)
    parser.add_argument("--source-params", default=None)
    parser.add_argument("--overlay", default=None)
    parser.add_argument("--slam-params", default=None)
    parser.add_argument("--no-camera", action="store_true")
    parser.add_argument("--project-root", required=True, help="canonical project assets, read only")
    parser.add_argument("--out", default=None, help="write the plan JSON here")
    parser.add_argument("--gate-timeout", type=float, default=180.0)
    parser.add_argument("--nav2-gate-timeout", type=float, default=240.0)
    args = parser.parse_args(argv)
    if args.plan and args.execute:
        parser.error("--plan and --execute are mutually exclusive")
    run_id = args.run_id or new_run_id()
    try:
        run_dir = (
            Path(args.runs_root) / run_id if args.runs_root else None
        )
        plan = build_plan(
            run_id=run_id,
            run_dir=run_dir,
            world=args.world,
            source_params=args.source_params,
            overlay=args.overlay,
            slam_params=args.slam_params,
            include_camera=not args.no_camera,
            workspace=args.project_root,
            artifact_root=W266_ROOT,
            gate_timeout=args.gate_timeout,
            nav2_gate_timeout=args.nav2_gate_timeout,
        )
    except ValueError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        return EXIT_USAGE
    if args.execute:
        return run_launcher(plan)
    errors = plan.validate()
    payload = {"ok": not errors, "errors": errors, **plan.to_dict()}
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if args.out:
        target = Path(args.out)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0 if not errors else EXIT_USAGE


if __name__ == "__main__":
    sys.exit(main())
