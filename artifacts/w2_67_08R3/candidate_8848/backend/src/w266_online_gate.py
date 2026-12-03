#!/usr/bin/env python3
"""W2.66 online startup gate: layers G1-G12.

Two execution paths share one evaluator:

* ``--snapshot FILE`` evaluates a recorded node-graph/state snapshot.  This is
  the path covered by the A3 unit tests; it imports no ROS modules.
* ``--live`` (default when no snapshot is given) collects the same fields with
  the in-process rclpy API.  The live path is implemented for W2.66-A4 but is
  **not executed** by the A3 static gate.

The gate never publishes a velocity command and never sends a navigation
goal.  G10 only checks that the ``navigate_to_pose`` action server can be
connected.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

SCHEMA = "w266-online-gate/1"
MAP_TOPIC = "/map"
SLAM_NODE = "/slam_toolbox"
FORBIDDEN_MAP_NODES = ("amcl", "map_server")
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
PHASE_LAYERS = {
    "map": ("G1", "G2", "G3", "G4", "G5", "G6", "G7", "G8"),
    "nav2": ("G9", "G10", "G11"),
    "stack": ("G12",),
    "all": tuple(f"G{i}" for i in range(1, 13)),
}
PREFLIGHT_PATTERN = (
    "gz sim|gz_server|nav2_|ros2 launch|ros_gz_bridge|ros_gz_image|slam_toolbox"
)
ORIGIN_TILT_LIMIT_RAD = 1.0e-3
ZERO_LINEAR_LIMIT = 0.01
ZERO_ANGULAR_LIMIT = 0.02
ZERO_SPEED_WINDOW_S = 2.0


# ---------------------------------------------------------------------------
# snapshot model


@dataclass
class MapSnapshot:
    received: bool = False
    width: int = 0
    height: int = 0
    resolution: float = 0.0
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_yaw: float = 0.0
    origin_roll: float = 0.0
    origin_pitch: float = 0.0
    frame_id: str = ""
    stamp_ns: int = 0


@dataclass
class GateSnapshot:
    run_id: str = ""
    gz_sim_count: int = 0
    robot_entity_count: int = 0
    odom_count: int = 0
    scan_count: int = 0
    sample_seconds: float = 0.0
    tf_odom_base: bool = False
    tf_map_odom_base: bool = False
    slam_lifecycle: str | None = None
    map: MapSnapshot | None = None
    map_publishers: int = 0
    map_publisher_nodes: list[str] = field(default_factory=list)
    node_names: list[str] = field(default_factory=list)
    nav2_lifecycle: dict[str, str] = field(default_factory=dict)
    navigate_to_pose_available: bool = False
    zero_speed_window_s: float = 0.0
    odom_linear_max: float = 0.0
    odom_angular_max: float = 0.0
    cmd_vel_nonzero_seen: bool = False
    lock_held_by_this_run: bool = False
    run_token_registered: bool = False
    launcher_instances: int = 0
    second_launcher_detected: bool = False
    notes: list[str] = field(default_factory=list)


@dataclass
class LayerResult:
    id: str
    ok: bool
    detail: str


@dataclass
class GateResult:
    phase: str
    status: str
    state: str | None
    layers: list[LayerResult]
    failed: list[str]
    run_id: str
    generated_utc: str
    auto_goals_sent: bool = False
    automatic_patrol: bool = False
    notes: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return self.status == "READY"

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA,
            "phase": self.phase,
            "status": self.status,
            "state": self.state,
            "run_id": self.run_id,
            "generated_utc": self.generated_utc,
            "auto_goals_sent": self.auto_goals_sent,
            "automatic_patrol": self.automatic_patrol,
            "failed": self.failed,
            "layers": [
                {"id": layer.id, "ok": layer.ok, "detail": layer.detail}
                for layer in self.layers
            ],
            "notes": self.notes,
        }


def normalize_node(name: str) -> str:
    name = (name or "").strip()
    if not name:
        return ""
    if not name.startswith("/"):
        name = "/" + name
    if len(name) > 1 and name.endswith("/"):
        name = name.rstrip("/")
    return name


def node_basename(name: str) -> str:
    return normalize_node(name).rsplit("/", 1)[-1]


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


# ---------------------------------------------------------------------------
# layer evaluation


def _g1(snapshot: GateSnapshot) -> LayerResult:
    ok = snapshot.gz_sim_count == 1
    return LayerResult("G1", ok, f"gz sim instances={snapshot.gz_sim_count} (need 1)")


def _g2(snapshot: GateSnapshot) -> LayerResult:
    ok = snapshot.robot_entity_count == 1
    return LayerResult(
        "G2", ok, f"turtlebot3_waffle entities={snapshot.robot_entity_count} (need 1)"
    )


def _g3(snapshot: GateSnapshot) -> LayerResult:
    ok = snapshot.odom_count >= 5 and snapshot.scan_count >= 2
    return LayerResult(
        "G3",
        ok,
        f"/odom={snapshot.odom_count} (need >=5), /scan={snapshot.scan_count} (need >=2) "
        f"in {snapshot.sample_seconds:.1f}s",
    )


def _g4(snapshot: GateSnapshot) -> LayerResult:
    return LayerResult(
        "G4", snapshot.tf_odom_base, f"odom->base_footprint resolvable={snapshot.tf_odom_base}"
    )


def _g5(snapshot: GateSnapshot) -> LayerResult:
    ok = (snapshot.slam_lifecycle or "").lower() == "active"
    return LayerResult("G5", ok, f"/slam_toolbox lifecycle={snapshot.slam_lifecycle!r}")


def _g6(snapshot: GateSnapshot) -> LayerResult:
    sample = snapshot.map
    if sample is None or not sample.received:
        return LayerResult("G6", False, "no OccupancyGrid received on /map")
    problems: list[str] = []
    if not (isinstance(sample.width, int) and sample.width > 0):
        problems.append(f"width={sample.width}")
    if not (isinstance(sample.height, int) and sample.height > 0):
        problems.append(f"height={sample.height}")
    if not (_finite(sample.resolution) and sample.resolution > 0):
        problems.append(f"resolution={sample.resolution}")
    for name in ("origin_x", "origin_y", "origin_yaw", "origin_roll", "origin_pitch"):
        if not _finite(getattr(sample, name)):
            problems.append(f"{name}={getattr(sample, name)}")
    if abs(sample.origin_roll) > ORIGIN_TILT_LIMIT_RAD:
        problems.append(f"roll={sample.origin_roll:.6f}")
    if abs(sample.origin_pitch) > ORIGIN_TILT_LIMIT_RAD:
        problems.append(f"pitch={sample.origin_pitch:.6f}")
    if sample.frame_id != "map":
        problems.append(f"frame_id={sample.frame_id!r}")
    detail = (
        f"map {sample.width}x{sample.height} r={sample.resolution} "
        f"origin=({sample.origin_x},{sample.origin_y},{sample.origin_yaw}) "
        f"frame={sample.frame_id!r}"
    )
    if problems:
        detail += "; " + ", ".join(problems)
    return LayerResult("G6", not problems, detail)


def _g7(snapshot: GateSnapshot) -> LayerResult:
    problems: list[str] = []
    if snapshot.map_publishers != 1:
        problems.append(f"publishers={snapshot.map_publishers} (need 1)")
    publishers = [normalize_node(name) for name in snapshot.map_publisher_nodes]
    if snapshot.map_publishers == 1:
        if len(publishers) != 1:
            problems.append(f"publisher nodes={publishers!r} (need exactly /slam_toolbox)")
        elif publishers[0] != SLAM_NODE:
            problems.append(f"publisher node={publishers[0]!r} (need {SLAM_NODE})")
    forbidden = sorted(
        {
            node
            for node in snapshot.node_names + snapshot.map_publisher_nodes
            if node_basename(node) in FORBIDDEN_MAP_NODES
        }
    )
    if forbidden:
        problems.append(f"forbidden localization/map nodes present: {forbidden}")
    detail = (
        f"count_publishers('/map')={snapshot.map_publishers}, "
        f"publishers={publishers}, forbidden={forbidden}"
    )
    return LayerResult("G7", not problems, detail)


def _g8(snapshot: GateSnapshot) -> LayerResult:
    return LayerResult(
        "G8",
        snapshot.tf_map_odom_base,
        f"map->odom->base_footprint resolvable={snapshot.tf_map_odom_base}",
    )


def _g9(snapshot: GateSnapshot) -> LayerResult:
    missing = [name for name in NAV2_LIFECYCLE_NODES if name not in snapshot.nav2_lifecycle]
    inactive = [
        f"{name}={snapshot.nav2_lifecycle.get(name)!r}"
        for name in NAV2_LIFECYCLE_NODES
        if name in snapshot.nav2_lifecycle
        and (snapshot.nav2_lifecycle.get(name) or "").lower() != "active"
    ]
    ok = not missing and not inactive
    detail = f"active={len(NAV2_LIFECYCLE_NODES) - len(missing) - len(inactive)}/10"
    if missing:
        detail += f", missing={missing}"
    if inactive:
        detail += f", inactive={inactive}"
    return LayerResult("G9", ok, detail)


def _g10(snapshot: GateSnapshot) -> LayerResult:
    return LayerResult(
        "G10",
        snapshot.navigate_to_pose_available,
        "navigate_to_pose server connectable="
        f"{snapshot.navigate_to_pose_available}; no goal sent by this gate",
    )


def _g11(snapshot: GateSnapshot) -> LayerResult:
    problems: list[str] = []
    if snapshot.zero_speed_window_s < ZERO_SPEED_WINDOW_S:
        problems.append(
            f"window={snapshot.zero_speed_window_s:.2f}s (need >= {ZERO_SPEED_WINDOW_S:.1f}s)"
        )
    if not (_finite(snapshot.odom_linear_max) and snapshot.odom_linear_max < ZERO_LINEAR_LIMIT):
        problems.append(f"linear max={snapshot.odom_linear_max} (need <{ZERO_LINEAR_LIMIT})")
    if not (_finite(snapshot.odom_angular_max) and snapshot.odom_angular_max < ZERO_ANGULAR_LIMIT):
        problems.append(f"angular max={snapshot.odom_angular_max} (need <{ZERO_ANGULAR_LIMIT})")
    if snapshot.cmd_vel_nonzero_seen:
        problems.append("nonzero command observed on /cmd_vel")
    detail = (
        f"window={snapshot.zero_speed_window_s:.2f}s, "
        f"linear_max={snapshot.odom_linear_max}, angular_max={snapshot.odom_angular_max}, "
        f"cmd_vel_nonzero={snapshot.cmd_vel_nonzero_seen}"
    )
    if problems:
        detail += "; " + ", ".join(problems)
    return LayerResult("G11", not problems, detail)


def _g12(snapshot: GateSnapshot) -> LayerResult:
    problems: list[str] = []
    if not snapshot.run_id:
        problems.append("run_id empty")
    if not snapshot.lock_held_by_this_run:
        problems.append("stack lock not held by this run")
    if not snapshot.run_token_registered:
        problems.append("run token not registered")
    if snapshot.launcher_instances != 1:
        problems.append(f"launcher instances={snapshot.launcher_instances} (need 1)")
    if snapshot.second_launcher_detected:
        problems.append("second launcher detected")
    detail = (
        f"run_id={snapshot.run_id!r}, lock={snapshot.lock_held_by_this_run}, "
        f"token={snapshot.run_token_registered}, launchers={snapshot.launcher_instances}, "
        f"second={snapshot.second_launcher_detected}"
    )
    if problems:
        detail += "; " + ", ".join(problems)
    return LayerResult("G12", not problems, detail)


EVALUATORS = {
    "G1": _g1,
    "G2": _g2,
    "G3": _g3,
    "G4": _g4,
    "G5": _g5,
    "G6": _g6,
    "G7": _g7,
    "G8": _g8,
    "G9": _g9,
    "G10": _g10,
    "G11": _g11,
    "G12": _g12,
}


def evaluate_gate(snapshot: GateSnapshot, phase: str = "all") -> GateResult:
    if phase not in PHASE_LAYERS:
        raise ValueError(f"unknown phase {phase!r}; choose from {sorted(PHASE_LAYERS)}")
    layers = [EVALUATORS[layer_id](snapshot) for layer_id in PHASE_LAYERS[phase]]
    failed = [layer.id for layer in layers if not layer.ok]
    ready = not failed
    return GateResult(
        phase=phase,
        status="READY" if ready else "FAIL",
        state="STANDBY" if ready and phase == "all" else None,
        layers=layers,
        failed=failed,
        run_id=snapshot.run_id,
        generated_utc=datetime.now(timezone.utc).isoformat(),
        notes=list(snapshot.notes),
    )


# ---------------------------------------------------------------------------
# snapshot JSON


def _map_from_dict(raw: Any) -> MapSnapshot | None:
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError("snapshot.map must be an object or null")
    allowed = set(MapSnapshot.__dataclass_fields__)
    return MapSnapshot(**{key: raw[key] for key in raw if key in allowed})


def snapshot_from_dict(raw: dict[str, Any]) -> GateSnapshot:
    if not isinstance(raw, dict):
        raise ValueError("snapshot must be a JSON object")
    allowed = set(GateSnapshot.__dataclass_fields__)
    values: dict[str, Any] = {}
    for key, value in raw.items():
        if key not in allowed:
            continue
        if key == "map":
            values[key] = _map_from_dict(value)
        else:
            values[key] = value
    return GateSnapshot(**values)


def load_snapshot(path: str | Path) -> GateSnapshot:
    with open(path, "r", encoding="utf-8") as handle:
        return snapshot_from_dict(json.load(handle))


def write_json(path: str | Path | None, payload: dict[str, Any]) -> None:
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if path is None:
        sys.stdout.write(text)
        return
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")


# ---------------------------------------------------------------------------
# live collector (used by W2.66-A4; not exercised by the A3 gate)


def _ancestor_pids() -> set[int]:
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


def _pgrep_matches(pattern: str) -> list[str]:
    """Matching process lines, excluding this gate and its ancestors."""
    excluded = _ancestor_pids()
    try:
        result = subprocess.run(
            ["pgrep", "-af", pattern],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    if result.returncode not in (0, 1):
        return []
    matches: list[str] = []
    for line in (result.stdout or "").splitlines():
        pid_text, _, _ = line.partition(" ")
        if pid_text.isdigit() and int(pid_text) not in excluded:
            matches.append(line)
    return matches


def _pgrep_count(pattern: str) -> int:
    """Count matching processes, excluding this gate and its ancestors."""
    return len(_pgrep_matches(pattern))


def _gz_model_count(name_fragment: str) -> int:
    try:
        result = subprocess.run(
            ["gz", "model", "--list"],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return 0
    if result.returncode != 0:
        return 0
    return sum(1 for line in result.stdout.splitlines() if name_fragment in line)


def _read_run_meta(run_dir: str | Path | None) -> dict[str, Any]:
    if not run_dir:
        return {}
    path = Path(run_dir) / "run_meta.json"
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _token_processes(token: str) -> list[tuple[int, str]]:
    token_bytes = f"W266_RUN_TOKEN={token}".encode()
    found: list[tuple[int, str]] = []
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return found
    for proc in proc_root.iterdir():
        if not proc.name.isdigit():
            continue
        try:
            environ = (proc / "environ").read_bytes().split(b"\0")
            if token_bytes not in environ:
                continue
            cmdline = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                "utf-8", "replace"
            )
        except OSError:
            continue
        found.append((int(proc.name), cmdline))
    return found


def _quaternion_angles(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """Return roll/pitch/yaw from a quaternion."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        return (math.nan, math.nan, math.nan)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def collect_snapshot(
    phase: str = "all",
    timeout_s: float = 180.0,
    run_id: str = "",
    run_dir: str | Path | None = None,
) -> GateSnapshot:
    """Collect a gate snapshot with the in-process rclpy API.

    Import failures are reported as notes and leave the corresponding layers
    failing; the gate never falls back to the ``ros2`` CLI for graph state.
    """
    snapshot = GateSnapshot(run_id=run_id)
    # G1 is about Gazebo server instances, not every ROS/stack process.
    gz_matches = _pgrep_matches("gz sim|gz_server")
    snapshot.gz_sim_count = len(gz_matches)
    snapshot.notes.append(f"gazebo matches={gz_matches}")
    snapshot.robot_entity_count = _gz_model_count("turtlebot3_waffle")
    meta = _read_run_meta(run_dir)
    token = os.environ.get("W266_RUN_TOKEN", "")
    snapshot.run_token_registered = bool(token and meta.get("run_token") == token)
    snapshot.lock_held_by_this_run = bool(
        meta.get("lock_path") == "/tmp/w260_stack.lock" and snapshot.run_token_registered
    )
    # The launcher sets W266_RUN_TOKEN after exec, so /proc/<launcher>/environ
    # does not contain it.  Count launcher command lines directly and use the
    # token only for the processes the launcher spawned.
    launchers: list[int] = []
    proc_root = Path("/proc")
    if proc_root.is_dir():
        for proc in proc_root.iterdir():
            if not proc.name.isdigit():
                continue
            try:
                cmdline = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                    "utf-8", "replace"
                )
            except OSError:
                continue
            if "w266_online_launcher.py" in cmdline:
                launchers.append(int(proc.name))
    if token:
        procs = _token_processes(token)
        supervisors = [pid for pid, cmd in procs if "w266_online_supervisor.py" in cmd]
        snapshot.launcher_instances = len(launchers)
        snapshot.second_launcher_detected = len(launchers) > 1 or len(supervisors) > 1
        snapshot.notes.append(
            f"token processes={len(procs)}, launchers={launchers}, supervisors={supervisors}"
        )
    else:
        snapshot.launcher_instances = len(launchers)
        snapshot.notes.append("W266_RUN_TOKEN absent; G12 must fail")
    if phase == "stack":
        return snapshot

    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import OccupancyGrid
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
        from tf2_ros import Buffer, TransformListener
        from lifecycle_msgs.srv import GetState
    except Exception as exc:  # pragma: no cover - only in a live ROS session
        snapshot.notes.append(f"rclpy import failed: {exc}")
        return snapshot

    rclpy.init()
    node = Node("w266_online_gate")
    counters = {"odom": 0, "scan": 0, "map": 0}
    map_sample = MapSnapshot()
    map_lock = {"updated": False}
    cmd_vel_nonzero = {"seen": False}
    zero = {"linear_max": 0.0, "angular_max": 0.0}
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    late_start = None

    def on_odom(msg: Any) -> None:
        counters["odom"] += 1
        now = time.monotonic()
        if late_start is not None and now >= late_start:
            linear = math.sqrt(msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2)
            angular = abs(msg.twist.twist.angular.z)
            zero["linear_max"] = max(zero["linear_max"], linear)
            zero["angular_max"] = max(zero["angular_max"], angular)

    def on_scan(_msg: Any) -> None:
        counters["scan"] += 1

    def on_cmd_vel(msg: Any) -> None:
        lin = msg.linear
        ang = msg.angular
        if max(abs(lin.x), abs(lin.y), abs(lin.z), abs(ang.x), abs(ang.y), abs(ang.z)) > 1e-6:
            cmd_vel_nonzero["seen"] = True

    def on_map(msg: Any) -> None:
        counters["map"] += 1
        origin = msg.info.origin
        roll, pitch, yaw = _quaternion_angles(
            origin.orientation.x,
            origin.orientation.y,
            origin.orientation.z,
            origin.orientation.w,
        )
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        map_sample.received = True
        map_sample.width = int(msg.info.width)
        map_sample.height = int(msg.info.height)
        map_sample.resolution = float(msg.info.resolution)
        map_sample.origin_x = float(origin.position.x)
        map_sample.origin_y = float(origin.position.y)
        map_sample.origin_yaw = yaw
        map_sample.origin_roll = roll
        map_sample.origin_pitch = pitch
        map_sample.frame_id = msg.header.frame_id
        map_sample.stamp_ns = stamp_ns
        map_lock["updated"] = True

    map_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(Odometry, "/odom", on_odom, 20)
    node.create_subscription(LaserScan, "/scan", on_scan, 10)
    node.create_subscription(OccupancyGrid, MAP_TOPIC, on_map, map_qos)
    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 20)

    def wait_for(predicate: Any, seconds: float) -> bool:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if predicate():
                return True
        return False

    # G3 window (map phase) or the shorter /odom warm-up (nav2 phase).
    start = time.monotonic()
    if phase in ("map", "all"):
        wait_for(
            lambda: counters["odom"] >= 5 and counters["scan"] >= 2 and map_lock["updated"],
            max(1.0, float(timeout_s)),
        )
    else:
        wait_for(lambda: counters["odom"] >= 5, max(1.0, float(timeout_s)))
    snapshot.sample_seconds = time.monotonic() - start

    # G5/G9 lifecycle states via in-process service clients.
    def lifecycle_state(node_name: str) -> str | None:
        client = node.create_client(GetState, f"/{node_name}/get_state")
        try:
            if not client.wait_for_service(timeout_sec=5.0):
                return None
            future = client.call_async(GetState.Request())
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and not future.done():
                rclpy.spin_once(node, timeout_sec=0.1)
            if not future.done() or future.result() is None:
                return None
            return str(future.result().current_state.label)
        except Exception:
            return None
        finally:
            try:
                node.destroy_client(client)
            except Exception:
                pass

    if phase in ("map", "all"):
        snapshot.slam_lifecycle = lifecycle_state("slam_toolbox")
    if phase in ("nav2", "all"):
        # Diagnostic only: distinguish "Nav2 is still starting" from "Nav2
        # never discovered the SLAM map frame".  These notes do not change G9.
        try:
            snapshot.notes.append(
                "nav2 pre-poll: map->base_footprint="
                f"{bool(tf_buffer.can_transform('base_footprint', 'map', Time()))}, "
                f"/tf publishers={node.count_publishers('/tf')}, "
                f"nodes={len(node.get_node_names_and_namespaces())}"
            )
        except Exception as exc:
            snapshot.notes.append(f"nav2 pre-poll diagnostic failed: {exc}")
        # The lifecycle manager configures and then activates the nodes; a
        # single sample taken while it is still bringing them up reports
        # "inactive" and used to fail G9 within a few seconds.  Poll until all
        # ten are active, bounded well inside the launcher's gate timeout.
        deadline = time.monotonic() + max(5.0, min(float(timeout_s) - 30.0, 210.0))
        states: dict[str, str] = {}
        while True:
            states = {
                name: (lifecycle_state(name) or "MISSING")
                for name in NAV2_LIFECYCLE_NODES
            }
            if all((value or "").lower() == "active" for value in states.values()):
                break
            if time.monotonic() >= deadline:
                break
            rclpy.spin_once(node, timeout_sec=1.0)
        snapshot.nav2_lifecycle = states
        try:
            snapshot.notes.append(
                "nav2 post-poll: map->base_footprint="
                f"{bool(tf_buffer.can_transform('base_footprint', 'map', Time()))}, "
                f"/tf publishers={node.count_publishers('/tf')}"
            )
        except Exception as exc:
            snapshot.notes.append(f"nav2 post-poll diagnostic failed: {exc}")

    if phase in ("nav2", "all"):
        # G10: connect an action client; never send a goal.
        try:
            action_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
            snapshot.navigate_to_pose_available = bool(
                action_client.wait_for_server(timeout_sec=10.0)
            )
            action_client.destroy()
        except Exception as exc:
            snapshot.notes.append(f"navigate_to_pose probe failed: {exc}")

    if phase in ("map", "all"):
        # G4/G8 TF checks.
        try:
            snapshot.tf_odom_base = bool(
                tf_buffer.can_transform("base_footprint", "odom", Time())
            )
            snapshot.tf_map_odom_base = bool(
                tf_buffer.can_transform("base_footprint", "map", Time())
            )
        except Exception as exc:
            snapshot.notes.append(f"TF lookup failed: {exc}")

        # G7.
        try:
            snapshot.map_publishers = int(node.count_publishers(MAP_TOPIC))
            infos = node.get_publishers_info_by_topic(MAP_TOPIC)
            snapshot.map_publisher_nodes = [
                normalize_node(
                    (info.node_namespace.rstrip("/") if info.node_namespace else "")
                    + "/"
                    + info.node_name
                )
                for info in infos
            ]
        except Exception as exc:
            snapshot.notes.append(f"publisher introspection failed: {exc}")
        try:
            namespaces_and_names = node.get_node_names_and_namespaces()
            snapshot.node_names = [
                normalize_node((ns.rstrip("/") if ns else "") + "/" + name)
                for name, ns in namespaces_and_names
            ]
        except Exception as exc:
            snapshot.notes.append(f"node list failed: {exc}")

    if phase in ("nav2", "all"):
        # G11: a fresh 2 s zero-speed window.
        late_start = time.monotonic()
        wait_for(lambda: False, ZERO_SPEED_WINDOW_S)
        snapshot.zero_speed_window_s = time.monotonic() - late_start
        snapshot.odom_linear_max = zero["linear_max"]
        snapshot.odom_angular_max = zero["angular_max"]
        snapshot.cmd_vel_nonzero_seen = cmd_vel_nonzero["seen"]
    snapshot.map = map_sample if map_sample.received else None
    snapshot.odom_count = int(counters["odom"])
    snapshot.scan_count = int(counters["scan"])
    snapshot.notes.append(
        f"map messages={counters['map']}, odom={counters['odom']}, scan={counters['scan']}"
    )

    node.destroy_node()
    rclpy.shutdown()
    return snapshot


# ---------------------------------------------------------------------------
# CLI


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=sorted(PHASE_LAYERS), default="all")
    parser.add_argument("--snapshot", default=None, help="recorded snapshot JSON")
    parser.add_argument("--out", default=None, help="gate result JSON")
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--run-id", default="")
    parser.add_argument("--run-dir", default=None)
    args = parser.parse_args(argv)

    if args.snapshot:
        snapshot = load_snapshot(args.snapshot)
        if args.run_id and not snapshot.run_id:
            snapshot.run_id = args.run_id
    else:
        snapshot = collect_snapshot(
            phase=args.phase,
            timeout_s=args.timeout,
            run_id=args.run_id,
            run_dir=args.run_dir,
        )
    result = evaluate_gate(snapshot, args.phase)
    write_json(args.out, result.to_dict())
    return 0 if result.ok else 8


if __name__ == "__main__":
    sys.exit(main())
