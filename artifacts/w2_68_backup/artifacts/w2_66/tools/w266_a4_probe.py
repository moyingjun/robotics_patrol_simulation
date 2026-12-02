#!/usr/bin/env python3
"""W2.66-A4 runtime observer.

Read-only rclpy probe used to produce O-03/O-05/O-10/O-11/O-12/O-15/O-17/O-18
measurements.  It subscribes to the live graph and writes JSONL plus a summary.
It publishes nothing, sends no goal and never writes the supervisor state.

One JSON object per line is written to ``<run_dir>/probe.jsonl``:

* ``map``       every real OccupancyGrid update, with map_id/metadata
* ``costmap``   every /global_costmap/costmap update
* ``tf``        map->base_footprint and map->odom samples
* ``odom``      throttled odometry samples
* ``lifecycle`` cached lifecycle states
* ``action``    navigate_to_pose status changes
* ``resource``  token-process RSS/CPU samples
"""

from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import w266_map_contract as contract  # noqa: E402

NAV2_NODES = (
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


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        return float("nan")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def map_fields(msg: Any, now_mono: float, now_sim: float | None) -> dict[str, Any]:
    origin = msg.info.origin
    yaw = yaw_from_quaternion(
        origin.orientation.x,
        origin.orientation.y,
        origin.orientation.z,
        origin.orientation.w,
    )
    stamp = msg.header.stamp
    info = contract.MapInfo(
        width=int(msg.info.width),
        height=int(msg.info.height),
        resolution=float(msg.info.resolution),
        origin_x=float(origin.position.x),
        origin_y=float(origin.position.y),
        origin_yaw=float(yaw),
        frame_id=str(msg.header.frame_id),
        stamp_ns=int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec),
    )
    data = tuple(int(value) for value in msg.data)
    return {
        "map_id": contract.compute_map_id(info, data),
        "width": info.width,
        "height": info.height,
        "resolution": info.resolution,
        "origin": [info.origin_x, info.origin_y, info.origin_yaw],
        "frame_id": info.frame_id,
        "stamp_ns": info.stamp_ns,
        "t_wall": round(now_mono, 4),
        "t_sim": round(now_sim, 4) if now_sim is not None else None,
        "classes": dict(Counter(contract.class_name(value) for value in data)),
    }


def token_processes(token: str) -> list[int]:
    needle = f"W266_RUN_TOKEN={token}".encode()
    pids: list[int] = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            env = (proc / "environ").read_bytes().split(b"\0")
            if needle in env:
                pids.append(int(proc.name))
        except OSError:
            continue
    return pids


def process_resources(pids: Sequence[int]) -> dict[str, Any]:
    rows: list[dict[str, Any]] = []
    for pid in pids:
        try:
            status = Path(f"/proc/{pid}/status").read_text(encoding="utf-8")
            stat = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8").split()
            cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(
                "utf-8", "replace"
            )[:180]
        except OSError:
            continue
        values: dict[str, str] = {}
        for line in status.splitlines():
            if ":" in line:
                key, value = line.split(":", 1)
                values[key.strip()] = value.strip()
        rows.append(
            {
                "pid": pid,
                "rss_kb": int(values.get("VmRSS", "0 kB").split()[0]),
                "threads": int(values.get("Threads", "0") or 0),
                "utime_ticks": int(stat[13]) if len(stat) > 13 else 0,
                "stime_ticks": int(stat[14]) if len(stat) > 14 else 0,
                "cmdline": cmdline,
            }
        )
    return {
        "total_rss_kb": sum(row["rss_kb"] for row in rows),
        "processes": rows,
    }


def run_probe(args: argparse.Namespace) -> int:  # pragma: no cover - live ROS path
    try:
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import Twist
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener
    except Exception as exc:
        print(json.dumps({"ok": False, "error": f"ROS import failed: {exc}"}))
        return 2

    run_dir = Path(args.run_dir).resolve()
    run_dir.mkdir(parents=True, exist_ok=True)
    jsonl_path = run_dir / "probe.jsonl"
    summary_path = run_dir / "probe_summary.json"
    stop_file = Path(args.stop_file) if args.stop_file else run_dir / "control" / "stop_probe"
    started_wall = time.monotonic()
    started_utc = utc_now()
    counters: Counter[str] = Counter()
    map_ids: list[str] = []
    map_intervals: list[float] = []
    costmap_ids: list[str] = []
    tf_samples: list[dict[str, Any]] = []
    tf_jumps: list[dict[str, Any]] = []
    lifecycle: dict[str, str] = {}
    action_statuses: list[dict[str, Any]] = []
    last_map_wall: float | None = None
    last_map_id: str | None = None
    last_costmap_id: str | None = None
    last_odom: dict[str, Any] | None = None
    first_odom: dict[str, Any] | None = None
    last_tf: dict[str, Any] | None = None
    cmd_nonzero_events = 0
    max_linear = 0.0
    max_angular = 0.0
    clock_values: list[float] = []
    last_resource = 0.0
    last_lifecycle_query = 0.0
    lifecycle_names = ("slam_toolbox",) + NAV2_NODES
    lifecycle_index = 0
    clients: dict[str, Any] = {}
    stop_reason = "duration"

    rclpy.init()
    node = Node("w266_a4_probe")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    TransformListener(buffer, node)
    handle = open(jsonl_path, "a", encoding="utf-8", buffering=1)

    def emit(kind: str, payload: dict[str, Any]) -> None:
        handle.write(json.dumps({"kind": kind, **payload}, ensure_ascii=False) + "\n")

    def sim_now() -> float | None:
        try:
            return node.get_clock().now().nanoseconds / 1e9
        except Exception:
            return None

    def on_map(msg: Any) -> None:
        nonlocal last_map_wall, last_map_id
        now = time.monotonic()
        fields = map_fields(msg, now, sim_now())
        counters["map"] += 1
        if fields["map_id"] != last_map_id:
            if last_map_wall is not None:
                map_intervals.append(round(now - last_map_wall, 3))
            last_map_wall = now
            last_map_id = fields["map_id"]
            map_ids.append(fields["map_id"])
        emit("map", fields)

    def on_costmap(msg: Any) -> None:
        nonlocal last_costmap_id
        fields = map_fields(msg, time.monotonic(), sim_now())
        counters["costmap"] += 1
        if fields["map_id"] != last_costmap_id:
            last_costmap_id = fields["map_id"]
            costmap_ids.append(fields["map_id"])
        emit("costmap", fields)

    def on_odom(msg: Any) -> None:
        nonlocal last_odom, first_odom, max_linear, max_angular
        linear = math.sqrt(msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2)
        angular = abs(msg.twist.twist.angular.z)
        max_linear = max(max_linear, linear)
        max_angular = max(max_angular, angular)
        row = {
            "t_wall": round(time.monotonic(), 4),
            "t_sim": round(sim_now() or 0.0, 4),
            "x": round(float(msg.pose.pose.position.x), 5),
            "y": round(float(msg.pose.pose.position.y), 5),
            "yaw": round(
                yaw_from_quaternion(
                    msg.pose.pose.orientation.x,
                    msg.pose.pose.orientation.y,
                    msg.pose.pose.orientation.z,
                    msg.pose.pose.orientation.w,
                ),
                5,
            ),
            "linear": round(linear, 5),
            "angular": round(angular, 5),
        }
        counters["odom"] += 1
        if first_odom is None:
            first_odom = row
        last_odom = row
        if counters["odom"] % 10 == 1:
            emit("odom", row)

    def on_scan(_msg: Any) -> None:
        counters["scan"] += 1

    def on_clock(msg: Any) -> None:
        counters["clock"] += 1
        value = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if len(clock_values) < 2 or value > clock_values[-1]:
            clock_values.append(value)
            if len(clock_values) > 200:
                clock_values.pop(0)

    def on_cmd_vel(msg: Any) -> None:
        nonlocal cmd_nonzero_events
        values = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        )
        if max(abs(float(value)) for value in values) > 1e-6:
            cmd_nonzero_events += 1
            emit("cmd_vel_nonzero", {"t_wall": round(time.monotonic(), 4), "values": list(values)})

    def on_action_status(msg: Any) -> None:
        statuses = [int(item.status) for item in msg.status_list]
        counters["action_status"] += 1
        row = {"t_wall": round(time.monotonic(), 4), "statuses": statuses}
        action_statuses.append(row)
        if len(action_statuses) > 200:
            action_statuses.pop(0)
        emit("action", row)

    map_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(OccupancyGrid, "/map", on_map, map_qos)
    node.create_subscription(OccupancyGrid, "/global_costmap/costmap", on_costmap, 5)
    node.create_subscription(Odometry, "/odom", on_odom, 20)
    node.create_subscription(LaserScan, "/scan", on_scan, 10)
    node.create_subscription(Clock, "/clock", on_clock, 10)
    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 20)
    node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", on_action_status, 10)

    def lifecycle_state(name: str) -> str | None:
        client = clients.get(name)
        if client is None:
            client = node.create_client(GetState, f"/{name}/get_state")
            clients[name] = client
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=0.01):
            return None
        try:
            future = client.call_async(GetState.Request())
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline and not future.done():
                rclpy.spin_once(node, timeout_sec=0.01)
            if not future.done() or future.result() is None:
                return None
            return str(future.result().current_state.label)
        except Exception:
            return None

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if args.duration > 0 and now - started_wall >= args.duration:
                stop_reason = "duration"
                break
            if stop_file.exists():
                stop_reason = "stop_file"
                break

            if now - last_lifecycle_query >= args.lifecycle_interval:
                last_lifecycle_query = now
                name = lifecycle_names[lifecycle_index % len(lifecycle_names)]
                lifecycle_index += 1
                state = lifecycle_state(name)
                if state is not None:
                    lifecycle[name] = state
                    emit("lifecycle", {"t_wall": round(now, 4), "node": name, "state": state})

            try:
                map_tf = buffer.lookup_transform("map", "base_footprint", Time())
                odom_tf = buffer.lookup_transform("map", "odom", Time())
                map_t = map_tf.transform.translation
                map_q = map_tf.transform.rotation
                odom_t = odom_tf.transform.translation
                h = math.hypot(map_t.x, map_t.y)
                row = {
                    "t_wall": round(now, 4),
                    "t_sim": round(sim_now() or 0.0, 4),
                    "map_x": round(float(map_t.x), 5),
                    "map_y": round(float(map_t.y), 5),
                    "map_yaw": round(yaw_from_quaternion(map_q.x, map_q.y, map_q.z, map_q.w), 5),
                    "map_odom_x": round(float(odom_t.x), 5),
                    "map_odom_y": round(float(odom_t.y), 5),
                    "map_odom_norm": round(h, 5),
                }
                tf_samples.append(row)
                if len(tf_samples) > 2000:
                    tf_samples.pop(0)
                if last_tf is not None:
                    dt = now - last_tf["t_wall"]
                    dist = math.hypot(row["map_x"] - last_tf["map_x"], row["map_y"] - last_tf["map_y"])
                    dyaw = abs(row["map_yaw"] - last_tf["map_yaw"])
                    dyaw = min(dyaw, 2 * math.pi - dyaw) if math.isfinite(dyaw) else 0.0
                    if dt > 0 and (dist / dt > 0.60 or dyaw / dt > 0.35):
                        jump = {
                            "t_wall": round(now, 4),
                            "dt_s": round(dt, 3),
                            "distance_m": round(dist, 4),
                            "dyaw_rad": round(dyaw, 4),
                        }
                        tf_jumps.append(jump)
                        emit("tf_jump", jump)
                last_tf = row
                if counters["tf"] % 5 == 1:
                    emit("tf", row)
                counters["tf"] += 1
            except Exception:
                counters["tf_unresolved"] += 1

            if now - last_resource >= 5.0:
                last_resource = now
                token = os.environ.get("W266_RUN_TOKEN", "")
                if token:
                    resources = process_resources(token_processes(token))
                    emit("resource", {"t_wall": round(now, 4), **resources})
                    counters["resource"] += 1
    except KeyboardInterrupt:
        stop_reason = "keyboard_interrupt"
    finally:
        handle.close()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass

    def stats(values: list[float]) -> dict[str, Any]:
        if not values:
            return {"count": 0}
        ordered = sorted(values)
        return {
            "count": len(ordered),
            "min": ordered[0],
            "median": round(statistics.median(ordered), 3),
            "max": ordered[-1],
            "mean": round(sum(ordered) / len(ordered), 3),
        }

    summary = {
        "schema": "w266-a4-probe/1",
        "started_at": started_utc,
        "ended_at": utc_now(),
        "duration_s": round(time.monotonic() - started_wall, 3),
        "stop_reason": stop_reason,
        "counts": dict(counters),
        "map_ids": map_ids,
        "map_update_intervals_s": stats(map_intervals),
        "costmap_ids": costmap_ids,
        "tf_samples": len(tf_samples),
        "tf_jumps": tf_jumps,
        "lifecycle_last": {name: lifecycle.get(name, "MISSING") for name in lifecycle_names},
        "action_status_tail": action_statuses[-20:],
        "cmd_vel_nonzero_events": cmd_nonzero_events,
        "odom_first": first_odom,
        "odom_last": last_odom,
        "odom_displacement_m": (
            round(math.hypot(last_odom["x"] - first_odom["x"], last_odom["y"] - first_odom["y"]), 5)
            if first_odom and last_odom else None
        ),
        "max_linear_mps": round(max_linear, 5),
        "max_angular_radps": round(max_angular, 5),
        "clock_first": clock_values[0] if clock_values else None,
        "clock_last": clock_values[-1] if clock_values else None,
        "clock_advanced": bool(len(clock_values) > 1 and clock_values[-1] > clock_values[0]),
    }
    summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({"ok": True, "summary": str(summary_path)}, ensure_ascii=False))
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--stop-file", default=None)
    parser.add_argument("--lifecycle-interval", type=float, default=0.4)
    args = parser.parse_args(argv)
    if args.duration < 0:
        parser.error("--duration must be >= 0")
    return run_probe(args)


if __name__ == "__main__":
    sys.exit(main())
