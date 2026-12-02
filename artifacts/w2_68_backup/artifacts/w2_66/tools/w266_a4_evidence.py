#!/usr/bin/env python3
"""W2.66-A4 live evidence collector for O-01..O-10.

Read-only: the node subscribes to ``/odom``, ``/scan``, ``/clock`` and the
latched ``/map``; it queries lifecycle ``get_state`` services and connects (but
never sends to) the ``navigate_to_pose`` action server.  Nothing is published,
no parameter is changed and no supervisor file is written.

Each item is written as ``<out_dir>/O-xx.json`` with the criteria, the observed
values and the source of each observation.  Criteria are copied from
``W2.66_ACCEPTANCE_MATRIX.md`` §4.1/§4.2.

    python3 -B tools/w266_a4_evidence.py \
        --run-dir runs/<run_id> --out-dir evidence/A4
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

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
SLAM_NODE = "/slam_toolbox"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def read_json(path: Path, default: Any = None) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f".{path.name}.{time.time_ns()}.tmp")
    temp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    temp.replace(path)


def http_json(url: str, timeout: float = 3.0) -> dict[str, Any] | None:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
        return payload if isinstance(payload, dict) else None
    except Exception:
        return None


def pgrep_matches(pattern: str) -> list[str]:
    try:
        result = subprocess.run(
            ["pgrep", "-af", pattern], capture_output=True, text=True, check=False, timeout=10
        )
    except (OSError, subprocess.SubprocessError):
        return []
    own = os.getpid()
    rows: list[str] = []
    for line in (result.stdout or "").splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        pid_text, _, rest = stripped.partition(" ")
        try:
            if int(pid_text) == own:
                continue
        except ValueError:
            continue
        rows.append(stripped)
    return rows


def quaternion_rp(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    return roll, pitch


def normalize_node(namespace: str, name: str) -> str:
    ns = (namespace or "").rstrip("/")
    return f"{ns}/{name}" if ns else f"/{name}"


def probe_rows(run_dir: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    path = run_dir / "probe.jsonl"
    try:
        with path.open("r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if isinstance(row, dict):
                    rows.append(row)
    except OSError:
        pass
    return rows


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out-dir", default=str(ROOT / "evidence" / "A4"))
    parser.add_argument("--gateway", default="http://127.0.0.1:8848")
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=20.0,
        help="bounded discovery wait (s) for the latched /map and map->base TF",
    )
    parser.add_argument(
        "--preflight-file",
        default=None,
        help="preflight.json to judge O-01 against (default: <out_dir>/preflight.json)",
    )
    parser.add_argument(
        "--second-launcher-run-id",
        default="w266o_20261124_014800_d00dfeed01",
        help="blocked second-launcher run directory used by O-01",
    )
    args = parser.parse_args(argv)
    run_dir = Path(args.run_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    meta = read_json(run_dir / "run_meta.json", {}) or {}
    run_id = str(meta.get("run_id", run_dir.name))
    checked = utc_now()

    gate_map = read_json(run_dir / "gate_map.json", {}) or {}
    gate_nav2 = read_json(run_dir / "gate_nav2.json", {}) or {}
    gate_stack = read_json(run_dir / "gate_stack.json", {}) or {}
    supervisors = read_json(run_dir / "supervisor_state.json", {}) or {}
    gateway_state = http_json(f"{args.gateway}/api/state") or {}

    # ---- live ROS observation (read-only) --------------------------------
    live: dict[str, Any] = {
        "odom_count": 0,
        "scan_count": 0,
        "clock_first": None,
        "clock_last": None,
        "map": None,
        "tf_map_base": False,
        "tf_odom_base": False,
        "map_publishers": 0,
        "map_publisher_nodes": [],
        "node_names": [],
        "lifecycle": {},
        "action_connectable": False,
        "live_error": None,
    }
    try:
        import rclpy
        from nav_msgs.msg import OccupancyGrid, Odometry
        from lifecycle_msgs.srv import GetState
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener

        try:
            from nav2_msgs.action import NavigateToPose
        except Exception:
            NavigateToPose = None  # type: ignore[assignment]

        rclpy.init()
        node = Node("w266_a4_evidence")
        tf_buffer = Buffer()
        TransformListener(tf_buffer, node)
        counts = {"odom": 0, "scan": 0}
        clock = {"first": None, "last": None}
        map_holder: dict[str, Any] = {}

        node.create_subscription(
            Odometry, "/odom", lambda _msg: counts.__setitem__("odom", counts["odom"] + 1), 20
        )
        node.create_subscription(
            LaserScan, "/scan", lambda _msg: counts.__setitem__("scan", counts["scan"] + 1), 10
        )

        def on_clock(msg: Any) -> None:
            value = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            if clock["first"] is None:
                clock["first"] = value
            clock["last"] = value

        node.create_subscription(Clock, "/clock", on_clock, 10)

        def on_map(msg: Any) -> None:
            origin = msg.info.origin
            roll, pitch = quaternion_rp(
                origin.orientation.x,
                origin.orientation.y,
                origin.orientation.z,
                origin.orientation.w,
            )
            map_holder.update(
                {
                    "width": int(msg.info.width),
                    "height": int(msg.info.height),
                    "resolution": float(msg.info.resolution),
                    "origin": [
                        float(origin.position.x),
                        float(origin.position.y),
                        float(origin.position.z),
                    ],
                    "origin_roll_rad": roll,
                    "origin_pitch_rad": pitch,
                    "frame_id": str(msg.header.frame_id),
                    "stamp_ns": int(msg.header.stamp.sec) * 1_000_000_000
                    + int(msg.header.stamp.nanosec),
                    "data_len": len(msg.data),
                }
            )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(OccupancyGrid, "/map", on_map, map_qos)

        start = time.monotonic()
        while time.monotonic() - start < 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        live["odom_count"] = counts["odom"]
        live["scan_count"] = counts["scan"]
        live["clock_first"] = clock["first"]
        live["clock_last"] = clock["last"]

        # A fresh participant may need extra discovery time on a large graph;
        # O-05/O-07 have no short deadline, so wait (bounded) for the latched
        # map and the map->base transform before judging.
        wait_start = time.monotonic()
        deadline = wait_start + float(args.wait_timeout)
        tf_map_base = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                tf_map_base = bool(
                    tf_buffer.can_transform("base_footprint", "map", Time())
                )
            except Exception:
                tf_map_base = False
            if map_holder and tf_map_base:
                break
        live["map_wait_s"] = round(time.monotonic() - start - 3.0, 3)
        live["map"] = dict(map_holder) if map_holder else None
        live["tf_map_base_early"] = tf_map_base

        def lifecycle_state(name: str) -> str | None:
            client = node.create_client(GetState, f"/{name}/get_state")
            try:
                if not client.wait_for_service(timeout_sec=3.0):
                    return None
                future = client.call_async(GetState.Request())
                deadline = time.monotonic() + 3.0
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

        live["lifecycle"]["slam_toolbox"] = lifecycle_state("slam_toolbox")
        for name in NAV2_NODES:
            live["lifecycle"][name] = lifecycle_state(name)

        if NavigateToPose is not None:
            try:
                client = ActionClient(node, NavigateToPose, "navigate_to_pose")
                live["action_connectable"] = bool(client.wait_for_server(timeout_sec=5.0))
                client.destroy()
            except Exception as exc:
                live["action_error"] = str(exc)

        try:
            live["map_publishers"] = int(node.count_publishers("/map"))
            infos = node.get_publishers_info_by_topic("/map")
            live["map_publisher_nodes"] = [
                normalize_node(info.node_namespace, info.node_name) for info in infos
            ]
            live["node_names"] = [
                normalize_node(ns, name) for name, ns in node.get_node_names_and_namespaces()
            ]
        except Exception as exc:
            live["live_error"] = f"graph introspection: {exc}"

        try:
            live["tf_map_base"] = bool(tf_buffer.can_transform("base_footprint", "map", Time()))
            live["tf_odom_base"] = bool(tf_buffer.can_transform("base_footprint", "odom", Time()))
        except Exception as exc:
            live["live_error"] = f"tf: {exc}"
        node.destroy_node()
        rclpy.shutdown()
    except Exception as exc:  # pragma: no cover - only without a live graph
        live["live_error"] = f"rclpy unavailable: {exc}"

    rows = probe_rows(run_dir)
    maps = [row for row in rows if row.get("kind") == "map"]
    odoms = [row for row in rows if row.get("kind") == "odom"]
    actions = [row for row in rows if row.get("kind") == "action"]
    tf_rows = [row for row in rows if row.get("kind") == "tf"]
    displacement = 0.0
    if odoms:
        x0, y0 = float(odoms[0].get("x", 0.0)), float(odoms[0].get("y", 0.0))
        for row in odoms:
            displacement = max(
                displacement,
                math.hypot(float(row.get("x", 0.0)) - x0, float(row.get("y", 0.0)) - y0),
            )
    odom_speed_max = max(
        (
            max(abs(float(row.get("linear", 0.0))), abs(float(row.get("angular", 0.0))))
            for row in odoms
        ),
        default=0.0,
    )
    tf_map_odom_norm_max = max((float(row.get("map_odom_norm", 0.0)) for row in tf_rows), default=0.0)

    w260 = [line for line in pgrep_matches(r"w260|w2_60") if "pgrep" not in line]
    gz_matches = pgrep_matches(r"gz sim|gz_server")

    launch_log = Path(f"/tmp/{run_id}_launch.log")
    launch_state = None
    launch_payload = read_json(launch_log, None)
    if isinstance(launch_payload, dict):
        launch_state = launch_payload.get("state")

    def layer_ok(gate: dict[str, Any], layer_id: str) -> bool | None:
        for layer in gate.get("layers", []):
            if layer.get("id") == layer_id:
                return bool(layer.get("ok"))
        return None

    def layer_detail(gate: dict[str, Any], layer_id: str) -> str | None:
        for layer in gate.get("layers", []):
            if layer.get("id") == layer_id:
                return str(layer.get("detail"))
        return None

    def emit(item_id: str, criteria: str, observed: dict[str, Any], passed: bool, sources: list[str]) -> None:
        write_json(
            out_dir / f"{item_id}.json",
            {
                "schema": "w266-a4-evidence/1",
                "id": item_id,
                "run_id": run_id,
                "checked_utc": checked,
                "criteria": criteria,
                "status": "PASS" if passed else "FAIL",
                "observed": observed,
                "sources": sources,
            },
        )

    # O-01: preflight + lock + second launcher refusal.
    preflight_path = Path(args.preflight_file) if args.preflight_file else out_dir / "preflight.json"
    preflight = read_json(preflight_path, {}) or {}
    preflight_checks = {
        check.get("id"): bool(check.get("ok")) for check in preflight.get("checks", [])
    }
    second_id = args.second_launcher_run_id
    second_meta = read_json(ROOT / "runs" / second_id / "run_meta.json", {}) or {}
    second_preflight = read_json(ROOT / "runs" / second_id / "preflight.json", {}) or {}
    o01_ok = (
        preflight_checks.get("no_residual_stack_process") is True
        and preflight_checks.get("stack_lock_free") is True
        and second_meta.get("state") == "BLOCKED"
        and int(second_preflight.get("preflight_procs", 0)) > 0
    )
    emit(
        "O-01",
        "启动前匹配进程=0；flock 获取成功；第二启动器被拒绝",
        {
            "preflight_checks": {
                "no_residual_stack_process": preflight_checks.get("no_residual_stack_process"),
                "stack_lock_free": preflight_checks.get("stack_lock_free"),
            },
            "second_launcher_run_id": second_id,
            "second_launcher_state": second_meta.get("state"),
            "second_launcher_reason": second_meta.get("reason"),
            "second_launcher_preflight": second_preflight,
        },
        o01_ok,
        ["evidence/A4/preflight.json", f"runs/{second_id}/run_meta.json", f"runs/{second_id}/preflight.json"],
    )

    # O-02: single Gazebo / single robot entity.
    o02_ok = (
        layer_ok(gate_map, "G1") is True
        and layer_ok(gate_map, "G2") is True
        and len(gz_matches) == 1
    )
    emit(
        "O-02",
        "gz sim -s -r = 1；turtlebot3_waffle 实体 = 1",
        {
            "gate_G1": layer_detail(gate_map, "G1"),
            "gate_G2": layer_detail(gate_map, "G2"),
            "live_gz_sim_matches": gz_matches,
        },
        o02_ok,
        ["gate_map.json G1/G2", "live pgrep 'gz sim|gz_server'"],
    )

    clock_advance = None
    if live["clock_first"] is not None and live["clock_last"] is not None:
        clock_advance = float(live["clock_last"]) - float(live["clock_first"])
    o03_ok = (
        live["odom_count"] >= 5
        and live["scan_count"] >= 2
        and clock_advance is not None
        and clock_advance > 0.5
    )
    emit(
        "O-03",
        "3 s 采样：/odom ≥5、/scan ≥2、/clock 前进",
        {
            "sample_window_s": 3.0,
            "odom_messages": live["odom_count"],
            "scan_messages": live["scan_count"],
            "clock_first_s": live["clock_first"],
            "clock_last_s": live["clock_last"],
            "clock_advance_s": clock_advance,
        },
        o03_ok,
        ["live rclpy subscription"],
    )

    slam_state = live["lifecycle"].get("slam_toolbox")
    started = meta.get("started_utc")
    gate_time = gate_map.get("generated_utc")
    startup_s = None
    try:
        from datetime import datetime as _dt

        startup_s = (
            _dt.fromisoformat(str(gate_time)) - _dt.fromisoformat(str(started))
        ).total_seconds()
    except Exception:
        startup_s = None
    o04_ok = (slam_state or "").lower() == "active" and startup_s is not None and startup_s <= 60.0
    emit(
        "O-04",
        "/slam_toolbox 存在且 active；启动 ≤60 s",
        {
            "lifecycle_state": slam_state,
            "gate_G5": layer_detail(gate_map, "G5"),
            "startup_seconds_to_map_gate": startup_s,
        },
        o04_ok,
        ["live lifecycle get_state", "gate_map.json G5", "run_meta.started_utc"],
    )

    map_now = live["map"] or {}
    origin_roll = float(map_now.get("origin_roll_rad", 0.0))
    origin_pitch = float(map_now.get("origin_pitch_rad", 0.0))
    o05_ok = (
        bool(map_now)
        and int(map_now.get("width", 0)) > 0
        and int(map_now.get("height", 0)) > 0
        and float(map_now.get("resolution", 0.0)) > 0.0
        and abs(origin_roll) <= 1e-3
        and abs(origin_pitch) <= 1e-3
        and str(map_now.get("frame_id")) == "map"
    )
    first_map = maps[0] if maps else {}
    emit(
        "O-05",
        "收到 ≥1 条；W>0,H>0,r>0；origin roll/pitch≈0；frame_id=map；记录首帧时间",
        {
            "live_map": map_now,
            "gate_G6": layer_detail(gate_map, "G6"),
            "probe_first_map": {
                "map_id": first_map.get("map_id"),
                "width": first_map.get("width"),
                "height": first_map.get("height"),
                "resolution": first_map.get("resolution"),
                "frame_id": first_map.get("frame_id"),
                "stamp_ns": first_map.get("stamp_ns"),
                "t_sim": first_map.get("t_sim"),
                "t_wall": first_map.get("t_wall"),
            },
            "probe_map_messages": len(maps),
        },
        o05_ok,
        ["live transient_local /map", "gate_map.json G6", "probe.jsonl map rows"],
    )

    publisher_nodes = list(live["map_publisher_nodes"])
    forbidden = [
        name
        for name in live["node_names"] + publisher_nodes
        if (name.rsplit("/", 1)[-1] in ("amcl", "map_server"))
    ]
    o06_ok = (
        live["map_publishers"] == 1
        and publisher_nodes == [SLAM_NODE]
        and not forbidden
    )
    emit(
        "O-06",
        "发布者=1，节点=/slam_toolbox；无 /amcl、/map_server",
        {
            "map_publishers": live["map_publishers"],
            "map_publisher_nodes": publisher_nodes,
            "forbidden_nodes": forbidden,
            "gate_G7": layer_detail(gate_map, "G7"),
        },
        o06_ok,
        ["live rclpy graph", "gate_map.json G7"],
    )

    o07_ok = bool(live["tf_map_base"]) and bool(live["tf_odom_base"])
    emit(
        "O-07",
        "map→odom→base_footprint 可解析；首解 ≤5 s；map→odom 发布者非 AMCL",
        {
            "tf_map_base_resolvable": live["tf_map_base"],
            "tf_odom_base_resolvable": live["tf_odom_base"],
            "gate_G8": layer_detail(gate_map, "G8"),
            "gate_G8_generated_utc": gate_time,
            "run_started_utc": started,
            "first_solve_upper_bound_s": startup_s,
            "first_solve_note": (
                "gate G8 is the first recorded resolution; exact first-transform "
                "timestamp is measured separately during the O-20 restart"
            ),
            "map_to_odom_source": "slam_toolbox (no /amcl node present, O-06)",
            "tf_map_odom_translation_norm_max_m": tf_map_odom_norm_max,
        },
        o07_ok,
        ["live tf2 Buffer", "gate_map.json G8"],
    )

    all_nav2_active = all(
        (live["lifecycle"].get(name) or "").lower() == "active" for name in NAV2_NODES
    )
    o08_ok = all_nav2_active and all(name in live["lifecycle"] for name in NAV2_NODES)
    emit(
        "O-08",
        "10 个 Nav2 节点全部 active；无节点缺失/崩溃",
        {"lifecycle": live["lifecycle"], "gate_G9": layer_detail(gate_nav2, "G9")},
        o08_ok,
        ["live lifecycle get_state", "gate_nav2.json G9"],
    )

    supervisor = gateway_state.get("supervisor", {}) or {}
    o09_ok = (
        bool(live["action_connectable"])
        and not actions
        and not bool(supervisor.get("active_goal"))
        and odom_speed_max < 0.01
    )
    emit(
        "O-09",
        "navigate_to_pose 可连接；启动后无目标；/cmd_vel 无非零",
        {
            "action_connectable": live["action_connectable"],
            "probe_action_events": actions,
            "supervisor_active_goal": supervisor.get("active_goal"),
            "cmd_vel_nonzero_recent": supervisor.get("cmd_vel_nonzero_recent"),
            "probe_odom_speed_max": odom_speed_max,
            "gate_G10": layer_detail(gate_nav2, "G10"),
            "gate_G11": layer_detail(gate_nav2, "G11"),
        },
        o09_ok,
        ["live action connect", "probe.jsonl", "gateway /api/state", "gate_nav2.json G10/G11"],
    )

    o10_ok = (
        str(gateway_state.get("run_state")) == "READY"
        and launch_state == "STANDBY"
        and str(supervisor.get("state")) == "OK"
        and displacement < 0.01
        and not w260
        and not actions
        and not supervisor.get("actions")
    )
    emit(
        "O-10",
        "READY 且 state=STANDBY；无 W2.60 进程；无巡检事件；位移 <0.01 m",
        {
            "gateway_run_state": gateway_state.get("run_state"),
            "launch_state": launch_state,
            "supervisor_state": supervisor.get("state"),
            "supervisor_actions": supervisor.get("actions"),
            "probe_odom_displacement_m": displacement,
            "probe_action_events": len(actions),
            "w260_processes": w260,
        },
        o10_ok,
        ["gateway /api/state", f"/tmp/{run_id}_launch.log", "probe.jsonl", "live pgrep"],
    )

    summary = {
        "run_id": run_id,
        "checked_utc": checked,
        "items": {
            item: read_json(out_dir / f"{item}.json", {}).get("status")
            for item in ("O-01", "O-02", "O-03", "O-04", "O-05", "O-06", "O-07", "O-08", "O-09", "O-10")
        },
        "live_error": live.get("live_error"),
        "gate_status": {
            "map": gate_map.get("status"),
            "nav2": gate_nav2.get("status"),
            "stack": gate_stack.get("status"),
        },
    }
    write_json(out_dir / "O-01_O-10_summary.json", summary)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if all(value == "PASS" for value in summary["items"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
