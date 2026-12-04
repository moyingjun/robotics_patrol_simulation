#!/usr/bin/env python3
"""W2.66-A4 operator STOP / staged teardown.

Reads the run token from ``<run_dir>/run_meta.json``, optionally cancels the
active NavigateToPose goal and waits for a zero-speed window, then stops only
the processes carrying this run's token:

    SIGINT -> 10 s -> SIGTERM -> 10 s -> SIGKILL -> 10 s

Every level is checked once per second.  No process-name-wide kill is used and
no FastDDS semaphore is deleted.  The tool records ``post_teardown_procs`` and
port/lock release facts in ``<run_dir>/teardown.json``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import w266_online_launcher as launcher  # noqa: E402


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


def cancel_active_goal(timeout_s: float) -> dict[str, Any]:
    """Cancel the current NavigateToPose goal through the standard action service."""
    try:
        import rclpy
        from action_msgs.msg import GoalStatus, GoalStatusArray
        from action_msgs.srv import CancelGoal
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.parameter import Parameter
    except Exception as exc:
        return {"ok": False, "error": f"ROS import failed: {exc}"}

    rclpy.init()
    node = Node("w266_stop_stack")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    state = {
        "statuses": [],
        "last_status": None,
        "zero_window": 0.0,
        "last_zero_start": None,
        "linear_max": 0.0,
        "angular_max": 0.0,
    }

    def on_status(msg: Any) -> None:
        state["last_status"] = msg
        state["statuses"] = [
            {
                "status": int(item.status),
                "goal_id": [int(item.goal_info.goal_id.uuid[0]), int(item.goal_info.goal_id.uuid[-1])],
            }
            for item in msg.status_list
        ]

    def on_odom(msg: Any) -> None:
        linear = math.sqrt(msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2)
        angular = abs(msg.twist.twist.angular.z)
        state["linear_max"] = max(state["linear_max"], linear)
        state["angular_max"] = max(state["angular_max"], angular)
        if linear < 0.01 and angular < 0.02:
            if state["last_zero_start"] is None:
                state["last_zero_start"] = time.monotonic()
            state["zero_window"] = time.monotonic() - state["last_zero_start"]
        else:
            state["last_zero_start"] = None
            state["zero_window"] = 0.0

    node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", on_status, 10)
    node.create_subscription(Odometry, "/odom", on_odom, 20)
    cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
    result: dict[str, Any] = {"ok": False, "cancelled": 0, "active_before": None}
    try:
        deadline = time.monotonic() + max(1.0, timeout_s)
        # Give the subscriptions a moment to receive the current goal status.
        spin_until = time.monotonic() + 2.0
        while time.monotonic() < spin_until:
            rclpy.spin_once(node, timeout_sec=0.1)
        active = [
            item for item in (state["last_status"].status_list if state["last_status"] else [])
            if int(item.status) in (
                GoalStatus.STATUS_ACCEPTED,
                GoalStatus.STATUS_EXECUTING,
                GoalStatus.STATUS_CANCELING,
            )
        ]
        result["active_before"] = len(active)
        if not active:
            result.update({"ok": True, "detail": "no active goal at operator STOP"})
            return result
        if not cancel_client.wait_for_service(timeout_sec=5.0):
            result["error"] = "cancel service unavailable"
            return result
        for item in active:
            request = CancelGoal.Request()
            request.goal_info = item.goal_info
            future = cancel_client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                result["cancelled"] += 1
        # Wait for no active goal, then a fresh 2 s zero-speed window.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            statuses = state["last_status"].status_list if state["last_status"] else []
            still_active = any(
                int(item.status) in (
                    GoalStatus.STATUS_ACCEPTED,
                    GoalStatus.STATUS_EXECUTING,
                    GoalStatus.STATUS_CANCELING,
                )
                for item in statuses
            )
            if not still_active and state["zero_window"] >= 2.0:
                result.update(
                    {
                        "ok": True,
                        "detail": "goal cancelled and zero-speed window observed",
                        "zero_speed_window_s": round(state["zero_window"], 3),
                        "odom_linear_max": round(state["linear_max"], 5),
                        "odom_angular_max": round(state["angular_max"], 5),
                    }
                )
                return result
        result.update(
            {
                "error": "timeout waiting for cancellation + zero speed",
                "statuses": state["statuses"],
                "zero_speed_window_s": round(state["zero_window"], 3),
                "odom_linear_max": round(state["linear_max"], 5),
                "odom_angular_max": round(state["angular_max"], 5),
            }
        )
        return result
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--cancel-goal", action="store_true")
    parser.add_argument("--cancel-timeout", type=float, default=20.0)
    parser.add_argument("--no-teardown", action="store_true", help="observe only; do not signal")
    args = parser.parse_args(argv)
    run_dir = Path(args.run_dir).resolve()
    meta = read_json(run_dir / "run_meta.json", {})
    token = str(meta.get("run_token", ""))
    if not token:
        print(json.dumps({"ok": False, "error": "run_meta.json has no run_token"}))
        return 2
    started = utc_now()
    cancel_result = None
    if args.cancel_goal:
        cancel_result = cancel_active_goal(args.cancel_timeout)
    if args.no_teardown:
        payload = {"ok": True, "cancel": cancel_result, "teardown": None}
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0
    record = launcher.staged_stop(token)
    token_left = launcher.owned_pids(token, launcher.proc_table())
    residual = launcher.preflight_count()
    port_free = not launcher.port_in_use(8848)
    ok = not token_left and residual == 0 and port_free
    payload = {
        "schema": "w266-teardown/1",
        "started_at": started,
        "ended_at": utc_now(),
        "run_id": meta.get("run_id"),
        "run_token": token,
        "cancel": cancel_result,
        "stages": record.attempts,
        "remaining_token_pids": record.remaining,
        "post_teardown_procs": residual,
        "token_processes_after": token_left,
        "port_8848_free": port_free,
        "semaphores_deleted": False,
        "duration_s": round(record.duration_s, 3),
        "ok": ok,
    }
    write_json(run_dir / "teardown.json", payload)
    meta.update(
        {
            "state": "STOPPED" if ok else "STOP_INCOMPLETE",
            "stopped_utc": utc_now(),
            "post_teardown_procs": residual,
        }
    )
    write_json(run_dir / "run_meta.json", meta if isinstance(meta, dict) else {})
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0 if ok else 8


if __name__ == "__main__":
    sys.exit(main())
