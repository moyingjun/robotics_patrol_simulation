#!/usr/bin/env python3
"""Controlled A4 navigation goal tool.

Only W2.66-A4 acceptance O-11/O-13/O-14 use this tool.  The launcher never
invokes it and never sends a goal.  It sends exactly one ``NavigateToPose``
(or one ``ComputePathToPose`` with ``--plan-only``) and exits.

This is not an inspection/patrol feature and it is not a general navigation
API; it has no loop, no waypoint list and no automatic retry.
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


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def write_payload(path: str | None, payload: dict[str, Any]) -> None:
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    print(text, end="")


def run(args: argparse.Namespace) -> int:  # pragma: no cover - live ROS path
    try:
        import rclpy
        from nav2_msgs.action import ComputePathToPose, NavigateToPose
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.parameter import Parameter
    except Exception as exc:
        write_payload(args.result_json, {"ok": False, "error": f"ROS import failed: {exc}"})
        return 2

    rclpy.init()
    node = Node("w266_send_goal")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    action_name = "compute_path_to_pose" if args.plan_only else "navigate_to_pose"
    action_type = ComputePathToPose if args.plan_only else NavigateToPose
    client = ActionClient(node, action_type, action_name)
    started = utc_now()
    payload: dict[str, Any] = {
        "schema": "w266-send-goal/1",
        "started_at": started,
        "action": action_name,
        "mode": "plan_only" if args.plan_only else "navigate",
        "goal": {"frame_id": "map", "x": args.x, "y": args.y, "yaw": args.yaw},
        "ok": False,
    }
    try:
        if not client.wait_for_server(timeout_sec=args.server_timeout):
            payload.update({"error": f"{action_name} action server unavailable", "ended_at": utc_now()})
            write_payload(args.result_json, payload)
            return 4

        from geometry_msgs.msg import PoseStamped

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = float(args.x)
        pose.pose.position.y = float(args.y)
        qx, qy, qz, qw = yaw_to_quaternion(float(args.yaw))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        goal = action_type.Goal()
        if args.plan_only:
            goal.start = PoseStamped()
            goal.start.header.frame_id = "map"
            goal.goal = pose
            goal.planner_id = args.planner_id
            goal.use_start = False
        else:
            goal.pose = pose

        record = None
        if args.plan_only:
            send_future = client.send_goal_async(goal)
        else:
            from unique_identifier_msgs.msg import UUID

            sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
            from stop_submission import start_goal, update_goal

            try:
                if not args.run_dir:
                    raise RuntimeError("motion requires an isolated run directory")
                record, send_future = start_goal(
                    args.run_dir, "/" + action_name,
                    lambda value: client.send_goal_async(goal, goal_uuid=UUID(uuid=list(value.bytes))),
                )
            except (OSError, RuntimeError, ValueError) as exc:
                payload.update(error=str(exc), ended_at=utc_now())
                write_payload(args.result_json, payload)
                return 4
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=args.send_timeout)
        if not send_future.done() or send_future.result() is None:
            payload.update({"error": "goal send timed out", "ended_at": utc_now()})
            write_payload(args.result_json, payload)
            return 4
        handle = send_future.result()
        if record is not None:
            update_goal(record, "ACCEPTED" if handle.accepted else "REJECTED")
        payload["goal_accepted"] = bool(handle.accepted)
        if not handle.accepted:
            payload.update({"error": "goal rejected by action server", "ended_at": utc_now()})
            write_payload(args.result_json, payload)
            return 4

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
        if not result_future.done() or result_future.result() is None:
            payload.update({"error": "action result timed out", "ended_at": utc_now()})
            write_payload(args.result_json, payload)
            return 4
        wrapped = result_future.result()
        status = int(wrapped.status)
        if record is not None and status in {4, 5, 6}:
            update_goal(record, "FINISHED")
        payload["status"] = status
        payload["action_succeeded"] = status == 4
        payload["ended_at"] = utc_now()

        if args.plan_only:
            path = wrapped.result.path
            points = [(float(p.pose.position.x), float(p.pose.position.y)) for p in path.poses]
            payload["path_poses"] = len(points)
            payload["path_start"] = points[0] if points else None
            payload["path_end"] = points[-1] if points else None
            payload["endpoint_error_m"] = (
                round(distance(points[-1], (args.x, args.y)), 4) if points else None
            )
            payload["path_length_m"] = round(
                sum(distance(a, b) for a, b in zip(points, points[1:])), 4
            ) if len(points) > 1 else 0.0
            payload["ok"] = status == 4 and bool(points) and payload["endpoint_error_m"] <= 0.50
            if not points:
                payload["error"] = "ComputePathToPose returned an empty path"
        else:
            feedback = getattr(wrapped.result, "result", None)
            if feedback is not None:
                payload["result_reason"] = getattr(feedback, "error_code", None)
            payload["ok"] = status == 4

        write_payload(args.result_json, payload)
        return 0 if payload["ok"] else 4
    finally:
        client.destroy()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, required=True, help="map-frame target x (m)")
    parser.add_argument("--y", type=float, required=True, help="map-frame target y (m)")
    parser.add_argument("--yaw", type=float, default=0.0, help="map-frame target yaw (rad)")
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--server-timeout", type=float, default=30.0)
    parser.add_argument(
        "--send-timeout",
        type=float,
        default=10.0,
        help="wait (s) for the action server's goal response",
    )
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--planner-id", default="GridBased")
    parser.add_argument("--run-dir", default=None, help="bind the acceptance probe to its STOP latch")
    parser.add_argument("--result-json", default=None)
    args = parser.parse_args(argv)
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error("x/y/yaw must be finite")
    if args.timeout <= 0 or args.server_timeout <= 0:
        parser.error("timeouts must be positive")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
