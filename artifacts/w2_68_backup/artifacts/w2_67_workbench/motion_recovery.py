"""Read-only physical stop proof and one-action recovery through the frozen send guard."""
from math import cos, sin
from time import monotonic, sleep
from types import SimpleNamespace

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.executors import SingleThreadedExecutor

from gateway import motion
from mission import stop_formal
from stop_worker import ContinuousStop

ACTION = "/navigate_to_pose"


def await_result(future, timeout):
    deadline = monotonic() + timeout
    while not future.done() and monotonic() < deadline:
        sleep(.025)
    if not future.done():
        raise TimeoutError("ROS action response timed out")
    return future.result()


def settled(run, emit, stop_requested):
    """Observe R3's continuous cmd_vel/odom/Gazebo GT window without latching global STOP."""
    node = rclpy.create_node("w211r2_recovery_observer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    io = None
    try:
        adapter = SimpleNamespace(spin_once=lambda _node, timeout_sec: executor.spin_once(timeout_sec=timeout_sec))
        io = ContinuousStop(adapter, node, run, emit)
        io.begin_quiet(monotonic())
        deadline = monotonic() + 14
        sampled_at = 0
        while monotonic() < deadline and not stop_requested():
            io.poll(monotonic() + .05)
            now = monotonic()
            if now - sampled_at < .16:
                continue
            sampled_at = now
            proof = io.quiet_evidence(now)
            if not proof or io.active_goals() or io.pending_submissions():
                continue
            state = motion(run, {"op": "state", "run_id": run.name})
            snap = state.get("snapshot") or {}
            age = now - snap.get("snapshot_created_at", float("-inf"))
            if (state.get("ready") and state.get("restful") and state.get("owner") is None
                    and state.get("state") == "IDLE" and snap.get("run_id") == run.name
                    and 0 <= age <= .50 and proof["cmd_vel_publishers"] == ["collision_monitor"]):
                return {**proof, "lease": state, "snapshot_age_s": age}
    finally:
        if io is not None:
            io.close()
        executor.shutdown()
        node.destroy_node()
    return None


def navigate(driver, manager, run, candidate, dispatch, notice, emit, timeout_s):
    """Use the node's frozen formal ActionClient guard exactly once."""
    out = manager.NavOutcome()
    start = monotonic()
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = driver.node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = candidate["map"]
    goal.pose.pose.orientation.z = sin(candidate["yaw"] / 2)
    goal.pose.pose.orientation.w = cos(candidate["yaw"] / 2)
    uid = None
    try:
        handle = await_result(driver.node.client.send_goal_async(goal, feedback_callback=driver._on_fb), 10)
        if handle is None or not handle.accepted:
            out.status, out.rejected = -3, True
            emit("action_rejected", dispatch=dispatch)
            return out
        uid = bytes(handle.goal_id.uuid).hex()
        driver.mark_active(candidate, dispatch, uid)
        emit("action_accepted", dispatch=dispatch, uuid=uid, candidate=candidate["name"], goal=candidate["map"])
        result = handle.get_result_async()
        deadline = start + min(180.0, max(15.0, float(timeout_s or 100.0) * 2))
        while not result.done():
            if driver.stopped():
                out.stopped = True  # The external R3 STOP owns this cancellation.
                return out
            invalid = notice(uid)
            pause = driver.node.pause_requested()
            timeout = monotonic() >= deadline
            if invalid or pause or timeout:
                reason = "target_invalidated" if invalid else "operator_pause" if pause else "navigation_timeout"
                emit("cancel_requested", dispatch=dispatch, uuid=uid, reason=reason, invalidation=invalid)
                response = await_result(handle.cancel_goal_async(), 4)
                canceled = [bytes(row.goal_id.uuid).hex() for row in response.goals_canceling]
                out.cancel_return_code = int(response.return_code)
                out.cancel_ack = out.cancel_return_code == 0 and uid in canceled
                emit("cancel_ack", dispatch=dispatch, uuid=uid, reason=reason,
                     return_code=out.cancel_return_code, goals_canceling=canceled, matched=out.cancel_ack)
                out.status = int(await_result(result, 5).status)
                emit("action_terminal", dispatch=dispatch, uuid=uid, status=out.status, reason=reason)
                if driver.stopped():
                    out.stopped = True
                    return out
                if not out.cancel_ack or out.status != GoalStatus.STATUS_CANCELED:
                    raise RuntimeError("old goal has no matching CANCELED terminal proof")
                proof = settled(run, lambda event, **fields: emit("physical_sample", dispatch=dispatch,
                                uuid=uid, stream=event, **fields), driver.stopped)
                if driver.stopped():
                    out.stopped = True
                    return out
                if not proof:
                    raise RuntimeError("joint physical and lease release proof missing")
                emit("STOPPED_SETTLED", dispatch=dispatch, uuid=uid, reason=reason, proof=proof)
                out.detail = {"reason": reason, "old_uuid": uid, "target_invalidated": bool(invalid)}
                out.paused, out.timed_out = pause, timeout
                return out
            sleep(.055)
        out.status = int(result.result().status)
        out.ok = out.status == GoalStatus.STATUS_SUCCEEDED
        emit("action_terminal", dispatch=dispatch, uuid=uid, status=out.status, reason="navigation_result")
        return out
    except Exception as error:
        emit("fail_closed_r3_stop", dispatch=dispatch, uuid=uid, error=str(error))
        out.stopped = True
        try:
            stop_formal(run)
        except (OSError, ValueError) as stop_error:
            emit("r3_stop_error", dispatch=dispatch, uuid=uid, error=str(stop_error))
        return out
    finally:
        out.duration_s = monotonic() - start
        out.pose = driver._pose_map()
