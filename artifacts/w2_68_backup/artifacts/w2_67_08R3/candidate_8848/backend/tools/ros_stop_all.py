"""Jazzy STOP adapter for an isolated run, reusing W2.67-06R1 quiet evidence."""

import math
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event, Thread
from time import monotonic

from stop_all import StopAll
from stop_progress import progress_emitter
from stop_submission import outstanding
from w266_read_gt import read_gt
from w266_stop_control import ACTIVE, MAX_GAP, QuietWindow, read_state


def goal_hex(goal):
    return bytes(goal.uuid).hex()


class RosStop:
    def __init__(self, rclpy, node, run_dir, emit):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import Twist
        from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

        self.rclpy, self.node, self.run_dir, self.emit = rclpy, node, run_dir, emit
        self.actions = {"/navigate_to_pose": NavigateToPose, "/navigate_through_poses": NavigateThroughPoses,
                        "/follow_waypoints": FollowWaypoints}
        self.providers = {"/navigate_to_pose": "bt_navigator", "/navigate_through_poses": "bt_navigator",
                          "/follow_waypoints": "waypoint_follower"}
        self.clients, self.frames = {}, {}
        self.seen_active = set()
        self.window = QuietWindow()
        self.cmd_zeros = []
        self.monitor = False
        self.gt_queue, self.done = SimpleQueue(), Event()
        self.pending = set()
        self.cancel_type = CancelGoal
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for name, action in self.actions.items():
            path = name + "/_action/"
            self.clients[name] = (ActionClient(node, action, name),
                                  node.create_client(CancelGoal, path + "cancel_goal"),
                                  node.create_client(action.Impl.GetResultService, path + "get_result"))
            node.create_subscription(GoalStatusArray, path + "status",
                                     lambda msg, name=name: self._status(name, msg), qos)
        node.create_subscription(Odometry, "/odom", self._odom, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", self._cmd_vel, qos_profile_sensor_data)
        self.thread = Thread(target=self._gt_loop, daemon=True)
        self.thread.start()

    def close(self):
        self.done.set()
        self.thread.join(timeout=1.0)
        for action, _, _ in self.clients.values():
            action.destroy()

    def _status(self, name, msg):
        frame = {goal_hex(item.goal_info.goal_id): int(item.status) for item in msg.status_list}
        self.seen_active.update((name, goal) for goal, status in frame.items() if status in ACTIVE)
        if self.frames.get(name) != frame:
            self.emit("action_status", action=name, goals=frame)
        self.frames[name] = frame

    def active_goals(self):
        return {(name, goal) for name, frame in self.frames.items()
                for goal, status in frame.items() if status in ACTIVE}

    def pending_submissions(self):
        return self.pending

    def ready(self, action):
        nav, cancel, result = self.clients[action]
        pubs = self.node.get_publishers_info_by_topic(action + "/_action/status")
        return ([ep.node_name for ep in pubs] == [self.providers[action]]
                and nav.server_is_ready() and cancel.service_is_ready() and result.service_is_ready())

    def cancel(self, action, goal):
        request = self.cancel_type.Request()
        if goal is not None:
            request.goal_info.goal_id.uuid = list(bytes.fromhex(goal))
        return self.clients[action][1].call_async(request)

    def get_result(self, action, goal):
        request = self.actions[action].Impl.GetResultService.Request()
        request.goal_id.uuid = list(bytes.fromhex(goal))
        return self.clients[action][2].call_async(request)

    def begin_quiet(self, now):
        self.monitor = True
        self.window.reset(now)
        self.cmd_zeros.clear()

    def _odom(self, msg):
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        linear, angular = math.hypot(v.x, v.y, v.z), math.hypot(w.x, w.y, w.z)
        stamp = msg.header.stamp
        if not all(math.isfinite(value) for value in (linear, angular)):
            raise ValueError("non_finite_odometry")
        self.emit("odom", linear_m_s=linear, angular_rad_s=angular,
                  stamp_sec=stamp.sec, stamp_nanosec=stamp.nanosec)
        if self.monitor:
            self.window.on_odom(monotonic(), (stamp.sec, stamp.nanosec), linear, angular)

    def _cmd_vel(self, msg):
        values = [msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z]
        if not all(math.isfinite(value) for value in values):
            raise ValueError("non_finite_cmd_vel")
        self.emit("cmd_vel", values=values)
        if self.monitor:
            now = monotonic()
            if any(abs(value) > 1e-6 for value in values):
                self.begin_quiet(now)
            else:
                if self.cmd_zeros and now - self.cmd_zeros[-1] > MAX_GAP:
                    self.begin_quiet(now)
                self.cmd_zeros.append(now)

    def _gt_loop(self):
        while not self.done.is_set():
            pose, error = read_gt(0.65)
            self.gt_queue.put((monotonic(), pose, error))
            self.done.wait(0.12)

    def poll(self, deadline):
        self.rclpy.spin_once(self.node, timeout_sec=max(0.0, min(0.05, deadline - monotonic())))
        self.pending, accepted = outstanding(self.run_dir, self.actions)
        self.seen_active.update(accepted)
        while True:
            try:
                at, pose, error = self.gt_queue.get_nowait()
            except Empty:
                break
            self.emit("gazebo_gt", at=at, pose=pose, error=error, source="/world/default/dynamic_pose/info")
            if self.monitor and pose:
                self.window.on_gt(at, pose)

    def quiet_evidence(self, now):
        quiet = self.window.confirm(now)
        if not quiet:
            return None
        zeros = [at for at in self.cmd_zeros if at >= self.window.since]
        if len(zeros) < 2 or now - zeros[-1] > MAX_GAP:
            return None
        names = [ep.node_name for ep in self.node.get_publishers_info_by_topic("/cmd_vel")]
        self.emit("settle_check", quiet=quiet, cmd_vel_publishers=names, zero_cmd_samples=len(zeros))
        if names.count("collision_monitor") != 1 or not set(names) <= {"collision_monitor", "docking_server"}:
            return None
        return {"quiet": quiet, "cmd_samples": len(zeros), "cmd_vel_publishers": names}


def verify_navigation_stop(timeout_s, emit, run_dir):
    import rclpy

    run_dir = Path(run_dir)
    latch = read_state(run_dir) or {}
    if latch.get("run_id") != run_dir.name or latch.get("state") not in {"STOP_REQUESTED", "STOPPING"}:
        return {"ok": False, "phase": "STOP_FAILED", "error": "same_run_stop_latch_missing",
                "unverified_motion_risk": True}
    emit = progress_emitter(run_dir, latch, emit)
    rclpy.init()
    node, io = None, None
    try:
        node = rclpy.create_node("w266_stop_stack")
        io = RosStop(rclpy, node, run_dir, emit)
        return StopAll(io, emit).run(timeout_s)
    except Exception as exc:
        emit("stop_phase", phase="STOP_FAILED", error=str(exc))
        return {"ok": False, "phase": "STOP_FAILED", "error": str(exc), "unverified_motion_risk": True}
    finally:
        try:
            if io is not None:
                io.close()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
