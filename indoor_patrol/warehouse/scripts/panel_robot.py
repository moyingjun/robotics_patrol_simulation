#!/usr/bin/env python3
"""Read-only ROS telemetry plus exclusive, bounded manual velocity commands."""
import math
import threading
import time
from collections import deque
import cv2
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data, qos_profile_action_status_default
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as ClockMsg
from geometry_msgs.msg import Twist, TransformStamped
from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from cv_bridge import CvBridge


class RobotIO(Node):
    def __init__(self):
        super().__init__('warehouse_inspection_panel', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.RLock()
        self.bridge = CvBridge()
        self.frame = None
        self.jpeg = None
        self.frame_seq = 0
        self.camera_stamp = None
        self.received = {}
        self.ring = deque(maxlen=40)
        self.last_ring_at = 0.
        self.velocity = [0., 0.]
        self.odom_xy = None
        self.distance = 0.
        self.lifecycle = {}
        self.active_actions = {}
        self.scan_min = None
        self.manual = False
        self.manual_deadline = 0.
        self.manual_command = [0., 0.]
        self.manual_fault = None
        self.last_zero = 0.
        self.create_subscription(Image, '/inspection/camera/image', self.image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(ClockMsg, '/clock', lambda _: self.touch('clock'), qos_profile_sensor_data)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.static = StaticTransformBroadcaster(self)
        transforms = []
        for parent, child, xyz, quat in [
            ('base_link', 'inspection_camera', [.08, 0, .55], [0, 0, 0, 1]),
            ('inspection_camera', 'inspection_camera_optical', [0, 0, 0], [-.5, .5, -.5, .5])]:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.header.stamp = self.get_clock().now().to_msg()
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, xyz)
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, quat)
            transforms.append(t)
        self.static.sendTransform(transforms)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        actions = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints', 'spin',
                   'backup', 'drive_on_heading', 'assisted_teleop', 'dock_robot', 'undock_robot')
        for action in actions:
            self.create_subscription(GoalStatusArray, '/' + action + '/_action/status',
                lambda msg, name=action: self.action_status(name, msg), qos_profile_action_status_default)
        names = ('map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator',
                 'waypoint_follower', 'velocity_smoother', 'collision_monitor')
        self.lifecycle_clients = {name: self.create_client(GetState, '/' + name + '/get_state') for name in names}
        self.pending = {}
        self.pending_since = {}
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(2., self.query_lifecycle, clock=steady)
        self.create_timer(.05, self.watchdog, clock=steady)

    def touch(self, name):
        with self.lock:
            self.received[name] = time.monotonic()

    def image(self, message):
        try:
            frame = self.bridge.imgmsg_to_cv2(message, 'bgr8')
            _, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
            with self.lock:
                self.frame, self.jpeg = frame, data.tobytes()
                self.frame_seq += 1
                self.camera_stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                self.received['camera'] = time.monotonic()
                if time.monotonic()-self.last_ring_at >= .5:
                    self.ring.append((time.monotonic(), self.jpeg))
                    self.last_ring_at = time.monotonic()
        except Exception as exc:
            self.get_logger().warning('Image conversion failed: ' + type(exc).__name__)

    def scan(self, message):
        valid = [r for r in message.ranges if math.isfinite(r) and message.range_min < r < message.range_max]
        with self.lock:
            self.scan_min = min(valid) if valid else None
            self.received['scan'] = time.monotonic()

    def odom(self, message):
        p, v = message.pose.pose.position, message.twist.twist
        with self.lock:
            if self.odom_xy is not None:
                delta = math.hypot(p.x-self.odom_xy[0], p.y-self.odom_xy[1])
                if delta < .5:
                    self.distance += delta
            self.odom_xy = [p.x, p.y]
            self.velocity = [v.linear.x, v.angular.z]
            self.received['odom'] = time.monotonic()

    def action_status(self, name, message):
        with self.lock:
            self.active_actions[name] = any(s.status in (1, 2) for s in message.status_list)

    def query_lifecycle(self):
        for name, client in self.lifecycle_clients.items():
            pending = self.pending.get(name)
            if pending and not pending.done():
                if time.monotonic()-self.pending_since.get(name, 0) < 4:
                    continue
                pending.cancel()
                self.lifecycle[name] = 'unknown'
            if not client.service_is_ready():
                self.lifecycle[name] = 'unavailable'
                continue
            future = client.call_async(GetState.Request())
            self.pending[name] = future
            self.pending_since[name] = time.monotonic()
            def done(f, key=name):
                try:
                    self.lifecycle[key] = f.result().current_state.label
                except Exception:
                    self.lifecycle[key] = 'unknown'
            future.add_done_callback(done)

    def pose(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            q, p = t.transform.rotation, t.transform.translation
            stamp = t.header.stamp.sec + t.header.stamp.nanosec / 1e9
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            return {'x': p.x, 'y': p.y,
                    'yaw': math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                    'tf_age_seconds': round(age, 3), 'fresh': -.6 <= age <= 1.}
        except Exception:
            return None

    def snapshot(self):
        with self.lock:
            ages = {k: round(time.monotonic()-v, 3) for k, v in self.received.items()}
            return {'ages': ages, 'pose': self.pose(), 'velocity': list(self.velocity),
                    'odom_distance_m': round(self.distance, 3), 'scan_min_m': self.scan_min,
                    'lifecycle': dict(self.lifecycle), 'camera_stamp': self.camera_stamp,
                    'camera_sequence': self.frame_seq, 'manual': self.manual,
                    'manual_fault': self.manual_fault,
                    'active_actions': [k for k, v in self.active_actions.items() if v]}

    def fresh_frame(self, after_sequence=-1):
        with self.lock:
            age = time.monotonic()-self.received.get('camera', 0)
            sim_age = self.get_clock().now().nanoseconds/1e9 - (self.camera_stamp or 0)
            if self.frame is None or age > 1. or not -.2 <= sim_age <= 1. or self.frame_seq <= after_sequence:
                return None
            return self.frame.copy(), self.frame_seq, self.camera_stamp

    def clip_frames(self, since):
        with self.lock:
            return [data for stamp, data in self.ring if stamp >= since]

    def stopped(self):
        with self.lock:
            return (time.monotonic()-self.received.get('odom', 0) < .7 and
                    abs(self.velocity[0]) < .03 and abs(self.velocity[1]) < .03)

    def set_manual(self, enabled):
        with self.lock:
            if enabled:
                state = self.snapshot()
                if state['active_actions'] or not self.stopped():
                    raise ValueError('导航仍有活动目标或尚未确认停车')
                if any(self.lifecycle.get(k) != 'active' for k in ('collision_monitor', 'velocity_smoother')):
                    raise ValueError('速度平滑/碰撞监控未激活')
                if any(state['ages'].get(k, 999) > .7 for k in ('scan', 'odom', 'clock')):
                    raise ValueError('传感器或时钟已超时')
            self.manual = enabled
            self.manual_fault = None
            self.manual_command = [0., 0.]
            self.manual_deadline = 0.
            if not enabled:
                self.publish_velocity(0., 0.)

    def manual_velocity(self, linear, angular):
        with self.lock:
            if not self.manual:
                raise ValueError('请先接管控制')
            if (isinstance(linear, bool) or isinstance(angular, bool) or
                not isinstance(linear, (int, float)) or not isinstance(angular, (int, float)) or
                not math.isfinite(linear) or not math.isfinite(angular) or
                abs(linear) > .15 or abs(angular) > .5):
                raise ValueError('速度超出允许范围')
            self.manual_command = [float(linear), float(angular)]
            self.manual_deadline = time.monotonic() + .35

    def publish_velocity(self, linear, angular):
        message = Twist()
        message.linear.x, message.angular.z = float(linear), float(angular)
        self.publisher.publish(message)

    def watchdog(self):
        with self.lock:
            if not self.manual:
                return
            healthy = (not any(self.active_actions.values()) and
                       all(time.monotonic()-self.received.get(k, 0) < .7 for k in ('clock', 'scan', 'odom')) and
                       all(self.lifecycle.get(k) == 'active' for k in ('collision_monitor', 'velocity_smoother')))
            if not healthy:
                self.manual_fault = '导航/传感器状态变化，手动速度已归零'
                self.manual_deadline = 0.
                self.manual = False
                self.manual_command = [0., 0.]
                self.publish_velocity(0., 0.)
                return
            command = self.manual_command if healthy and time.monotonic() < self.manual_deadline else [0., 0.]
            self.publish_velocity(*command)
