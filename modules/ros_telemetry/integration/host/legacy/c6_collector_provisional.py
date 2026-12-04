"""W2.67-15-S2-C6 read-only ROS 2 telemetry collector (provisional adapter).

Runs INSIDE the isolated namespace next to the frozen stack.  It only
subscribes; it creates no publisher, no service and no action client and it
never writes into control/.  Every layer is written as an atomic JSON file in
<run>/telemetry/ and is read by the host workbench (outside the namespace).

Topic -> artefact map (schema w26715.c6.telemetry.1):

  /scan                              scan.json
  /tf, /tf_static                    latest.json (pose, tf table)
  /odom, /cmd_vel, /cmd_vel_*        latest.json (twist, command vs actual)
  /w213a/executed_plan               plan.json   (NavFn planner output)
  /optimal_trajectory                mppi.json   (MPPI optimal trajectory)
  /trajectories (on demand)          mppi_candidates.json (MarkerArray points)
  /local_costmap/costmap             costmap_local.json
  /global_costmap/costmap            costmap_global.json
  /map                               map_update.json (mode + updates)
  /amcl_pose                         latest.json (covariance)
  /behavior_tree_log                 diagnostics.json (recovery / BT events)
  graph, rates, clock, /proc         diagnostics.json (E 系统)

The interface is deliberately file-based so the Codex ROS Telemetry Collector
can replace this process without touching the workbench server or the page.
"""
from __future__ import annotations

import base64
from collections import deque
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from rclpy.executors import SingleThreadedExecutor

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

try:                                                    # nav2 is present in the stack
    from nav2_msgs.msg import BehaviorTreeLog
except Exception:                                       # pragma: no cover
    BehaviorTreeLog = None

SCHEMA = "w26715.c6.telemetry.1"
LAYER = "w26715.c6.layer.1"
EXECUTED_PLAN = "/w213a/executed_plan"
COSTMAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST)
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
MARKER_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST)


def wall():
    return time.time()


def stamp_s(msg_stamp):
    try:
        return float(msg_stamp.sec) + float(msg_stamp.nanosec) / 1e9
    except Exception:
        return None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def mm(value):
    return int(round(float(value) * 1000.0))


class Collector(Node):
    def __init__(self, run: Path):
        super().__init__("w267_c6_telemetry",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.run = run
        self.out = run / "telemetry"
        self.out.mkdir(parents=True, exist_ok=True)
        self.started = wall()
        self.seq = 0
        self.layer_seq = {name: 0 for name in (
            "scan", "plan", "mppi", "mppi_candidates", "costmap_local",
            "costmap_global", "map", "diagnostics")}

        # latest samples -----------------------------------------------------
        self.scan_pts = None
        self.scan_origin = None
        self.scan_meta = {}
        self.scan_at = 0.0
        self.scan_stamp = None
        self.scan_seq = 0

        self.odom = None
        self.odom_at = 0.0
        self.cmd = None
        self.cmd_at = 0.0
        self.cmd_nav_at = 0.0
        self.cmd_smoothed_at = 0.0
        self.cmd_arbitrated_at = 0.0
        self.amcl = None
        self.amcl_at = 0.0

        self.plan = None
        self.plan_at = 0.0
        self.plan_frame = None
        self.plan_seq = 0
        self.plan_events = deque(maxlen=12)

        self.mppi = None
        self.mppi_at = 0.0
        self.mppi_stamp = None
        self.mppi_seq = 0
        self.mppi_candidates = None
        self.mppi_candidates_at = 0.0
        self.mppi_candidates_frame = None

        self.local_cost = None
        self.local_at = 0.0
        self.local_hash = None
        self.global_cost = None
        self.global_at = 0.0
        self.global_hash = None

        self.map_cells = None
        self.map_info = None
        self.map_version = None
        self.map_at = 0.0
        self.map_stamp = None
        self.map_update_seq = 0
        self.map_changed = None
        self.map_mode = "UNKNOWN"
        self.map_publisher = None

        self.tf_pose = None
        self.tf_pose_at = 0.0
        self.tf_table = {}

        self.bt_events = deque(maxlen=8)
        self.bt_at = 0.0
        self.counts = {name: deque(maxlen=400) for name in (
            "/scan", "/odom", "/cmd_vel", "/cmd_vel_nav", "/cmd_vel_smoothed",
            "/cmd_vel_arbitrated", EXECUTED_PLAN, "/optimal_trajectory",
            "/local_costmap/costmap", "/global_costmap/costmap", "/map",
            "/amcl_pose", "/trajectories")}

        self.config = {"mppi_candidates": False}
        self.config_at = 0.0
        self.config_path = self.out / "config.json"
        self.candidate_sub = None
        self.finalize = run / "control/finalize"

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.bind_subscriptions()

        self.create_timer(0.2, self.publish_latest)
        self.create_timer(0.5, self.poll_config)
        self.create_timer(1.0, self.publish_diagnostics)
        self.create_timer(1.0, self.check_finalize)
        self.get_logger().info(f"c6 telemetry collector -> {self.out}")

    # ------------------------------------------------------------- subs -----
    def mark(self, name):
        self.counts[name].append(time.monotonic())

    def bind_subscriptions(self):
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_nav", self.on_cmd_nav, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self.on_cmd_smoothed,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_arbitrated", self.on_cmd_arbitrated,
                                 qos_profile_sensor_data)
        self.create_subscription(NavPath, EXECUTED_PLAN, self.on_plan, 10)
        self.create_subscription(NavPath, "/optimal_trajectory", self.on_mppi, 10)
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.on_local_cost,
                                 COSTMAP_QOS)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_global_cost,
                                 COSTMAP_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 10)
        if BehaviorTreeLog is not None:
            self.create_subscription(BehaviorTreeLog, "/behavior_tree_log", self.on_bt, 10)

    # -------------------------------------------------------------- scan ----
    def tf_map(self, source, stamp=None):
        """(translation, yaw) of `source` in map, or None."""
        target = Time() if stamp is None else Time.from_msg(stamp)
        try:
            tf = self.buffer.lookup_transform("map", source, target).transform
        except TransformException:
            try:
                latest = self.buffer.lookup_transform("map", source, Time())
            except TransformException:
                return None
            if stamp is not None:
                delta = abs(Time.from_msg(latest.header.stamp).nanoseconds
                            - Time.from_msg(stamp).nanoseconds)
                if delta > 150_000_000:
                    return None
            tf = latest.transform
        return tf.translation, yaw_of(tf.rotation)

    def on_scan(self, msg):
        self.mark("/scan")
        now = wall()
        if now - self.scan_at < 0.075:            # <= ~13 Hz file write guard
            return
        frame = msg.header.frame_id or "base_scan"
        anchor = self.tf_map(frame, msg.header.stamp)
        if anchor is None:
            return
        origin, origin_yaw = anchor
        ranges = np.asarray(msg.ranges, dtype=np.float64)[::2]
        angles = msg.angle_min + np.arange(0, len(msg.ranges), 2) * msg.angle_increment
        mask = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges < msg.range_max - 0.015)
        ranges, angles = ranges[mask], angles[mask]
        if not len(ranges):
            return
        angles = angles + origin_yaw
        xs = origin.x + ranges * np.cos(angles)
        ys = origin.y + ranges * np.sin(angles)
        points = np.stack((xs, ys), axis=1)
        self.scan_pts = [[mm(x), mm(y)] for x, y in points[::max(1, len(points) // 360)]]
        self.scan_origin = [mm(origin.x), mm(origin.y)]
        self.scan_stamp = stamp_s(msg.header.stamp)
        self.scan_meta = {
            "frame_id": frame,
            "map_frame": "map",
            "angle_min": float(msg.angle_min),
            "angle_max": float(msg.angle_max),
            "angle_increment": float(msg.angle_increment),
            "range_min_m": float(msg.range_min),
            "range_max_m": float(msg.range_max),
            "raw_points": int(len(msg.ranges)),
            "points_n": len(self.scan_pts),
        }
        self.scan_at = now
        self.scan_seq += 1
        self.write_layer("scan", self.scan_payload())

    def scan_payload(self):
        return {
            "schema": LAYER, "layer": "scan", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_frame": self.scan_meta.get("frame_id"),
            "sequence": self.scan_seq, "stamp_sim": self.scan_stamp,
            "receive_time": self.scan_at, "data_age_ms": 0,
            "origin_mm": self.scan_origin, "points": self.scan_pts or [],
            **{k: v for k, v in self.scan_meta.items() if k != "frame_id"},
        }

    # ------------------------------------------------------------- twist ----
    def on_odom(self, msg):
        self.mark("/odom")
        twist = msg.twist.twist
        self.odom = {"linear": float(twist.linear.x), "angular": float(twist.angular.z),
                     "frame_id": msg.header.frame_id, "stamp_sim": stamp_s(msg.header.stamp)}
        self.odom_at = wall()

    def on_cmd(self, msg):
        self.mark("/cmd_vel")
        self.cmd = {"linear": float(msg.linear.x), "angular": float(msg.angular.z)}
        self.cmd_at = wall()

    def on_cmd_nav(self, msg):
        self.mark("/cmd_vel_nav"); self.cmd_nav_at = wall()

    def on_cmd_smoothed(self, msg):
        self.mark("/cmd_vel_smoothed"); self.cmd_smoothed_at = wall()

    def on_cmd_arbitrated(self, msg):
        self.mark("/cmd_vel_arbitrated"); self.cmd_arbitrated_at = wall()

    def on_amcl(self, msg):
        self.mark("/amcl_pose")
        cov = list(msg.pose.covariance)
        self.amcl = {"x": float(msg.pose.pose.position.x),
                     "y": float(msg.pose.pose.position.y),
                     "yaw": yaw_of(msg.pose.pose.orientation),
                     "cov_xx": cov[0], "cov_yy": cov[7], "cov_xy": cov[1],
                     "stamp_sim": stamp_s(msg.header.stamp)}
        self.amcl_at = wall()

    # -------------------------------------------------------------- plan ----
    def transform_path(self, msg, step=4, cap=260):
        frame = msg.header.frame_id or "map"
        anchor = None if frame == "map" else self.tf_map(frame, msg.header.stamp)
        if frame != "map" and anchor is None:
            return None, frame, False
        origin, origin_yaw = (None, 0.0) if anchor is None else anchor
        poses = list(msg.poses)
        picked = poses[::max(1, len(poses) // cap)] if cap and len(poses) > cap else poses
        if poses and picked[-1] is not poses[-1]:
            picked = picked + [poses[-1]]
        points = []
        for row in picked:
            x, y = row.pose.position.x, row.pose.position.y
            yaw = yaw_of(row.pose.orientation)
            if anchor is not None:
                c, s = math.cos(origin_yaw), math.sin(origin_yaw)
                x, y = origin.x + c * x - s * y, origin.y + s * x + c * y
                yaw += origin_yaw
            points.append([mm(x), mm(y), int(round(math.degrees(yaw) * 1000))])
        return points, frame, True

    def on_plan(self, msg):
        self.mark(EXECUTED_PLAN)
        now = wall()
        if not msg.poses:
            return
        points, frame, transformed = self.transform_path(msg)
        if points is None:
            self.plan_events.append({"event": "transform_unavailable", "frame": frame,
                                     "wall": now})
            return
        start = points[0]
        goal = points[-1]
        length = 0.0
        for a, b in zip(points, points[1:]):
            length += math.hypot(b[0] - a[0], b[1] - a[1]) / 1000.0
        changed = (self.plan is None or self.plan["points_n"] != len(points)
                   or math.dist((self.plan["start_mm"][0], self.plan["start_mm"][1]),
                                (start[0], start[1])) > 30
                   or math.dist((self.plan["goal_mm"][0], self.plan["goal_mm"][1]),
                                (goal[0], goal[1])) > 30
                   or abs((self.plan.get("length_m") or 0) - length) > 0.10)
        self.plan_seq += 1
        stamp = stamp_s(msg.header.stamp)
        self.plan = {"points": points, "points_n": len(points), "length_m": round(length, 3),
                     "start_mm": [start[0], start[1]], "goal_mm": [goal[0], goal[1]],
                     "goal_yaw_urad": int(round(math.radians(goal[2] / 1000.0) * 1e6)),
                     "frame_original": frame, "transformed": transformed,
                     "stamp_sim": stamp, "sequence": self.plan_seq}
        if changed:
            self.plan_events.append({"event": "plan_received", "sequence": self.plan_seq,
                                     "points_n": len(points), "length_m": round(length, 3),
                                     "stamp_sim": stamp, "wall": now})
        self.plan_at = now
        self.write_layer("plan", {
            "schema": LAYER, "layer": "global_plan", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_topic": EXECUTED_PLAN,
            "sequence": self.seq + 1, "stamp_sim": stamp, "receive_time": now,
            "data_age_ms": 0, "changed": bool(changed),
            "events": list(self.plan_events)[-8:], **self.plan})

    # -------------------------------------------------------------- mppi ----
    def on_mppi(self, msg):
        self.mark("/optimal_trajectory")
        now = wall()
        if now - self.mppi_at < 0.09:
            return
        if not msg.poses:
            return
        points, frame, transformed = self.transform_path(msg, step=2, cap=80)
        if points is None:
            return
        self.mppi = {"points": points, "points_n": len(points), "frame_original": frame,
                     "transformed": transformed, "stamp_sim": stamp_s(msg.header.stamp)}
        self.mppi_at = now
        self.mppi_seq += 1
        self.write_layer("mppi", {
            "schema": LAYER, "layer": "mppi_optimal", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_topic": "/optimal_trajectory",
            "sequence": self.mppi_seq, "stamp_sim": self.mppi.get("stamp_sim"),
            "receive_time": now, "data_age_ms": 0, **self.mppi})

    def sync_candidate_sub(self):
        wanted = bool(self.config.get("mppi_candidates"))
        if wanted and self.candidate_sub is None:
            self.candidate_sub = self.create_subscription(
                MarkerArray, "/trajectories", self.on_candidates, MARKER_QOS)
            self.get_logger().info("subscribed /trajectories (candidate layer enabled)")
        elif not wanted and self.candidate_sub is not None:
            self.destroy_subscription(self.candidate_sub)
            self.candidate_sub = None
            self.get_logger().info("unsubscribed /trajectories")

    def on_candidates(self, msg):
        self.mark("/trajectories")
        now = wall()
        if now - self.mppi_candidates_at < 0.45 or not msg.markers:
            return
        first = msg.markers[0]
        frame = first.header.frame_id or "odom"
        anchor = None if frame == "map" else self.tf_map(frame)
        if frame != "map" and anchor is None:
            return
        origin, origin_yaw = (None, 0.0) if anchor is None else anchor
        pts = []
        for marker in msg.markers:
            if marker.ns not in ("Candidate Trajectories", "CandidateTrajectory", ""):
                continue
            if marker.type != 2:                     # SPHERE / POINTS only
                continue
            x, y = marker.pose.position.x, marker.pose.position.y
            if anchor is not None:
                c, s = math.cos(origin_yaw), math.sin(origin_yaw)
                x, y = origin.x + c * x - s * y, origin.y + s * x + c * y
            pts.append([mm(x), mm(y)])
            if len(pts) >= 600:
                break
        self.mppi_candidates = {"points": pts, "points_n": len(pts),
                                "frame_original": frame, "transformed": anchor is not None
                                or frame == "map"}
        self.mppi_candidates_frame = frame
        self.mppi_candidates_at = now
        self.write_layer("mppi_candidates", {
            "schema": LAYER, "layer": "mppi_candidates", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_topic": "/trajectories",
            "sequence": self.layer_seq["mppi_candidates"], "receive_time": now,
            "data_age_ms": 0, "note": "MarkerArray points; Nav2 does not publish candidate "
                                      "trajectory identity (only sampled markers).",
            **self.mppi_candidates})

    # ---------------------------------------------------------- costmaps ----
    def cost_payload(self, msg, name):
        width, height = int(msg.info.width), int(msg.info.height)
        if len(msg.data) != width * height:
            return None
        raw = np.asarray(msg.data, dtype=np.int16).astype(np.uint8)
        digest = sha256(raw.tobytes() + f"{width}x{height}".encode()).hexdigest()[:16]
        return {
            "schema": LAYER, "layer": name, "run_id": self.run.name, "source": "LIVE",
            "frame_id": msg.header.frame_id or "map",
            "sequence": self.seq + 1, "stamp_sim": stamp_s(msg.header.stamp),
            "receive_time": wall(), "data_age_ms": 0,
            "width": width, "height": height,
            "resolution_m": float(msg.info.resolution),
            "origin": [float(msg.info.origin.position.x), float(msg.info.origin.position.y),
                       float(yaw_of(msg.info.origin.orientation))],
            "encoding": "uint8-cost: 0 free, 1..252 inflated, 253 inscribed, 254 lethal, "
                        "255 unknown",
            "cells_b64": base64.b64encode(raw.tobytes()).decode("ascii"),
            "hash": digest,
        }

    def on_local_cost(self, msg):
        self.mark("/local_costmap/costmap")
        now = wall()
        if now - self.local_at < 0.4:
            return
        payload = self.cost_payload(msg, "local_costmap")
        if not payload:
            return
        if payload["hash"] == self.local_hash and now - self.local_at < 1.8:
            return
        self.local_hash = payload["hash"]
        self.local_at = now
        self.write_layer("costmap_local", payload)

    def on_global_cost(self, msg):
        self.mark("/global_costmap/costmap")
        now = wall()
        if now - self.global_at < 1.9:
            return
        payload = self.cost_payload(msg, "global_costmap")
        if not payload:
            return
        self.global_hash = payload["hash"]
        self.global_at = now
        self.write_layer("costmap_global", payload)

    # --------------------------------------------------------------- map ----
    def on_map(self, msg):
        self.mark("/map")
        width, height = int(msg.info.width), int(msg.info.height)
        if len(msg.data) != width * height:
            return
        cells = np.asarray(msg.data, dtype=np.int8)
        digest = sha256(cells.tobytes()).hexdigest()
        now = wall()
        changed = cells
        changed_count = 0
        bbox = None
        if self.map_cells is not None and self.map_cells.shape == cells.shape:
            diff = cells != self.map_cells
            changed_count = int(diff.sum())
            if changed_count:
                ys, xs = np.nonzero(diff)
                bbox = [int(xs.min()), int(ys.min()),
                        int(xs.max()) - int(xs.min()) + 1,
                        int(ys.max()) - int(ys.min()) + 1]
            changed = cells
        self.map_cells = cells
        self.map_info = {"width": width, "height": height,
                         "resolution_m": float(msg.info.resolution),
                         "origin": [float(msg.info.origin.position.x),
                                    float(msg.info.origin.position.y),
                                    float(yaw_of(msg.info.origin.orientation))],
                         "frame_id": msg.header.frame_id or "map"}
        self.map_stamp = stamp_s(msg.header.stamp)
        self.map_at = now
        if digest != self.map_version or changed_count:
            self.map_version = digest
            self.map_update_seq += 1
            info = self.topic_endpoints("/map")
            self.map_publisher = info
            self.map_mode = ("SLAM_ONLINE" if "slam_toolbox" in (info or [])
                             else "STATIC_MAP" if "map_server" in (info or [])
                             else "UNKNOWN")
            self.write_layer("map", {
                "schema": LAYER, "layer": "map", "run_id": self.run.name,
                "source": "LIVE", "frame_id": self.map_info["frame_id"],
                "sequence": self.map_update_seq, "stamp_sim": self.map_stamp,
                "receive_time": now, "data_age_ms": 0,
                "mode": self.map_mode, "publishers": info,
                "version": "sha256:" + digest[:16],
                "changed_count": changed_count, "changed_bbox_xywh": bbox,
                **self.map_info,
                "cells_b64": base64.b64encode(
                    changed.astype(np.uint8).tobytes()).decode("ascii")})

    # ---------------------------------------------------------- periphs -----
    def on_bt(self, msg):
        self.mark("/behavior_tree_log")
        for event in getattr(msg, "event_log", [])[-3:]:
            self.bt_events.append({"node": str(getattr(event, "node_name", "")),
                                   "event": str(getattr(event, "current_status", "")),
                                   "stamp_sim": stamp_s(msg.header.stamp)
                                   if hasattr(msg, "header") else None})
        self.bt_at = wall()

    def topic_endpoints(self, topic):
        try:
            return sorted({row.node_name for row in
                           self.get_publishers_info_by_topic(topic)})
        except Exception:
            return None

    # ---------------------------------------------------------- config ------
    def poll_config(self):
        try:
            if self.config_path.is_file():
                payload = json.loads(self.config_path.read_text(encoding="utf-8"))
                if isinstance(payload, dict):
                    self.config = {"mppi_candidates": bool(payload.get("mppi_candidates"))}
                    self.config_at = wall()
        except (OSError, ValueError):
            pass
        self.sync_candidate_sub()

    def check_finalize(self):
        if self.finalize.is_file():
            raise SystemExit(0)

    # ---------------------------------------------------------- writer ------
    def write_layer(self, name, payload):
        self.layer_seq[name] = self.layer_seq.get(name, 0) + 1
        payload = dict(payload)
        payload.setdefault("layer_sequence", self.layer_seq[name])
        self.atomic(self.out / f"{name}.json", payload)

    @staticmethod
    def atomic(path: Path, payload):
        temp = path.with_name("." + path.name + ".tmp")
        try:
            temp.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False),
                            encoding="utf-8")
            os.replace(temp, path)
        except (OSError, ValueError):
            try:
                temp.unlink()
            except OSError:
                pass

    def age(self, at):
        return None if not at else int(max(0.0, (wall() - at) * 1000))

    def tf_pair(self, target, source):
        try:
            tf = self.buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return {"x_mm": mm(t.x), "y_mm": mm(t.y), "yaw_urad": int(round(math.degrees(
            yaw_of(tf.transform.rotation)) * 1000) * 1000 / 1000)}, None

    def tf_table_now(self):
        table = {}
        for target, source in (("map", "odom"), ("odom", "base_footprint"),
                               ("base_footprint", "base_link"),
                               ("base_link", "base_scan"),
                               ("base_link", "camera_link")):
            row = self.tf_pair(target, source)
            table[f"{target}->{source}"] = row[0] if row else None
        return table

    def sim_now(self):
        try:
            return self.get_clock().now().nanoseconds / 1e9
        except Exception:
            return None

    def rates(self):
        now = time.monotonic()
        out = {}
        for name, rows in self.counts.items():
            recent = [t for t in rows if now - t <= 3.0]
            out[name] = {"count_3s": len(recent),
                         "hz": round(len(recent) / 3.0, 2),
                         "age_ms": int((now - rows[-1]) * 1000) if rows else None}
        return out

    def pose_now(self):
        now = wall()
        for source in ("base_footprint", "base_link"):
            anchor = self.tf_map(source)
            if anchor is not None:
                t, yaw = anchor
                self.tf_pose = {"frame_id": "map", "source": f"TF map->{source}",
                                "x_mm": mm(t.x), "y_mm": mm(t.y),
                                "yaw_urad": int(round(math.degrees(yaw) * 1000) * 1000),
                                "yaw_rad": yaw}
                self.tf_pose_at = now
                break
        return self.tf_pose, self.tf_pose_at

    def publish_latest(self):
        pose, pose_at = self.pose_now()
        self.tf_table = self.tf_table_now()
        self.seq += 1
        self.atomic(self.out / "latest.json", {
            "schema": SCHEMA, "run_id": self.run.name, "source": "LIVE",
            "produced_at": wall(), "started_at": self.started,
            "sequence": self.seq, "sim_now_s": self.sim_now(),
            "map_mode": self.map_mode, "map_publisher": self.map_publisher,
            "pose": ({**pose, "age_ms": self.age(pose_at)} if pose else None),
            "odom_twist": ({**self.odom, "age_ms": self.age(self.odom_at)}
                           if self.odom else None),
            "cmd_vel": ({**self.cmd, "age_ms": self.age(self.cmd_at)}
                        if self.cmd else None),
            "scan": ({"frame_id": self.scan_meta.get("frame_id"), "points_n":
                      len(self.scan_pts or []), "age_ms": self.age(self.scan_at),
                      "stamp_sim": self.scan_stamp} if self.scan_pts else None),
            "global_plan": ({"points_n": self.plan["points_n"], "length_m":
                             self.plan["length_m"], "goal_mm": self.plan["goal_mm"],
                             "sequence": self.plan["sequence"],
                             "stamp_sim": self.plan["stamp_sim"],
                             "age_ms": self.age(self.plan_at)} if self.plan else None),
            "mppi": ({"points_n": self.mppi["points_n"], "sequence": self.mppi_seq,
                      "age_ms": self.age(self.mppi_at)} if self.mppi else None),
            "local_costmap": ({"width": self.local_cost["width"],
                               "height": self.local_cost["height"],
                               "resolution_m": self.local_cost["resolution_m"],
                               "age_ms": self.age(self.local_at)} if self.local_cost else None),
            "global_costmap": ({"width": self.global_cost["width"],
                                "height": self.global_cost["height"],
                                "age_ms": self.age(self.global_at)} if self.global_cost else None),
            "map": ({"version": self.map_version, "width": self.map_info["width"],
                     "height": self.map_info["height"],
                     "resolution_m": self.map_info["resolution_m"],
                     "origin": self.map_info["origin"],
                     "mode": self.map_mode, "age_ms": self.age(self.map_at),
                     "update_sequence": self.map_update_seq} if self.map_info else None),
            "amcl_pose": ({**self.amcl, "age_ms": self.age(self.amcl_at)}
                          if self.amcl else None),
            "tf": self.tf_table,
            "config": self.config,
            "counts": {"scan": self.scan_seq, "plan": self.plan_seq,
                       "mppi": self.mppi_seq, "map_updates": self.map_update_seq},
        })

    def publish_diagnostics(self):
        now = wall()
        nodes = []
        try:
            for name, namespace in self.get_node_names_and_namespaces():
                nodes.append(f"{namespace.rstrip('/')}/{name}" if namespace != "/" else f"/{name}")
        except Exception:
            pass
        load = None
        mem = None
        try:
            load = [float(value) for value in Path("/proc/loadavg").read_text().split()[:3]]
            info = {}
            for line in Path("/proc/meminfo").read_text().splitlines():
                key, _, rest = line.partition(":")
                info[key] = rest.strip()
            total = int(info.get("MemTotal", "0 kB").split()[0])
            avail = int(info.get("MemAvailable", "0 kB").split()[0])
            mem = {"total_mb": total // 1024, "available_mb": avail // 1024,
                   "used_pct": round(100.0 * (total - avail) / total, 1) if total else None}
        except OSError:
            pass
        self.write_layer("diagnostics", {
            "schema": LAYER, "layer": "diagnostics", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "sequence": self.layer_seq["diagnostics"] + 1,
            "stamp_sim": self.sim_now(), "receive_time": now, "data_age_ms": 0,
            "nodes": sorted(nodes), "node_count": len(nodes),
            "topics": self.rates(),
            "tf": self.tf_table,
            "tf_age_ms": self.age(self.tf_pose_at),
            "amcl_pose": ({**self.amcl, "age_ms": self.age(self.amcl_at)}
                          if self.amcl else None),
            "bt_events": list(self.bt_events)[-6:],
            "bt_age_ms": self.age(self.bt_at),
            "map_mode": self.map_mode, "map_publisher": self.map_publisher,
            "map_updates": {"sequence": self.map_update_seq, "version": self.map_version,
                            "changed_count": self.map_changed,
                            "last_receive_age_ms": self.age(self.map_at)},
            "system": {"loadavg": load, "memory": mem,
                       "source": "/proc (ROS host namespace view)"},
            "config": self.config,
        })


def main(run_dir):
    run = Path(run_dir).resolve()
    import rclpy
    rclpy.init()
    node = None
    try:
        node = Collector(run)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    raise SystemExit(main(sys.argv[1]))
