"""Passive ROS/Gazebo evidence capture. No Action clients or motion publishers."""
from collections import Counter, deque
import hashlib
import json
import math
from pathlib import Path
import sys
from threading import Event, Thread
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action.graph import get_action_names_and_types
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from common import ACTIONS, LIFECYCLE, atomic_json, motion_state, pinned_runtime, read_json

runtime, _ = pinned_runtime()
from w266_read_gt import read_gt
from w266_stop_control import GT_MAX_GAP, GT_RADIUS, GT_YAW, MAX_GAP, ODOM_ANGULAR, ODOM_LINEAR, QUIET_SECONDS

FINAL = "/cmd_vel"
LINKS = {"/cmd_vel_arbitrated": "w266_motion_arbiter", "/cmd_vel_smoothed": "velocity_smoother",
         FINAL: "collision_monitor"}
VELOCITY_TOPICS = ("/cmd_vel_nav", *LINKS)
MAX_AGE = {"clock": MAX_GAP, "odom": MAX_GAP, "cmd_vel": MAX_GAP, "scan": 1.5,
           "camera": 1.5, "pose": 1.5, "gt": GT_MAX_GAP}


def stamp(msg):
    return msg.sec * 1_000_000_000 + msg.nanosec


def vector(message):
    return [message.x, message.y, message.z]


def rotation(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Observer(Node):
    def __init__(self, run, stream):
        super().__init__("w212p1_passive")
        self.run, self.stream = run, stream
        self.meta = read_json(run / "run_meta.json")
        self.identity = {key: self.meta[key] for key in ("run_id", "boot_id", "net", "observer_pid", "observer_start")}
        self.fresh, self.stamps = {}, {}
        self.counts = Counter()
        self.violations = set()
        self.gt = deque(maxlen=32)
        self.odom = deque(maxlen=256)
        self.first_gt = None
        self.max_gt_distance = 0.0
        self.max_gt_yaw = 0.0
        self.map_data = None
        self.end = Event()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.action_subscriptions = {}
        self.life = {name: self.create_client(GetState, f"/{name}/get_state") for name in sorted(LIFECYCLE)}
        self.life_pending, self.life_seen = {}, {}
        self.life_at = 0.0
        self.graph_signature = None
        self.velocity_signature = None
        self.velocity_stable_at = 0.0
        self.next_image = 0.0
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Twist, FINAL, self.on_cmd, qos_profile_sensor_data)
        for topic in VELOCITY_TOPICS[:-1]:
            self.create_subscription(Twist, topic, lambda msg, t=topic: self.on_cmd(msg, t), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, "/inspection/camera/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, self.map_qos)
        self.watch_actions(ACTIONS)
        self.gt_thread = Thread(target=self.collect_gt, daemon=True)
        self.gt_thread.start()

    def row(self, event, now=None, **fields):
        self.stream.write(json.dumps({"run_id": self.run.name, "monotonic": monotonic() if now is None else now,
                                      "event": event, **fields}, separators=(",", ":"), allow_nan=False) + "\n")

    def violation(self, reason):
        if reason not in self.violations:
            self.row("violation", reason=reason)
            self.violations.add(reason)

    def advancing(self, signal, value):
        previous = self.stamps.get(signal, -1)
        if value < previous:
            self.violation(f"{signal}_regressed")
        if value <= previous:
            return False
        self.stamps[signal] = value
        self.fresh[signal] = monotonic()
        self.counts[signal] += 1
        return True

    def on_clock(self, message):
        self.advancing("clock", stamp(message.clock))

    def on_cmd(self, message, topic=FINAL):
        now = monotonic()
        linear, angular = vector(message.linear), vector(message.angular)
        if not all(math.isfinite(v) and abs(v) <= 1e-6 for v in linear + angular):
            self.violation("nonzero_or_invalid_velocity:" + topic)
        if topic == FINAL:
            self.fresh["cmd_vel"] = now
            self.counts["cmd_vel"] += 1
        self.row("velocity", now, topic=topic, linear=linear, angular=angular)

    def on_odom(self, message):
        now = monotonic()
        linear = math.hypot(*vector(message.twist.twist.linear))
        angular = math.hypot(*vector(message.twist.twist.angular))
        t = stamp(message.header.stamp)
        if self.advancing("odom", t):
            self.odom.append((now, linear, angular))
        self.row("odom", now, stamp_ns=t, xyz=vector(message.pose.pose.position), yaw=rotation(message.pose.pose.orientation),
                 linear_mps=linear, angular_rad_s=angular)

    def on_scan(self, message):
        t = stamp(message.header.stamp)
        if message.ranges:
            self.advancing("scan", t)

    def on_image(self, image):
        t = stamp(image.header.stamp)
        if not (image.width and image.height and image.data and self.advancing("camera", t)):
            return
        now = monotonic()
        if now >= self.next_image:
            self.next_image = now + 2.0
            self.row("camera_frame", now, stamp_ns=t, width=image.width, height=image.height,
                     encoding=image.encoding, sha256=hashlib.sha256(bytes(image.data)).hexdigest())

    def on_map(self, message):
        info = message.info
        if not info.width or not info.height or len(message.data) != info.width * info.height:
            self.violation("invalid_map")
            return
        data = {"size": [info.width, info.height], "frame": message.header.frame_id,
                "resolution": info.resolution, "origin_xyz": vector(info.origin.position),
                "origin_yaw": rotation(info.origin.orientation),
                "sha256_int8": hashlib.sha256(message.data.tobytes()).hexdigest()}
        if self.map_data and data != self.map_data:
            self.violation("map_changed")
        self.map_data = data
        self.row("map", **data)

    def collect_gt(self):
        while not self.end.is_set():
            pose, _ = read_gt(0.65)
            if pose is not None:
                self.gt.append((monotonic(), pose))
            self.end.wait(0.18)

    def watch_actions(self, actions):
        for name in sorted(set(actions) - self.action_subscriptions.keys()):
            self.action_subscriptions[name] = self.create_subscription(
                GoalStatusArray, name + "/_action/status", lambda msg, a=name: self.on_status(a, msg), self.map_qos)

    def on_status(self, action, message):
        goals = {bytes(row.goal_info.goal_id.uuid).hex(): int(row.status) for row in message.status_list}
        self.row("action_status", action=action, goals=goals)
        if goals:
            self.violation("unexpected_action:" + action)

    def graph(self):
        def endpoints(topic, kind):
            method = self.get_publishers_info_by_topic if kind == "pub" else self.get_subscriptions_info_by_topic
            return sorted((e.node_name, e.node_namespace, bytes(e.endpoint_gid).hex()) for e in method(topic))

        pubs = {topic: endpoints(topic, "pub") for topic in VELOCITY_TOPICS}
        pubs["/map"] = endpoints("/map", "pub")
        subs = {topic: endpoints(topic, "sub") for topic in VELOCITY_TOPICS}
        actions = {name: endpoints(name + "/_action/status", "pub")
                   for name, _ in get_action_names_and_types(self)}
        self.watch_actions(actions)
        signature = {"publishers": pubs, "subscribers": subs, "actions": actions}
        if signature != self.graph_signature:
            self.row("graph", **signature)
            self.graph_signature = signature
        velocity_signature = ({topic: pubs[topic] for topic in VELOCITY_TOPICS}, subs)
        if self.velocity_signature != velocity_signature:
            self.velocity_signature = velocity_signature
            self.velocity_stable_at = monotonic()
        valid = all([e[:2] for e in pubs[topic]] == [(node, "/")] for topic, node in LINKS.items())
        for node, topic in (("velocity_smoother", "/cmd_vel_arbitrated"), ("collision_monitor", "/cmd_vel_smoothed")):
            valid &= {key for key in subs if any(e[:2] == (node, "/") for e in subs[key])} == {topic}
        return valid and monotonic() - self.velocity_stable_at >= QUIET_SECONDS, [e[:2] for e in pubs["/map"]] == [("map_server", "/")], all(
            len(actions.get(name, ())) == 1 for name in ACTIONS)

    def lifecycle(self, now):
        for name, (started, future) in list(self.life_pending.items()):
            if future.done():
                try:
                    self.life_seen[name] = (now, future.result().current_state.label)
                except (AttributeError, RuntimeError):
                    self.life_seen[name] = (now, "query_failed")
                del self.life_pending[name]
            elif now - started > 2.0:
                self.life[name].remove_pending_request(future)
                del self.life_pending[name]
        if now - self.life_at >= 0.8:
            self.life_at = now
            for name, client in self.life.items():
                if name not in self.life_pending and client.service_is_ready():
                    self.life_pending[name] = (now, client.call_async(GetState.Request()))
        return {name: label if now - at < 2.5 else "expired" for name, (at, label) in self.life_seen.items()}

    def stationary(self, now):
        # Retain enough history to intersect two fresh streams with different delivery cadence.
        history_s = QUIET_SECONDS + GT_MAX_GAP + MAX_GAP
        points = [(at, pose) for at, pose in self.gt.copy() if now - at <= history_s]
        for at, pose in points:
            if at <= self.fresh.get("gt", -1):
                continue
            self.fresh["gt"] = at
            self.counts["gt"] += 1
            self.row("gazebo_gt", at, **pose)
            if self.first_gt is None:
                self.first_gt = pose
            first = self.first_gt
            self.max_gt_distance = max(self.max_gt_distance, math.hypot(pose["x"]-first["x"], pose["y"]-first["y"]))
            self.max_gt_yaw = max(self.max_gt_yaw, abs(math.remainder(pose["yaw_rad"]-first["yaw_rad"], math.tau)))
        odom = [(at, v, w) for at, v, w in self.odom if now-at <= history_s]
        if not points or not odom:
            return False
        # Use only the newest uninterrupted suffix of each stream.
        for index in range(len(points)-1, 0, -1):
            if points[index][0] - points[index-1][0] > GT_MAX_GAP:
                points = points[index:]
                break
        for index in range(len(odom)-1, 0, -1):
            at, v, w = odom[index-1]
            if odom[index][0] - at > MAX_GAP or not (v < ODOM_LINEAR and w < ODOM_ANGULAR):
                odom = odom[index:]
                break
        overlap = min(points[-1][0], odom[-1][0]) - max(points[0][0], odom[0][0])
        return (overlap >= QUIET_SECONDS and self.max_gt_distance < GT_RADIUS and self.max_gt_yaw < GT_YAW
                and odom[-1][1] < ODOM_LINEAR and odom[-1][2] < ODOM_ANGULAR)

    def proof(self):
        now = monotonic()
        position = None
        try:
            transform = self.buffer.lookup_transform("map", "base_footprint", Time())
            self.advancing("pose", stamp(transform.header.stamp))
            position = {"xyz": vector(transform.transform.translation), "yaw": rotation(transform.transform.rotation),
                        "stamp_ns": self.stamps["pose"]}
        except TransformException:
            pass
        topology, map_source, actions = self.graph()
        life = self.lifecycle(now)
        stationary = self.stationary(now)
        try:
            arbiter = motion_state(runtime.socket_path(self.run), self.run.name)
        except (OSError, ValueError):
            arbiter = {}
        if arbiter.get("owner") is not None or arbiter.get("lease_handle_present") or arbiter.get("armed_action"):
            self.violation("unexpected_lease_or_arm")
        if any((self.run / "control/submissions").glob("*.json")):
            self.violation("unexpected_submission_journal")
        marker = self.run / "control/stop_worker_ready.json"
        ready_worker = marker.exists() and read_json(marker).get("run_id") == self.run.name
        arbiter_sample = arbiter.get("snapshot") or {}
        now = monotonic()
        ages = {signal: now - self.fresh[signal] if signal in self.fresh else None for signal in MAX_AGE}
        reasons = [signal + "_stale" for signal, age in ages.items() if age is None or age > MAX_AGE[signal]]
        checks = {"map_current": bool(self.map_data and self.map_data["frame"] == "map" and map_source),
                  "lifecycle_active": LIFECYCLE <= {name for name, label in life.items() if label == "active"},
                  "nav_servers": actions, "stationary": stationary, "topology": topology,
                  "stop_worker": ready_worker,
                  "arbiter": bool(arbiter.get("ok") and arbiter.get("state") == "IDLE"
                                  and arbiter.get("ready") and arbiter.get("restful")
                                  and arbiter.get("owner") is None and arbiter.get("topology_verified")
                                  and arbiter_sample.get("run_id") == self.run.name
                                  and 0 <= now - arbiter_sample["snapshot_created_at"] < 0.5)}
        reasons.extend(name for name, ok in checks.items() if not ok)
        proof = {**self.identity, "monotonic": now, "ready": not reasons and not self.violations,
                 "reasons": reasons, "violations": sorted(self.violations), "ages": ages,
                 "counts": dict(self.counts), "stamps_ns": dict(self.stamps), "map": self.map_data,
                 "pose": position, "lifecycle": life, "checks": checks, "arbiter": arbiter,
                 "gt_max_displacement_m": self.max_gt_distance, "gt_max_yaw_rad": self.max_gt_yaw}
        atomic_json(self.run / "proof.json", proof)
        self.row("proof", **{k: v for k, v in proof.items() if k not in {"run_id", "monotonic"}})


def main():
    run = Path(sys.argv[1])
    rclpy.init()
    with (run / "telemetry.jsonl").open("x", encoding="utf-8", buffering=1) as stream:
        node = Observer(run, stream)
        node.row("observer_started")
        (run / "observer.started").touch()
        try:
            next_proof = monotonic()
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.04)
                if monotonic() >= next_proof:
                    node.proof()
                    next_proof = monotonic() + 0.16
        except KeyboardInterrupt:
            pass
        finally:
            node.end.set()
            node.gt_thread.join(timeout=1)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
