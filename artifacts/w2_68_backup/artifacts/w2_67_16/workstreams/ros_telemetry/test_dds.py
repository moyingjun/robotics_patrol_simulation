"""Deterministic end-to-end tests using native ROS publishers and subscriptions."""
from array import array
from base64 import b64decode
from dataclasses import replace
from math import cos, pi, sin
import json
import time
import unittest
import zlib

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav2_msgs.msg import CollisionMonitorState, Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from telemetry_collector import DEFAULT_STREAMS, TelemetryCollector, grid_cell_center, grid_world_to_cell

PREFIX = "/c6_fixture"
RELIABLE = QoSProfile(depth=8)
DURABLE = QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def stream_topic(key):
    return PREFIX + DEFAULT_STREAMS[key].topic


def wait_for(predicate, timeout=6):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(0.025)
    raise AssertionError("condition did not become true")


def sample_scan(ranges=(2.0, float("inf"), float("-inf"), float("nan"))):
    msg = LaserScan()
    msg.header.frame_id, msg.header.stamp.sec = "base_scan", 8
    msg.angle_min, msg.angle_max, msg.angle_increment = -0.5, 1.0, 0.5
    msg.range_min, msg.range_max = 0.1, 20.0
    msg.ranges = array("f", ranges)
    msg.intensities = array("f", (0.0, 2.0, 0.0, 5.0))
    return msg


def sample_grid(stamp=7):
    msg = OccupancyGrid()
    msg.header.frame_id, msg.header.stamp.sec = "map", stamp
    msg.info.width, msg.info.height, msg.info.resolution = 3, 2, 0.5
    msg.info.origin.position.x, msg.info.origin.position.y = 2.0, 3.0
    msg.info.origin.orientation.z, msg.info.origin.orientation.w = sin(pi / 4), cos(pi / 4)
    msg.data = array("b", (-1, 0, 100, 0, 25, -1))
    return msg


def tf(parent, child, stamp, x):
    msg = TransformStamped()
    msg.header.frame_id, msg.header.stamp.sec, msg.child_frame_id = parent, stamp, child
    msg.transform.translation.x, msg.transform.rotation.w = float(x), 1.0
    return msg


class CollectorDDSTests(unittest.TestCase):
    def setUp(self):
        self.context = Context()
        self.context.init(args=[])
        self.node = Node("c6_message_fixture", context=self.context)
        self.collectors = []

    def tearDown(self):
        for collector in self.collectors:
            collector.close()
        self.node.destroy_node()
        self.context.try_shutdown()

    def collector(self, **kwargs):
        streams = {
            key: replace(spec, topic=PREFIX + spec.topic,
                         stale_after_s=0.55 if key == "scan" else spec.stale_after_s)
            for key, spec in DEFAULT_STREAMS.items() if spec.topic
        }
        result = TelemetryCollector(streams=streams, discovery_period_s=0.10, **kwargs)
        self.collectors.append(result)
        result.start("fixture-A")
        return result

    def publisher(self, key, typ, qos=RELIABLE):
        return self.node.create_publisher(typ, stream_topic(key), qos)

    @staticmethod
    def event(collector, key):
        return wait_for(lambda: collector.latest_snapshot()["events"].get(key))

    def test_native_types_path_collision_motion_and_status(self):
        collector = self.collector()
        path = Path()
        path.header.stamp.sec, path.header.frame_id = 20, "odom"
        child = PoseStamped()
        child.header.stamp.sec, child.header.stamp.nanosec, child.header.frame_id = 19, 23, "child_frame"
        child.pose.position.x, child.pose.position.y, child.pose.position.z = 2.0, 3.0, 4.0
        child.pose.orientation.z, child.pose.orientation.w = 0.6, 0.8
        path.poses = [child]
        pub = self.publisher("local_trajectory", Path)
        wait_for(pub.get_subscription_count)
        pub.publish(path)
        event = self.event(collector, "local_trajectory")
        self.assertEqual((event["stamp_ns"], event["frame_id"], event["message_type"]),
                         (20_000_000_000, "odom", "nav_msgs/msg/Path"))
        self.assertEqual(event["payload"]["poses"][0],
                         {"stamp_ns": 19_000_000_023, "frame_id": "child_frame",
                          "position": {"x": 2.0, "y": 3.0, "z": 4.0},
                          "orientation": {"x": 0.0, "y": 0.0, "z": 0.6, "w": 0.8}})
        status = GoalStatusArray()
        row = GoalStatus()
        row.goal_info.goal_id.uuid = array("B", range(16))
        row.goal_info.stamp.sec, row.status = 3, GoalStatus.STATUS_EXECUTING
        status.status_list = [row]
        pub = self.publisher("navigation_status", GoalStatusArray, DURABLE)
        pub.publish(status)
        event = self.event(collector, "navigation_status")
        self.assertIsNone(event["stamp_ns"])
        self.assertEqual(event["payload"]["goals"],
                         [{"goal_id": "000102030405060708090a0b0c0d0e0f",
                           "accepted_stamp_ns": 3_000_000_000, "status": 2}])
        pub = self.publisher("safety_status", CollisionMonitorState)
        wait_for(pub.get_subscription_count)
        pub.publish(CollisionMonitorState(action_type=CollisionMonitorState.STOP, polygon_name="near"))
        event = self.event(collector, "safety_status")
        self.assertEqual(event["payload"], {"action_type": 1, "polygon_name": "near"})
        pub = self.publisher("cmd_vel", TwistStamped)
        wait_for(pub.get_subscription_count)
        motion = TwistStamped()
        motion.header.frame_id, motion.header.stamp.nanosec = "base_link", 9
        pub.publish(motion)
        event = self.event(collector, "cmd_vel")
        self.assertEqual(event["stamp_ns"], 9)
        self.assertEqual(event["payload"]["linear"], {"x": 0.0, "y": 0.0, "z": 0.0})
        self.assertEqual(collector.health()["channels"]["arbiter_status"]["reason"], "no_verified_topic")

    def test_scan_qos_expiry_disconnect_recovery_and_type_mismatch(self):
        collector = self.collector()
        pub = self.publisher("scan", LaserScan, SENSOR)
        wait_for(pub.get_subscription_count)
        pub.publish(sample_scan())
        event = self.event(collector, "scan")
        json.dumps(event, allow_nan=False)
        self.assertEqual(event["frame_id"], "base_scan")
        self.assertEqual(event["stamp_ns"], 8_000_000_000)
        self.assertEqual(event["payload"]["ranges"], [2.0, None, None, None])
        self.assertEqual(event["payload"]["range_special"],
                         {"positive_infinity": [1], "negative_infinity": [2], "nan": [3]})
        self.assertEqual(event["payload"]["angle_min"], -0.5)
        self.assertEqual(event["payload"]["angle_increment"], 0.5)
        self.assertEqual(collector.health()["channels"]["scan"]["qos"]["reliability"], "BEST_EFFORT")

        def health_is(status, reason=None):
            stream = collector.health()["channels"]["scan"]
            return stream["status"] == status and (reason is None or stream["reason"] == reason)

        wait_for(lambda: health_is("STALE", "sample_expired"))
        self.node.destroy_publisher(pub)
        wait_for(lambda: health_is("STALE", "publisher_disconnected"))
        wrong = self.publisher("scan", String)
        wait_for(lambda: health_is("NOT_AVAILABLE", "unsupported_message_type"))
        self.assertNotIn("scan", collector.latest_snapshot()["events"])
        self.assertEqual(wrong.get_subscription_count(), 0)
        self.node.destroy_publisher(wrong)
        restarted = self.publisher("scan", LaserScan)
        wait_for(restarted.get_subscription_count)
        restarted.publish(sample_scan((3.5,)))
        fresh = self.event(collector, "scan")
        wait_for(lambda: health_is("OK"))
        self.assertGreater(fresh["sequence"], event["sequence"])
        self.assertEqual(fresh["payload"]["ranges"], [3.5])
        self.assertEqual(collector.health()["channels"]["scan"]["qos"]["reliability"], "RELIABLE")

    def test_tf_interpolates_at_odom_stamp_and_never_uses_latest(self):
        static = self.publisher("tf_static", TFMessage, DURABLE)
        static.publish(TFMessage(transforms=[tf("base_footprint", "base_link", 0, 3)]))
        collector = self.collector()
        dynamic = self.publisher("tf", TFMessage)
        odom = self.publisher("odom", Odometry)
        wait_for(lambda: dynamic.get_subscription_count() and odom.get_subscription_count())
        self.event(collector, "tf_static")
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id, msg.header.stamp.sec = "odom", "base_footprint", 12
        dynamic.publish(TFMessage(transforms=[tf("map", "odom", 10, 1), tf("odom", "base_footprint", 10, 10)]))
        odom.publish(msg)
        self.event(collector, "odom")
        self.assertNotIn("pose", collector.latest_snapshot()["events"])
        dynamic.publish(TFMessage(transforms=[tf("map", "odom", 14, 5), tf("odom", "base_footprint", 14, 18)]))
        event = self.event(collector, "pose")
        self.assertEqual(event["stamp_ns"], 12_000_000_000)
        self.assertAlmostEqual(event["payload"]["position"]["x"], 20.0)  # 3 + 14 + 3.
        msg.header.stamp.sec = 15
        odom.publish(msg)
        time.sleep(0.12)
        self.assertEqual(collector.latest_snapshot()["events"]["pose"]["stamp_ns"], 12_000_000_000)
        dynamic.publish(TFMessage(transforms=[tf("map", "odom", 16, 7), tf("odom", "base_footprint", 16, 22)]))
        wait_for(lambda: collector.latest_snapshot()["events"]["pose"]["stamp_ns"] == 15_000_000_000)

    def test_rotated_map_durable_replay_and_unsigned_raw_costmap(self):
        grid = self.publisher("map", OccupancyGrid, DURABLE)
        grid.publish(sample_grid())
        collector = self.collector()
        event = self.event(collector, "map")
        payload = event["payload"]
        self.assertEqual((payload["width"], payload["height"], payload["resolution"]), (3, 2, 0.5))
        self.assertAlmostEqual(payload["origin_yaw"], pi / 2)
        self.assertEqual(list(array("b", zlib.decompress(b64decode(payload["data"])))), [-1, 0, 100, 0, 25, -1])
        x, y = grid_cell_center(payload, 2, 1)
        self.assertAlmostEqual(x, 1.25)
        self.assertAlmostEqual(y, 4.25)
        self.assertEqual(grid_world_to_cell(payload, x, y), (2, 1))
        self.assertIsNone(grid_world_to_cell(payload, 8, 8))
        pub = self.publisher("local_costmap_raw", Costmap, DURABLE)
        msg = Costmap()
        msg.metadata.size_x, msg.metadata.size_y, msg.metadata.resolution = 2, 2, 0.5
        msg.metadata.origin.orientation.w = 1.0
        msg.data = array("B", (0, 128, 254, 255))
        pub.publish(msg)
        raw = self.event(collector, "local_costmap_raw")["payload"]
        self.assertEqual(raw["cell_type"], "uint8")
        self.assertEqual(list(zlib.decompress(b64decode(raw["data"]))), [0, 128, 254, 255])

    def test_run_rotation_rejects_cached_durable_samples(self):
        grid = self.publisher("map", OccupancyGrid, DURABLE)
        grid.publish(sample_grid())
        static = self.publisher("tf_static", TFMessage, DURABLE)
        static.publish(TFMessage(transforms=[tf("base_footprint", "base_link", 0, 3)]))
        collector = self.collector()
        self.event(collector, "map")
        self.event(collector, "tf_static")
        collector.start("fixture-B")
        wait_for(lambda: collector.health()["dropped"]["ingress"].get("before_run_boundary", 0) >= 2)
        self.assertEqual(collector.latest_snapshot()["events"], {})
        self.assertEqual(collector.drain_events(100), [])
        self.assertEqual(collector.health()["last_sequence"], 0)
        grid.publish(sample_grid(31))
        current = self.event(collector, "map")
        self.assertEqual(current["run_id"], "fixture-B")
        self.assertEqual(current["sequence"], 1)
        self.assertEqual(current["stamp_ns"], 31_000_000_000)
        self.assertNotIn("tf_static", collector.latest_snapshot()["events"])
        collector.start("fixture-B")
        self.assertEqual(collector.latest_snapshot()["events"]["map"], current)
        collector.close()
        collector.close()
        self.assertEqual(collector.health()["state"], "IDLE")
        self.assertEqual(collector.drain_events(100), [])

        collector.start("fixture-B")
        wait_for(lambda: collector.health()["dropped"]["ingress"].get("before_run_boundary"))
        self.assertNotIn("tf_static", collector.latest_snapshot()["events"])
        self.assertEqual(self.event(collector, "map")["stamp_ns"], 31_000_000_000)

    def test_bounded_ingress_queue_output_and_detached_snapshots(self):
        collector = self.collector(event_capacity=3, event_byte_capacity=3000,
                                   ingress_capacity=4, max_message_bytes=768)
        pub = self.publisher("scan", LaserScan)
        wait_for(pub.get_subscription_count)
        pub.publish(sample_scan([1.0] * 600))
        wait_for(lambda: collector.health()["dropped"]["ingress"].get("oversize"))
        for i in range(18):
            pub.publish(sample_scan((float(i),)))
            time.sleep(0.022)
        wait_for(lambda: collector.health()["dropped"].get("event_evictions"))
        stats = collector.health()
        self.assertLessEqual(stats["ingress_depth"], 4)
        self.assertLessEqual(stats["event_depth"], 3)
        self.assertLessEqual(stats["event_bytes"], 3000)
        self.assertEqual(collector.drain_events(0), [])
        events = collector.drain_events(10)
        self.assertEqual(len(events), 3)
        self.assertEqual([e["sequence"] for e in events],
                         list(range(events[0]["sequence"], events[0]["sequence"] + 3)))
        self.assertEqual(collector.drain_events(10), [])
        fresh = collector.latest_snapshot()
        fresh["events"]["scan"]["payload"].clear()
        self.assertTrue(collector.latest_snapshot()["events"]["scan"]["payload"])

    def test_collector_graph_has_no_outbound_endpoints(self):
        collector = self.collector()
        name = collector.health()["node_name"]
        wait_for(lambda: (name, "/") in self.node.get_node_names_and_namespaces())
        self.assertEqual(self.node.get_publisher_names_and_types_by_node(name, "/"), [])
        self.assertEqual(self.node.get_client_names_and_types_by_node(name, "/"), [])
        self.assertEqual(self.node.get_service_names_and_types_by_node(name, "/"), [])
        for key in ("cmd_vel", "cmd_vel_nav", "cmd_vel_smoothed", "cmd_vel_arbitrated"):
            self.assertEqual(self.node.get_publishers_info_by_topic(DEFAULT_STREAMS[key].topic), [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
