"""Read-only ROS graph attestation for the isolated mission runtime."""
import json
import os
from pathlib import Path
from time import monotonic
import rclpy
from rclpy.action import get_action_names_and_types

rclpy.init()
node = rclpy.create_node("w26709_graph_observer")
TOPICS = ["/cmd_vel_nav", "/cmd_vel_arbitrated", "/cmd_vel_smoothed", "/cmd_vel", "/cmd_vel_dock_disabled"]
try:
    deadline = monotonic() + 3.2
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.12)
    info = {}
    for topic in TOPICS:
        info[topic] = {
            "publishers": [x.node_name for x in node.get_publishers_info_by_topic(topic)],
            "subscribers": [x.node_name for x in node.get_subscriptions_info_by_topic(topic)],
        }
    result = {"monotonic": monotonic(), "domain": os.getenv("ROS_DOMAIN_ID"),
              "network_namespace": os.readlink("/proc/self/ns/net"),
              "mount_namespace": os.readlink("/proc/self/ns/mnt"),
              "shm_device": Path("/dev/shm").stat().st_dev,
              "actions": get_action_names_and_types(node), "topics": info}
    print(json.dumps(result, indent=2))
finally:
    node.destroy_node()
    rclpy.try_shutdown()
