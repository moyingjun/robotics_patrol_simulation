"""Passively record the real Nav2 path and final velocity inside the candidate."""
import json
from math import fsum, hypot
from pathlib import Path
import sys
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as RosPath
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data


def main():
    parent, output = sys.argv[1:]
    process = Path("/proc") / parent
    rclpy.init()
    node = rclpy.create_node("w26710_observer")
    start = monotonic()
    next_speed = start
    with Path(output).open("a", encoding="utf-8", buffering=1) as stream:
        def record(event, **payload):
            stream.write(json.dumps({"monotonic": monotonic(), "event": event, **payload}) + "\n")

        def path(msg):
            points = [(round(p.pose.position.x, 4), round(p.pose.position.y, 4)) for p in msg.poses]
            distance = fsum(hypot(x - a, y - b) for (a, b), (x, y) in zip(points, points[1:]))
            record("nav2_path", frame=msg.header.frame_id, length_m=round(distance, 4), points=points)

        def speed(msg):
            nonlocal next_speed
            if monotonic() >= next_speed:
                record("subsampled_cmd_vel", vx=msg.linear.x, wz=msg.angular.z)
                next_speed = monotonic() + .4

        node.create_subscription(RosPath, "/plan", path, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", speed, qos_profile_sensor_data)
        try:
            while process.exists() and monotonic() - start < 480:
                rclpy.spin_once(node, timeout_sec=.3)
        except ExternalShutdownException:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
