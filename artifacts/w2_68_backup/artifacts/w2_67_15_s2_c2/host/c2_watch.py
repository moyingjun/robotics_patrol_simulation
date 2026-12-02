"""Read-only recorder of the Nav2 command chain during real C2 driving.

Samples the full chain controller -> arbiter -> velocity smoother -> collision
monitor -> Gazebo as seen on the topics, plus action status, odometry, AMCL and
the collision-monitor state.  Writes JSONL, one row every 100 ms.
"""
import json
import math
import signal
from pathlib import Path
import sys
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.msg import CollisionMonitorState
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

TOPICS = ["/cmd_vel_nav", "/cmd_vel_arbitrated", "/cmd_vel_smoothed", "/cmd_vel"]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def main(run_dir):
    run = Path(run_dir).resolve()
    rclpy.init()
    node = Node("c2_watch", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    data = {"status": None, "cmd": {}, "collision": None, "odom": None, "amcl": None}
    out = (run / "c2-watch.jsonl").open("x", encoding="utf-8", buffering=1)
    started = monotonic()
    graph_written = False

    def on_status(msg):
        data["status"] = [[bytes(int(part) for part in row.goal_info.goal_id.uuid).hex(),
                           int(row.status)] for row in msg.status_list]

    def make_cmd(topic):
        def handler(msg):
            data["cmd"][topic] = {"linear": msg.linear.x, "angular": msg.angular.z}
        return handler

    def on_collision(msg):
        data["collision"] = {"state": int(getattr(msg, "state", -1)),
                             "polygon": getattr(msg, "polygon_name", "")}

    def on_odom(msg):
        t = msg.pose.pose
        data["odom"] = {"x": t.position.x, "y": t.position.y, "yaw": yaw(t.orientation),
                        "v": math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y),
                        "w": abs(msg.twist.twist.angular.z)}

    def on_amcl(msg):
        t = msg.pose.pose
        data["amcl"] = {"x": t.position.x, "y": t.position.y, "yaw": yaw(t.orientation)}

    node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", on_status, 10)
    for topic in TOPICS:
        node.create_subscription(Twist, topic, make_cmd(topic), qos_profile_sensor_data)
    node.create_subscription(CollisionMonitorState, "/collision_monitor_state", on_collision, 10)
    node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl, 10)

    def graph():
        return {
            "actions": sorted({name.removesuffix("/_action/status")
                               for name, _ in node.get_topic_names_and_types()
                               if name.endswith("/_action/status")}),
            "publishers": {topic: [[e.node_name, e.node_namespace] for e in
                                   node.get_publishers_info_by_topic(topic)] for topic in
                           [*TOPICS, "/collision_monitor_state", "/navigate_to_pose/_action/status"]},
            "subscribers": {topic: [[e.node_name, e.node_namespace] for e in
                                    node.get_subscriptions_info_by_topic(topic)] for topic in TOPICS},
        }

    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    next_row = started
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = monotonic()
            if not graph_written and now - started >= 3.0:
                try:
                    payload = graph()
                except Exception as error:  # noqa: BLE001 - topology is detail, not data
                    payload = {"graph_error": f"{type(error).__name__}: {error}"}
                out.write(json.dumps({"event": "graph", "monotonic": now, **payload}) + "\n")
                graph_written = True
            if now < next_row:
                continue
            next_row = now + 0.1
            out.write(json.dumps({"event": "sample", "monotonic": now,
                                  "status": data["status"], "cmd": data["cmd"],
                                  "collision": data["collision"], "odom": data["odom"],
                                  "amcl": data["amcl"]}, allow_nan=False) + "\n")
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
