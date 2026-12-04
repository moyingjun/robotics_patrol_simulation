"""Bring up the real C5 sensor/Nav2 stack with only GZ_TO_ROS bridges and no action clients."""
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
import yaml

from telemetry_collector import TelemetryCollector, grid_cell_center, grid_world_to_cell

HERE = Path(__file__).resolve().parent
ART = HERE.parents[2]
C5 = (ART / "w2_67_15_s2_c5_r1/core/runs/w267s2c5r1_20261130T061742_352ce5e3/derived")
SCENE = ART / "inventory_mapping"
SHARE = Path("/opt/ros/jazzy/share")

MEASURE = {
    "sensor_msgs/msg/LaserScan", "nav_msgs/msg/Odometry", "tf2_msgs/msg/TFMessage",
    "nav_msgs/msg/Path", "nav_msgs/msg/OccupancyGrid", "nav2_msgs/msg/Costmap",
    "nav2_msgs/msg/CollisionMonitorState", "geometry_msgs/msg/Twist",
    "geometry_msgs/msg/TwistStamped", "lifecycle_msgs/msg/TransitionEvent",
    "action_msgs/msg/GoalStatusArray", "slam_toolbox/msg/PoseGraph",
    "geometry_msgs/msg/PoseWithCovarianceStamped",
}


def measure(label, seconds, collector):
    rclpy.init()
    node = rclpy.create_node("c6_interface_probe", enable_rosout=False, start_parameter_services=False)
    observations = {}
    began = time.monotonic()

    def receive(msg, row):
        now = time.monotonic()
        row["first"] = row.get("first", now)
        row["last"] = now
        row["samples"] += 1
        if hasattr(msg, "header"):
            row["frame_id"] = msg.header.frame_id
        if hasattr(msg, "transforms"):
            row["edges"] = sorted(set(row.get("edges", [])) | {
                f"{tf.header.frame_id}->{tf.child_frame_id}" for tf in msg.transforms
            })
        if hasattr(msg, "linear") or hasattr(msg, "twist") and hasattr(msg.twist, "linear"):
            twist = msg if hasattr(msg, "linear") else msg.twist
            row["nonzero"] = row.get("nonzero", 0) + int(any(
                abs(getattr(vector, axis)) > 1e-6
                for vector in (twist.linear, twist.angular) for axis in ("x", "y", "z")
            ))

    try:
        while time.monotonic() - began < seconds:
            for topic, types in node.get_topic_names_and_types():
                for typ in set(types) & MEASURE:
                    key = (topic, typ)
                    if key in observations:
                        continue
                    publishers = [
                        ep for ep in node.get_publishers_info_by_topic(topic) if ep.topic_type == typ
                    ]
                    if not publishers:
                        continue
                    row = {"samples": 0, "publishers": [
                        {"node": ep.node_namespace.rstrip("/") + "/" + ep.node_name,
                         "reliability": ep.qos_profile.reliability.name,
                         "durability": ep.qos_profile.durability.name} for ep in publishers
                    ]}
                    observations[key] = row
                    node.create_subscription(
                        get_message(typ), topic, lambda msg, row=row: receive(msg, row),
                        QoSProfile(
                            depth=10,
                            reliability=ReliabilityPolicy.RELIABLE
                            if all(ep.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                                   for ep in publishers) else ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL
                            if all(ep.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                                   for ep in publishers) else DurabilityPolicy.VOLATILE,
                        ),
                    )
            rclpy.spin_once(node, timeout_sec=0.08)
        print(json.dumps({"graph": label, "window_s": seconds, "net": os.readlink("/proc/self/ns/net"),
                          "ros_domain": node.context.get_domain_id(),
                          "nodes": sorted(node.get_node_names_and_namespaces())}), flush=True)
        for (topic, typ), row in sorted(observations.items()):
            first, last = row.pop("first", None), row.pop("last", None)
            hz = round((row["samples"] - 1) / (last - first), 2) if first != last else None
            print(json.dumps({"topic": topic, "type": typ, "hz": hz, **row}), flush=True)
        assert observations.get(("/scan", "sensor_msgs/msg/LaserScan"), {}).get("samples", 0) > 5
        assert observations.get(("/map", "nav_msgs/msg/OccupancyGrid"), {}).get("samples", 0) > 0
        verify_collector(node, collector, label)
        if label == "nav":
            for topic in ("/local_costmap/costmap", "/global_costmap/costmap"):
                assert observations.get((topic, "nav_msgs/msg/OccupancyGrid"), {}).get("samples", 0) > 0
            assert ("/optimal_trajectory", "nav_msgs/msg/Path") in observations
        assert all(row.get("nonzero", 0) == 0 for row in observations.values())
    finally:
        node.destroy_node()
        rclpy.shutdown()


def verify_collector(probe, collector, label):
    snapshot = collector.latest_snapshot()
    events, health = snapshot["events"], snapshot["health"]
    channels = health["channels"]
    for key in ("scan", "odom", "tf", "tf_static", "pose", "map", "global_costmap", "local_costmap",
                "global_costmap_raw", "local_costmap_raw", "local_trajectory", "global_path",
                "slam_status", "slam_pose", "navigation_status", "navigation_lifecycle",
                "safety_status", "safety_lifecycle", "cmd_vel", "arbiter_status"):
        print(json.dumps({"collector": key, **channels[key]}, ensure_ascii=False), flush=True)
    node_name = health["node_name"]
    pubs = probe.get_publisher_names_and_types_by_node(node_name, "/")
    services = probe.get_service_names_and_types_by_node(node_name, "/")
    clients = probe.get_client_names_and_types_by_node(node_name, "/")
    print(json.dumps({"collector_outbound": {"publishers": pubs, "services": services, "clients": clients}}),
          flush=True)
    assert pubs == services == clients == []
    assert health["state"] == "RUNNING" and not health["dropped"].get("conversion_errors")
    for key in ("scan", "odom", "tf", "tf_static", "pose", "map"):
        assert channels[key]["status"] == "OK", (key, channels[key])
    frames = events["tf_static"]["payload"]["transforms"]
    assert any(t["frame_id"] == "base_footprint" and t["child_frame_id"] == "base_link" for t in frames)
    scan = events["scan"]
    assert scan["frame_id"] == "base_scan" and scan["payload"]["angle_increment"] > 0
    assert len(scan["payload"]["ranges"]) >= 360
    latest_pose = events["pose"]
    assert latest_pose["frame_id"] == "map" and latest_pose["payload"]["child_frame_id"] == "base_link"
    assert latest_pose["stamp_ns"] > 0 and latest_pose["stamp_ns"] == latest_pose["payload"]["odom_stamp_ns"]
    assert latest_pose["stamp_ns"] <= events["odom"]["stamp_ns"]
    assert any(e["kind"] == "odom" and e["stamp_ns"] == latest_pose["stamp_ns"]
               for e in collector.drain_events(512))
    grid = events["map"]["payload"]
    assert grid_world_to_cell(grid, *grid_cell_center(grid, grid["width"] // 2, 0)) == (grid["width"] // 2, 0)
    if label == "nav":
        for key in ("local_costmap", "global_costmap", "local_costmap_raw", "global_costmap_raw",
                    "safety_lifecycle"):
            assert channels[key]["status"] == "OK", (key, channels[key])
        for key in ("local_trajectory", "global_path", "navigation_status", "safety_status"):
            assert channels[key]["reason"] == "awaiting_sample", (key, channels[key])
    else:
        assert channels["slam_status"]["status"] == "OK"
        assert events["slam_status"]["payload"]["goal_state"]["label"] == "active"
    late = TelemetryCollector()
    try:
        late.start("isolated-" + label)
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline:
            states = late.health()["channels"]
            if all(states[k]["status"] == "OK" for k in ("map", "tf_static")):
                break
            time.sleep(0.05)
        assert all(states[k]["status"] == "OK" for k in ("map", "tf_static")), states
        print(json.dumps({"late_join": {k: states[k]["qos"] for k in ("map", "tf_static")}}), flush=True)
    finally:
        late.close()
    print(json.dumps({"verified_live_pose": latest_pose["payload"], "stamp_ns": latest_pose["stamp_ns"],
                      "map_dimensions": [grid["width"], grid["height"]], "drops": health["dropped"]}), flush=True)

def start(name, args, scratch):
    with (scratch / f"{name}.log").open("wb") as log:
        return subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(child):
    if child.poll() is not None:
        return
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(child.pid, sig)
            child.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def activate_slam(collector):
    # Test-harness lifecycle setup only. The collector has no service clients.
    rclpy.init()
    node = rclpy.create_node("c6_slam_fixture_setup")
    try:
        client = node.create_client(ChangeState, "/slam_toolbox/change_state")
        assert client.wait_for_service(timeout_sec=15)
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline:
            if collector.health()["channels"]["slam_status"]["reason"] == "awaiting_sample":
                break
            time.sleep(0.05)
        else:
            raise AssertionError("collector did not discover the SLAM lifecycle publisher")
        time.sleep(0.4)
        for transition_id in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            future = client.call_async(ChangeState.Request(transition=Transition(id=transition_id)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            assert future.done() and future.result().success
            print(json.dumps({"isolated_slam_transition": transition_id, "success": True}), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

def main():
    os.environ["GZ_SIM_RESOURCE_PATH"] = ":".join(map(str, (
        SCENE / "models", ART / "shelf_assets/models", SHARE / "nav2_minimal_tb3_sim/models", SHARE
    )))
    os.environ["SDF_PATH"] = os.environ["GZ_SIM_RESOURCE_PATH"]
    with tempfile.TemporaryDirectory(prefix="c6-live-") as tmp:
        scratch = Path(tmp)
        for source in C5.iterdir():
            (scratch / source.name).write_bytes(source.read_bytes())
        bringup = scratch / "bringup_closeout.launch.py"
        launch_text = bringup.read_text()
        bringup.write_text(re.sub(r"/tmp/[^'\x22\n]+/navigation_closeout\.launch\.py",
                                  str(scratch / "navigation_closeout.launch.py"), launch_text))
        bridge = yaml.safe_load((SHARE / "nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml").read_text())
        sensor_bridges = [entry for entry in bridge if entry["direction"] == "GZ_TO_ROS"]
        print("Bridge directions:", [(entry["topic_name"], entry["direction"]) for entry in sensor_bridges],
              flush=True)
        (scratch / "bridge.yaml").write_text(yaml.safe_dump(sensor_bridges))
        children = []
        collector = TelemetryCollector(event_capacity=512)
        collector.start("isolated-" + (sys.argv[1] if len(sys.argv) > 1 else "nav"))
        try:
            children.append(start("gazebo", ["gz", "sim", "-s", "-r", str(SCENE / "world/w257_scn_a.sdf")], scratch))
            time.sleep(6)
            spawn = start("spawn", ["ros2", "run", "ros_gz_sim", "create",
                                   "-name", "turtlebot3_waffle", "-file", str(scratch / "robot.sdf"),
                                   "-x", "-2.60", "-y", "0", "-z", "0.01"], scratch)
            children.append(spawn)
            assert spawn.wait(timeout=35) == 0
            children.append(start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                                              "--ros-args", "-p", f"config_file:={scratch / 'bridge.yaml'}",
                                              "-p", "use_sim_time:=true"], scratch))
            urdf = (ART.parent / "indoor_patrol/warehouse/robot/turtlebot3_waffle.urdf").read_text()
            children.append(start("robot_state", ["ros2", "run", "robot_state_publisher", "robot_state_publisher",
                                                   "--ros-args", "-p", "use_sim_time:=true",
                                                   "-p", f"robot_description:={urdf}"], scratch))
            mode = sys.argv[1] if len(sys.argv) > 1 else "nav"
            if mode == "nav":
                args = ["ros2", "launch", str(scratch / "bringup_closeout.launch.py"),
                        f"map:={SCENE / 'maps/slam/w257_slam_map.yaml'}",
                        f"params_file:={scratch / 'nav2_closeout.yaml'}", "use_sim_time:=true",
                        "autostart:=true", "slam:=False", "use_composition:=False", "use_localization:=True"]
            elif mode == "slam":
                args = ["ros2", "launch", "slam_toolbox", "online_sync_launch.py",
                        "use_sim_time:=true", "autostart:=false"]
            else:
                raise ValueError(mode)
            children.append(start(mode, args, scratch))
            if mode == "slam":
                activate_slam(collector)
            measure(mode, 28 if mode == "nav" else 17, collector)
            for child in children:
                assert child is spawn or child.poll() is None
        except BaseException:
            for source in sorted(scratch.glob("*.log")):
                print(f"--- {source.name} ---\n" + "\n".join(source.read_text(errors="replace").splitlines()[-35:]),
                      flush=True)
            raise
        finally:
            collector.close()
            for child in reversed(children):
                stop(child)
            print("Child exit codes:", [child.poll() for child in children], flush=True)


if __name__ == "__main__":
    main()
