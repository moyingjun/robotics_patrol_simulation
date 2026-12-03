"""Verify a native /optimal_trajectory from the installed MPPI plugin over DDS."""
import json
from pathlib import Path
import subprocess
import sys
import time

from rclpy.context import Context
from rclpy.node import Node

from telemetry_collector import TelemetryCollector

HERE = Path(__file__).resolve().parent
PARAMS = (HERE.parents[2] / "w2_67_15_s2_c5_r1/core/runs/w267s2c5r1_20261130T061742_352ce5e3"
          "/derived/nav2_closeout.yaml")


def main(binary):
    collector = TelemetryCollector()
    context = Context()
    context.init(args=[])
    graph = Node("c6_mppi_observer", context=context)
    try:
        collector.start("isolated-mppi-message-test")
        with subprocess.Popen([binary, "--ros-args", "--params-file", str(PARAMS),
                               "-p", "use_sim_time:=false"]) as child:
            try:
                events = []
                deadline = time.monotonic() + 12
                while time.monotonic() < deadline and len(events) < 12 and child.poll() is None:
                    events.extend(event for event in collector.drain_events(64)
                                  if event["kind"] == "local_trajectory")
                    time.sleep(0.045)
                assert len(events) >= 12, (len(events), collector.health())
                channel = collector.health()["channels"]["local_trajectory"]
                assert channel["publishers"] == ["/controller_server"]
                for event in events:
                    assert event["topic"] == "/optimal_trajectory"
                    assert event["message_type"] == "nav_msgs/msg/Path"
                    assert event["stamp_ns"] > 0 and len(event["payload"]["poses"]) > 10
                    assert event["payload"]["poses"][-1]["position"]["x"] > 0.01
                motion_topics = ("/cmd_vel", "/cmd_vel_nav", "/cmd_vel_arbitrated", "/cmd_vel_smoothed")
                assert not any(graph.get_publishers_info_by_topic(topic) for topic in motion_topics)
                assert not any("/_action/" in name for name, _ in graph.get_service_names_and_types())
                print(json.dumps({
                    "native_mppi": channel, "samples": len(events),
                    "poses": len(events[-1]["payload"]["poses"]),
                    "frame_id": events[-1]["frame_id"], "stamp_ns": events[-1]["stamp_ns"],
                    "last_pose": events[-1]["payload"]["poses"][-1],
                    "observed_ros_stamp_hz": round((len(events) - 1) * 1e9 /
                                                   (events[-1]["stamp_ns"] - events[0]["stamp_ns"]), 2),
                    "motion_publishers": 0, "action_services": 0,
                }), flush=True)
                code = child.wait(timeout=15)
                print(json.dumps({"fixture_exit_code": code}), flush=True)
                assert code == 0, code
            finally:
                if child.poll() is None:
                    child.terminate()
                    child.wait(timeout=10)
    finally:
        collector.close()
        graph.destroy_node()
        context.try_shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
