"""Feed synthetic Joy to the installed mapper on a separate graph without a base."""
import json
from pathlib import Path
from time import monotonic
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from rclpy.qos import qos_profile_sensor_data

from runtime09 import CLOSEOUT
from arbiter import MotionIO
from motion import Live, MotionArbiter, Run, Topology
from teleop import TeleopGateway

rclpy.init()
node = rclpy.create_node("joy", namespace="/operator")
source = node.create_publisher(Joy, "/operator/joy", 10)
io = SimpleNamespace(node=node, joy_at=0.0, joy_intent_at=0.0, joy_deadman=False, joy_request=(0.0, 0.0))
rows = []


def on_joy(msg):
    MotionIO.on_joy(io, msg)


def on_intent(msg):
    MotionIO.on_joy_intent(io, msg)
    rows.append({"monotonic": io.joy_intent_at, "linear": io.joy_request[0], "angular": io.joy_request[1]})


node.create_subscription(Joy, "/operator/joy", on_joy, qos_profile_sensor_data)
node.create_subscription(Twist, "/operator/gamepad_intent", on_intent, qos_profile_sensor_data)
joy = Joy(axes=[.5, .75, 0., 0., 0., 0.], buttons=[0]*15)


def send(held, turbo=False):
    joy.buttons[9], joy.buttons[10] = int(held), int(turbo)
    end = monotonic() + .5
    start = len(rows)
    while monotonic() < end:
        source.publish(joy)
        rclpy.spin_once(node, timeout_sec=.03)
        rclpy.spin_once(node, timeout_sec=.03)
    selected = rows[start:]
    return selected[-1] if selected else None


try:
    deadline = monotonic() + 7
    while source.get_subscription_count() < 2 and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    assert source.get_subscription_count() >= 2, "mapper was not discovered"
    normal = send(True)
    turbo = send(True, True)
    released = send(False)
    assert normal and abs(normal["linear"]-.15)<.001 and abs(normal["angular"]-.4)<.001
    assert turbo and abs(turbo["linear"]-.225)<.001 and abs(turbo["angular"]-.6)<.001
    assert released and released["linear"] == released["angular"] == 0 and not MotionIO.gamepad_ready(io, monotonic())
    send(True)
    assert MotionIO.gamepad_ready(io, monotonic())

    # Exercise the existing lease code with a test-only observation. There is no
    # actuator, Nav2 graph, velocity publisher or Gazebo world in this namespace.
    registry = MotionArbiter()
    run = Run(8848, "synthetic-joy-input-fixture")
    topology = Topology(*[frozenset([x]) for x in ("w266_motion_arbiter","/cmd_vel_arbitrated",
                                                    "velocity_smoother","/cmd_vel_smoothed","collision_monitor")])
    registry.observe(Live(run,"fixture",monotonic(),True,True,False,topology,frozenset(),True))
    lease = TeleopGateway(registry).claim(run, "ros_joy", "synthetic-intent")
    registry.command(lease,1,*io.joy_request,True)
    assert registry.output()[0] > 0
    disconnected = monotonic()
    while monotonic() - disconnected < .33:
        rclpy.spin_once(node, timeout_sec=.035)
    assert not MotionIO.gamepad_ready(io, monotonic())
    assert registry.output()==(0.0,0.0)
    assert not node.get_publishers_info_by_topic("/cmd_vel") and not node.get_subscriptions_info_by_topic("/cmd_vel")
    print(json.dumps({"status":"PASS","classification":"SIMULATED_JOY_INPUT_ONLY","physical_device":"BLOCKED",
                      "normal":normal,"turbo":turbo,"released":released,
                      "freshness_expired":True,"lease_output_after_expiry":registry.output(),
                      "has_base_graph":False,"samples":rows},indent=2))
finally:
    node.destroy_node()
    rclpy.try_shutdown()
