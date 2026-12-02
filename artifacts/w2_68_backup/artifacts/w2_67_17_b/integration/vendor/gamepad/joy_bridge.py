"""ROS 2 /joy adapter for the existing C5 Motion Arbiter input topics."""

import argparse
from dataclasses import dataclass
import json
from math import copysign, isfinite
import os
from pathlib import Path
from time import monotonic, time_ns
from uuid import uuid4

RAW_TOPIC = "/joy"
DRIVER_NAME = "c5_game_controller"
JOY_TOPIC = "/operator/joy"
INTENT_TOPIC = "/operator/gamepad_intent"
STATUS_FILE = "control/gamepad_usb.json"
MAX_INPUT_AGE = 0.15
REARM_DELAY = 0.25
SDL_BUTTONS = {"A": 0, "B": 1, "X": 2, "Y": 3, "LB": 9, "RB": 10}
ACTION_BUTTONS = ("A", "B", "X", "Y")
LIMITS = {"LOW": (0.10, 0.40), "MEDIUM": (0.20, 0.80), "HIGH": (0.30, 1.20)}
DEADZONE = 0.15


@dataclass(frozen=True)
class Sample:
    axes: tuple
    buttons: tuple

    @classmethod
    def parse(cls, axes, buttons):
        if len(axes) < 6 or len(buttons) < 11:
            raise ValueError("expected SDL GameController axes/buttons")
        if any(type(axis) not in (int, float) or not isfinite(axis) or not -1 <= axis <= 1
               for axis in axes):
            raise ValueError("invalid SDL axis")
        if any(type(button) is not int or button not in (0, 1) for button in buttons):
            raise ValueError("invalid SDL button")
        return cls(tuple(axes), tuple(buttons))

    def pressed(self):
        # joy 3.3.0 has already inverted stick axes and reports LT as 0..-1.
        return {**{name: self.buttons[index] == 1 for name, index in SDL_BUTTONS.items()},
                "LT": self.axes[4] < -0.5}


def scaled_axis(value):
    return copysign(max(0.0, abs(value) - DEADZONE) / (1.0 - DEADZONE), value)


class UsbInput:
    def __init__(self, run_id, name, simulated=False):
        self.run_id = run_id
        self.name = name
        self.simulated = simulated
        self.sample = None
        self.last_seq = -1
        self.last_input = float("-inf")
        self.stream_id = uuid4().hex
        self.presses = dict.fromkeys(ACTION_BUTTONS, 0)
        self.seen_lb_up = False
        self.blocked_until = float("-inf")

    def accept(self, sample, seq, now):
        if type(seq) is not int or seq <= self.last_seq:
            return False
        self.last_seq = seq
        if now - self.last_input >= MAX_INPUT_AGE:
            self.disconnect(now)
        self.last_input = now
        if sample is None:
            self.disconnect(now)
            return True

        buttons = sample.pressed()
        if self.sample is None:
            self.stream_id = uuid4().hex
            self.presses = dict.fromkeys(ACTION_BUTTONS, 0)
        else:
            previous = self.sample.pressed()
            for name in self.presses:
                if buttons[name] and not previous[name]:
                    self.presses[name] += 1
            if (previous["LB"] and not buttons["LB"]) or (buttons["B"] and not previous["B"]):
                self.blocked_until = now + REARM_DELAY
        if buttons["B"]:
            self.seen_lb_up = False
        elif not buttons["LB"]:
            self.seen_lb_up = True
        self.sample = sample
        return True

    def disconnect(self, now):
        if self.sample is not None:
            self.blocked_until = now + REARM_DELAY
        self.sample = None
        self.seen_lb_up = False

    def values(self, now):
        if now - self.last_input >= MAX_INPUT_AGE:
            self.disconnect(now)
        sample = self.sample
        buttons = sample.pressed() if sample else {}
        gear = "LOW" if buttons.get("LT") else "HIGH" if buttons.get("RB") else "MEDIUM"
        armed = (self.seen_lb_up and buttons.get("LB", False)
                 and not buttons.get("B") and now >= self.blocked_until)
        status = {
            "run_id": self.run_id,
            "stream_id": self.stream_id,
            "name": self.name,
            "connected": sample is not None,
            "simulated": self.simulated,
            "axes": list(sample.axes[:4]) if sample else [],
            "buttons": buttons,
            "gear": gear,
            "deadman": armed,
            "presses": dict(self.presses),
            "written_mono": now,
        }
        status["twist"] = [0.0, 0.0]
        if not armed:
            # Zero is sent with LB clear, so either topic arriving first is safe.
            joy_buttons = list(sample.buttons) if sample else [0] * 11
            joy_buttons[SDL_BUTTONS["LB"]] = 0
            return status, Sample((0.0,) * 6, tuple(joy_buttons)), (0.0, 0.0)
        linear, angular = LIMITS[gear]
        twist = (linear * scaled_axis(sample.axes[1]), angular * scaled_axis(sample.axes[0]))
        status["twist"] = list(twist)
        return status, sample, twist


def write_status(path, status):
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temporary.write_text(json.dumps(status, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def run_bridge(run, device_id, device_name, sim_input):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Joy

    name = device_name or (f"SDL2 GameController #{device_id}" if not sim_input else "USB Joy 模拟输入")
    inputs = UsbInput(run.name, name, simulated=sim_input is not None)
    status_path = run / STATUS_FILE
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                     reliability=ReliabilityPolicy.BEST_EFFORT)
    rclpy.init(args=[])
    joy_node = Node("joy")
    intent_node = Node("teleop_gamepad")
    raw_pub = joy_node.create_publisher(Joy, JOY_TOPIC, qos)
    intent_pub = intent_node.create_publisher(Twist, INTENT_TOPIC, qos)
    executor = SingleThreadedExecutor()
    executor.add_node(joy_node)
    executor.add_node(intent_node)

    def publish(now):
        status, raw, (linear, angular) = inputs.values(now)
        joy = Joy()
        joy.header.stamp = joy_node.get_clock().now().to_msg()
        joy.axes = list(raw.axes)
        joy.buttons = list(raw.buttons)
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        if status["deadman"]:
            intent_pub.publish(twist)
            raw_pub.publish(joy)
        else:
            raw_pub.publish(joy)
            intent_pub.publish(twist)
        write_status(status_path, status)

    def read_live(message):
        now = monotonic()
        publishers = joy_node.get_publishers_info_by_topic(RAW_TOPIC)
        stamp = message.header.stamp
        source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (len(publishers) != 1 or publishers[0].node_name != DRIVER_NAME
                or not 0 <= time_ns() - source_ns < MAX_INPUT_AGE * 1_000_000_000):
            inputs.disconnect(now)
            publish(now)
            return
        try:
            sample = Sample.parse(message.axes, message.buttons)
        except ValueError:
            sample = None
        if inputs.accept(sample, source_ns, now):
            publish(now)

    def tick():
        now = monotonic()
        if sim_input:
            try:
                frame = json.loads(sim_input.read_text(encoding="utf-8"))
                sample = (None if frame.get("connected") is False
                          else Sample.parse(frame["axes"], frame["buttons"]))
                if inputs.accept(sample, frame["seq"], now):
                    publish(now)
                    return
            except (OSError, ValueError, TypeError, KeyError, AttributeError):
                inputs.disconnect(now)
        if inputs.sample is None or now - inputs.last_input >= MAX_INPUT_AGE:
            publish(now)

    if not sim_input:
        input_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                               reliability=ReliabilityPolicy.RELIABLE)
        joy_node.create_subscription(Joy, RAW_TOPIC, read_live, input_qos)
    joy_node.create_timer(1 / 30, tick)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        inputs.disconnect(monotonic())
        # The status write is also used when the ROS context is already shut down.
        if rclpy.ok():
            publish(monotonic())
        else:
            write_status(status_path, inputs.values(monotonic())[0])
        executor.shutdown()
        joy_node.destroy_node()
        intent_node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="current C5 run directory")
    parser.add_argument("--device-id", type=int, default=0)
    parser.add_argument("--device-name", default="")
    parser.add_argument("--sim-input", type=Path, help="software input, never hardware evidence")
    args = parser.parse_args()
    if not (args.run / "control").is_dir():
        parser.error("run/control must already exist")
    run_bridge(args.run, args.device_id, args.device_name, args.sim_input)


if __name__ == "__main__":
    main()
