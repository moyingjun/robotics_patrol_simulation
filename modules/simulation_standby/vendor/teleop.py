"""Normalize keyboard and calibrated gamepad input before the same motion lease."""

from math import copysign, isfinite

from motion import Denied, Owner


LOW = (0.10, 0.40)
MEDIUM = (0.20, 0.80)
HIGH = (0.30, 1.20)
DEADZONE = 0.15


def keyboard_command(keys):
    keys = set(keys)
    speed = LOW if "Control" in keys else HIGH if "Shift" in keys else MEDIUM
    forward = bool(keys & {"KeyW", "ArrowUp"}) - bool(keys & {"KeyS", "ArrowDown"})
    left = bool(keys & {"KeyA", "ArrowLeft"}) - bool(keys & {"KeyD", "ArrowRight"})
    return forward * speed[0], left * speed[1]


def joystick_axis(value):
    if type(value) not in (float, int) or not isfinite(value) or not -1 <= value <= 1:
        raise Denied("invalid calibrated gamepad axis")
    scaled = max(0.0, abs(value) - DEADZONE) / (1.0 - DEADZONE)
    return copysign(scaled, value)


class TeleopGateway:
    def __init__(self, motion):
        self.motion = motion

    def claim(self, run, source, client):
        if source not in {"keyboard", "browser_gamepad", "ros_joy"} or not isinstance(client, str) or not client:
            raise Denied("invalid teleop source")
        return self.motion.claim(run, Owner.TELEOP, f"{source}/{client}")

    def keyboard(self, lease, seq, keys, *, focused, armed):
        if not lease.client.startswith("keyboard/"):
            raise Denied("keyboard does not own this lease")
        if focused is not True or armed is not True:
            return self.motion.release(lease)
        vx, wz = keyboard_command(keys)
        return self.motion.command(lease, seq, vx, wz, True)

    def gamepad(self, lease, seq, forward, left, buttons, *, low, connected, focused):
        """Axes use positive forward and left, as required by geometry_msgs/Twist."""
        if not lease.client.startswith(("browser_gamepad/", "ros_joy/")):
            raise Denied("gamepad does not own this lease")
        if connected is not True or focused is not True or "B" in buttons:
            return self.motion.release(lease)
        limits = LOW if low is True else HIGH if "RB" in buttons else MEDIUM
        try:
            vx = joystick_axis(forward) * limits[0]
            wz = joystick_axis(left) * limits[1]
        except Denied:
            self.motion.release(lease)
            raise
        return self.motion.command(lease, seq, vx, wz, "LB" in buttons)
