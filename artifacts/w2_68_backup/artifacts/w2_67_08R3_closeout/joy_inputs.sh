#!/usr/bin/env bash
# Route the SDL2 game-controller driver and teleop mapping only to the arbiter input.
set -eo pipefail
d=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
if ! [ -d /dev/input ]; then
  echo 'BLOCKED: no WSL joystick/HID input'
  exit 12
fi
devices=$(timeout 6 ros2 run joy joy_enumerate_devices)
printf '%s\n' "$devices"
if ! grep -Eq '^[[:space:]]*[0-9]+[[:space:]]*:' <<<"$devices"; then
  echo 'BLOCKED: no SDL2 controller'
  exit 12
fi
ros2 run joy game_controller_node --ros-args --params-file "$d/gamepad.yaml" \
  -r __ns:=/operator -r __node:=joy &
driver=$!
trap 'kill -TERM "$driver" 2>/dev/null || true; wait "$driver" 2>/dev/null || true' EXIT
ros2 run teleop_twist_joy teleop_node --ros-args --params-file "$d/gamepad.yaml" \
  -r __node:=teleop_gamepad -r joy:=/operator/joy -r cmd_vel:=/operator/gamepad_intent
