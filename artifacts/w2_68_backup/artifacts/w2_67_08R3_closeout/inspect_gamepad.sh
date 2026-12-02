#!/usr/bin/env bash
# A read-only discovery step. It does not publish any motion.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
dpkg-query -W ros-jazzy-joy ros-jazzy-teleop-twist-joy libsdl2-2.0-0
ros2 pkg executables joy
ros2 pkg executables teleop_twist_joy
command -v lsusb >/dev/null && lsusb || true
if [ -d /dev/input ]; then ls -l /dev/input; else printf '%s\n' 'WSL /dev/input absent'; fi
ros2 run joy joy_enumerate_devices
