#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
profile=$(cd "$(dirname "$0")/.." && pwd)
if [[ -r "$profile/logs/current_camera_bridge.pid" ]]; then
 pid=$(cat "$profile/logs/current_camera_bridge.pid")
 if ps -p "$pid" -o args= | grep -q 'warehouse_camera_bridge'; then
  echo 'Project camera bridge already running.'; exit 1
 fi
fi
echo $$ > "$profile/logs/current_camera_bridge.pid"
exec "$(ros2 pkg prefix ros_gz_image)/lib/ros_gz_image/image_bridge" /inspection/camera/image --ros-args -r __node:=warehouse_camera_bridge > "$profile/logs/camera_bridge.log" 2>&1
