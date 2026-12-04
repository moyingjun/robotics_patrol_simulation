#!/usr/bin/env bash
# W2.66 online SLAM entry.
#
#   bash modules/map_and_control_ui/ready/run_w266_online.sh --plan
#   bash modules/map_and_control_ui/ready/run_w266_online.sh --execute
#
# --plan starts nothing and needs no ROS environment.  --execute is the
# W2.66-A4 entry and starts Gazebo, SLAM Toolbox and Nav2; it is not run by
# the A3 static gate.
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
launcher="$root/modules/map_and_control_ui/src/w266_online_launcher.py"

plan_only=0
for arg in "$@"; do
  [ "$arg" = "--plan" ] && plan_only=1
done
if [ "$plan_only" = "1" ]; then
  exec python3 -B "$launcher" "$@"
fi

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo 'BLOCKED: /opt/ros/jazzy/setup.bash not found' >&2
  exit 2
fi
source /opt/ros/jazzy/setup.bash || { echo 'BLOCKED: cannot source ROS' >&2; exit 2; }
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
unset ROS_LOCALHOST_ONLY
gz_share=/opt/ros/jazzy/share
export GZ_SIM_RESOURCE_PATH="$root/modules/inventory_mapping/models:$root/modules/shelf_assets/models:$gz_share/nav2_minimal_tb3_sim/models:$gz_share:${GZ_SIM_RESOURCE_PATH:-}"
export SDF_PATH="$root/modules/inventory_mapping/models:$root/modules/shelf_assets/models:$gz_share:${SDF_PATH:-}"
exec python3 -B "$launcher" --execute "$@"
