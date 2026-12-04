#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
project=$(cd -- "$here/../.." && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
assets="$project/modules/inventory_mapping/models:$project/modules/shelf_assets/models:/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models:/opt/ros/jazzy/share"
export GZ_SIM_RESOURCE_PATH="$assets:${GZ_SIM_RESOURCE_PATH:-}"
export SDF_PATH="$assets:${SDF_PATH:-}"
exec python3 -B "$here/w266_online_launcher.py" "$@"

