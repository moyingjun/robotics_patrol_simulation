#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
export TZ=Asia/Shanghai
profile=$(cd "$(dirname "$0")/.." && pwd)
if [[ -e "$profile/maps/warehouse.yaml" ]]; then
 backup="$profile/maps/backups/$(date +%Y%m%d_%H%M%S)"
 mkdir -p "$backup"
 cp "$profile"/maps/warehouse.* "$backup/"
 if [[ -f "$profile/maps/map_context.json" ]]; then cp "$profile/maps/map_context.json" "$backup/"; fi
fi
ros2 run nav2_map_server map_saver_cli -f "$profile/maps/warehouse" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
python3 "$profile/scripts/map_context.py" record
