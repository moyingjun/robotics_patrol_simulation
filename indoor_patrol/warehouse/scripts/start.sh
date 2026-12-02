#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
export TZ=Asia/Shanghai
profile=$(cd "$(dirname "$0")/.." && pwd)
mode=${1:-mapping}
if [[ "$mode" != mapping && "$mode" != navigation ]]; then echo 'Usage: start.sh mapping|navigation'; exit 2; fi
if pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch nav2_bringup tb3_simulation_launch.py' >/dev/null; then
 echo 'Existing TurtleBot3 launch found. Switch worlds only after explicitly stopping that known launch.'; exit 1
fi
python3 "$profile/scripts/fetch_assets.py" --check
test -r "$profile/worlds/warehouse.sdf.xacro"
mkdir -p "$profile/logs" "$profile/maps"
export GZ_SIM_RESOURCE_PATH="$profile/assets:$profile/assets/aws/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
stamp=$(date +%Y%m%d_%H%M%S)
echo $$ > "$profile/logs/current_launch.pid"
echo "$mode $stamp" > "$profile/logs/current_launch.txt"
read -r spawn_x spawn_y spawn_yaw < <(python3 -c 'import json,sys; p=json.load(open(sys.argv[1]))["spawn"]; print(p["x"],p["y"],p["yaw"])' "$profile/config/layout.json")
args=(headless:=False use_composition:=False "world:=$profile/worlds/warehouse.sdf.xacro" "params_file:=$profile/config/nav2_params.yaml" "x_pose:=$spawn_x" "y_pose:=$spawn_y" "yaw:=$spawn_yaw")
args+=("autostart:=${NAV2_AUTOSTART:-True}")
if [[ -r "$profile/robot/gz_waffle_rgb.sdf.xacro" ]]; then
 args+=("robot_sdf:=$profile/robot/gz_waffle_rgb.sdf.xacro")
fi
if [[ "$mode" == mapping ]]; then args+=(slam:=True); else
 test -r "$profile/maps/warehouse.yaml" || { echo 'Save the warehouse SLAM map first.'; exit 1; }
 python3 "$profile/scripts/map_context.py" check
 args+=(slam:=False "map:=$profile/maps/warehouse.yaml")
fi
echo "Launching warehouse $mode; log: $profile/logs/${mode}_${stamp}.log"
exec ros2 launch nav2_bringup tb3_simulation_launch.py "${args[@]}" > "$profile/logs/${mode}_${stamp}.log" 2>&1
