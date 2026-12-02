#!/usr/bin/env bash
# W2.57 — real SLAM mapping of the 16-slot warehouse (no Nav2, no AMCL).
#
# Stack: Gazebo (world/w257_scn_a.sdf) + spawn at HOME (-2.60, 0.00)
#        + bridge + robot_state_publisher
#        + slam_toolbox (online async, production mapper params) + survey driver.
# Output: maps/slam/w257_slam_map.{pgm,yaml}  (saved twice for reproducibility)
#         maps/slam/w257_slam_map.png          (rendered preview for the console)
#         runs/w257slam_<id>/{logs,derived,gt,map,map_quality}
#
# Stop: the script ends by itself after the survey + map saves.
here=$(cd "$(dirname "$0")" && pwd)
w257=$(cd "$here/.." && pwd)
root=$(cd "$w257/../.." && pwd)
warehouse="$root/indoor_patrol/warehouse"
robot_xacro="$warehouse/robot/gz_waffle_rgb.sdf.xacro"
project_urdf="$warehouse/robot/turtlebot3_waffle.urdf"
mapper_params="$warehouse/config/mapper_params.original.yaml"
world="$w257/world/w257_scn_a.sdf"
route=${W257_SURVEY_ROUTE:-$w257/routes/w257_survey.yaml}
home_x=-2.60
home_y=0.00

run_id="w257slam_$(date +%Y%m%d_%H%M%S)_$$"
out="$w257/runs/$run_id"
gt_tmp="/tmp/$run_id"
mkdir -p "$out/logs" "$out/derived" "$out/gt" "$out/map" "$w257/maps/slam" "$gt_tmp"

LOCK_FILE=/tmp/w257_slam.lock
exec 9>"$LOCK_FILE" || { echo "BLOCKED: cannot open lock $LOCK_FILE"; exit 11; }
if ! flock -n 9; then
  echo "BLOCKED: another W2.57 mapping run holds $LOCK_FILE"; exit 11
fi
{
  echo "LAUNCH pid=$$ run_id=$run_id at=$(date -Is)"
  echo "WORLD=$world ROUTE=$route MAPPER=$mapper_params"
  echo "SPAWN world=($home_x,$home_y)"
} | tee -a "$out/logs/launch_record.log"

source /opt/ros/jazzy/setup.bash || { echo 'BLOCKED: cannot source ROS'; exit 2; }
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
unset ROS_LOCALHOST_ONLY
gz_share=/opt/ros/jazzy/share
export GZ_SIM_RESOURCE_PATH="$w257/models:$root/artifacts/w2_54_b2_d_assets/models:$gz_share/nav2_minimal_tb3_sim/models:$gz_share:${GZ_SIM_RESOURCE_PATH:-}"
export SDF_PATH="$w257/models:$root/artifacts/w2_54_b2_d_assets/models:$gz_share:${SDF_PATH:-}"
BRIDGE_YAML="$gz_share/nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml"
GT_TOPIC=/world/default/dynamic_pose/info
note() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$out/logs/run.log"; }

pids=()
teardown() {
  note "teardown (graded)"
  [ -n "${drive_pid:-}" ] && kill -INT "$drive_pid" 2>/dev/null
  for p in "${pids[@]:-}"; do kill -INT "$p" 2>/dev/null; done
  sleep 8
  for p in "${pids[@]:-}"; do kill -TERM "$p" 2>/dev/null; done
  sleep 5
  for p in "${pids[@]:-}"; do kill -KILL "$p" 2>/dev/null; done
  sleep 3
  COMM_RE='^(gz|gz_server|ruby|slam_toolbox|sync_slam_tool|async_slam_tool|lifecycle_manag|map_saver|image_bridge|parameter_bridg|robot_state_pub)$'
  orphans() { ps -eo pid,comm | awk -v p="$COMM_RE" '$2 ~ p {print $1}' | tr '\n' ' '; }
  for sig in INT TERM KILL; do
    op=$(orphans)
    [ -z "${op// /}" ] && break
    kill -"$sig" $op 2>/dev/null
    [ "$sig" = "KILL" ] || sleep 5
  done
  sleep 2
  post=$(ps -eo comm | awk -v p="$COMM_RE" '$1 ~ p' | wc -l)
  echo "post_teardown_procs=$post" | tee -a "$out/logs/run.log"
}
trap teardown EXIT

pre=$(pgrep -fc "gz sim -s -r|slam_toolbox|nav2_|ros_gz_bridge|ros_gz_image|w257_vision_node|w257_patrol_node|w255_vision_node|w255_patrol_node" || true)
echo "preflight_procs=${pre:-0}" | tee "$out/logs/preflight.log"
[ "${pre:-0}" = "0" ] || { echo "BLOCKED: ${pre} process(es) already running"; exit 5; }

note "xacro + sim + spawn at HOME"
xacro namespace:= "$robot_xacro" -o "$out/derived/robot_w257_slam.sdf" > "$out/logs/xacro.log" 2>&1 || exit 3
gz sim -s -r --iterations 1000000 "$world" > "$out/logs/gz_server.log" 2>&1 9>&- &
pids+=($!)
sleep 12
ros2 run ros_gz_sim create -name turtlebot3_waffle \
  -string "$(cat "$out/derived/robot_w257_slam.sdf")" \
  -x "$home_x" -y "$home_y" -z 0.01 -R 0 -P 0 -Y 0.0 > "$out/logs/spawn.log" 2>&1
echo "spawn_rc=$?" | tee -a "$out/logs/run.log"
sleep 4

note "GT recorder (Gazebo dynamic_pose, independent of SLAM)"
timeout 7200 gz topic -e -t "$GT_TOPIC" --json-output > "$gt_tmp/gt_gz_raw.jsonl" 2> "$gt_tmp/gt_gz.err" 9>&- &
gtraw=$!
pids+=("$gtraw")
sleep 4
gt_bytes=$(wc -c < "$gt_tmp/gt_gz_raw.jsonl" 2>/dev/null || echo 0)
echo "gt_bytes_after_4s=$gt_bytes" | tee -a "$out/logs/run.log"

note "bridge + RSP"
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$BRIDGE_YAML" -p expand_gz_topic_names:=true -p use_sim_time:=true \
  > "$out/logs/bridge.log" 2>&1 9>&- &
pids+=($!)
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p use_sim_time:=true -p robot_description:="$(cat "$project_urdf")" > "$out/logs/rsp.log" 2>&1 9>&- &
pids+=($!)
sleep 6

note "slam_toolbox (online async, production mapper params)"
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  slam_params_file:="$mapper_params" > "$out/logs/slam_launch.log" 2>&1 9>&- &
pids+=($!)
ready=0
for _ in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -qx '/map' && { ready=1; break; }
  sleep 2
done
echo "slam_ready=$ready" | tee -a "$out/logs/run.log"
[ "$ready" = "1" ] || { note "BLOCKED: /map never appeared"; exit 4; }

# Wait until the map is actually being published with content (slam_toolbox
# publishes on map_update_interval = 5 s; require two updates).
python3 - "$out/logs/map_ready.log" <<'PY' 9>&- &
import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

class N(Node):
    def __init__(self):
        super().__init__('w257_slam_probe')
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.n = 0
        self.create_subscription(OccupancyGrid, '/map', self.cb, q)
    def cb(self, m):
        self.n += 1
        if self.n >= 2:
            with open(sys.argv[1], 'w') as fh:
                fh.write(f'{m.info.width} {m.info.height} {m.info.resolution} '
                         f'{m.info.origin.position.x} {m.info.origin.position.y}\n')
            rclpy.shutdown()

rclpy.init()
n = N()
rclpy.spin(n)
PY
probe_pid=$!
pids+=("$probe_pid")
map_live=0
for _ in $(seq 1 60); do
  [ -s "$out/logs/map_ready.log" ] && { map_live=1; break; }
  sleep 2
done
echo "map_live=$map_live" | tee -a "$out/logs/run.log"
[ "$map_live" = "1" ] || { note "BLOCKED: /map produced no OccupancyGrid"; exit 7; }

note "survey drive (route $route)"
( cd "$w257" && exec env W255_SPAWN_X="$home_x" W255_SPAWN_Y="$home_y" \
    python3 "$root/artifacts/w2_55_scene_run/tools/drive_survey_w255.py" "$route" "$out/drive_log.json" \
    > "$out/logs/drive.stdout" 2> "$out/logs/drive.err" ) 9>&- &
drive_pid=$!
pids+=("$drive_pid")
wait "$drive_pid"
echo "drive_exit=$?" | tee -a "$out/logs/run.log"
kill -0 "$probe_pid" 2>/dev/null && kill -TERM "$probe_pid" 2>/dev/null

snap() {
  local target="$1" attempt
  for attempt in 1 2 3; do
    ros2 run nav2_map_server map_saver_cli -f "$target" \
      --ros-args -p use_sim_time:=true > "$out/logs/snap_$(basename "$target").log" 2>&1
    [ -f "${target}.pgm" ] && { echo "SNAP_OK $target ($attempt)" | tee -a "$out/logs/run.log"; return 0; }
    sleep 4
  done
  echo "SNAP_FAILED $target" | tee -a "$out/logs/run.log"
  return 1
}

note "save SLAM map (x2; slam_toolbox stays up to serve the latched /map)"
sleep 6
snap "$w257/maps/slam/w257_slam_map"
sleep 3
snap "$w257/maps/slam/w257_slam_map_repeat"
cp "$w257/maps/slam/w257_slam_map.pgm" "$out/map/map.pgm" 2>/dev/null || true
cp "$w257/maps/slam/w257_slam_map.yaml" "$out/map/map.yaml" 2>/dev/null || true

note "stop GT recorder + copy GT"
kill -TERM "$gtraw" 2>/dev/null
sleep 2
cp "$gt_tmp/gt_gz_raw.jsonl" "$out/gt/gt_gz_raw.jsonl" 2>/dev/null || true
gzip -9 -c "$gt_tmp/gt_gz_raw.jsonl" > "$out/gt/gt_gz_raw.jsonl.gz" 2>/dev/null || true
python3 "$w257/src/w257_gt_recorder.py" --raw "$out/gt/gt_gz_raw.jsonl" --out "$out/gt" \
  > "$out/logs/gt_parse.log" 2>&1
echo "gt_parse_rc=$?" | tee -a "$out/logs/run.log"

note "map acceptance checks (analyze_w257_slam_map.py)"
python3 "$w257/tools/analyze_w257_slam_map.py" \
  --map "$w257/maps/slam/w257_slam_map.yaml" \
  --drive "$out/drive_log.json" \
  --route "$route" --goals "$w257/routes/w257_patrol_slam.json" \
  --out "$out/map_quality" > "$out/logs/map_quality.log" 2>&1
echo "map_quality_rc=$?" | tee -a "$out/logs/run.log"
cp "$out/map_quality/map_plain.png" "$w257/maps/slam/w257_slam_map.png" 2>/dev/null || true
cp "$out/map_quality/map_preview.png" "$w257/maps/slam/w257_slam_map_preview.png" 2>/dev/null || true

note "DONE out=$out"
trap - EXIT
teardown
exec 9>&- 2>/dev/null || true
