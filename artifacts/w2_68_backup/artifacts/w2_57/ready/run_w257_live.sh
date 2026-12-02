#!/usr/bin/env bash
# W2.57 — Gazebo + Nav2/AMCL + W2.57 perception + patrol + GT recorder.
#
# Scene : world/w257_scn_a.sdf   (16 slots, 4 racks, two rows)
# Map   : maps/slam/w257_slam_map.yaml  (built by ready/run_w257_slam_map.sh)
# Route : HOME -> obs_A1 -> obs_A2 -> obs_B1 -> obs_B2 -> HOME
#         (routes/w257_patrol_slam.json, map = world + (2.60, 0.00))
#
# Carried over from W2.55's launcher, unchanged in intent:
#   preflight procs=0, flock single instance, graded SIGINT->SIGTERM->SIGKILL,
#   GT recorder to a WSL-native path, readiness gate before any goal is sent.
# The W2.55 patrol node is reused read-only via --perception-topic
# /perception/w257/live; the W2.55 path recorder / AMCL scorer are reused too.
#
# NOTE on set -u: /opt/ros/jazzy/setup.bash dereferences undefined variables and
# would abort this script under nounset.  nounset is deliberately NOT used here.
#
# Stop:  wsl -d Ubuntu-24.04 -e touch /tmp/w257_stop
here=$(cd "$(dirname "$0")" && pwd)
w257=$(cd "$here/.." && pwd)
root=$(cd "$w257/../.." && pwd)
w255="$root/artifacts/w2_55_scene_run"
warehouse="$root/indoor_patrol/warehouse"
robot_xacro="$warehouse/robot/gz_waffle_rgb.sdf.xacro"
project_urdf="$warehouse/robot/turtlebot3_waffle.urdf"
scenario=${W257_SCENARIO:-SCN-A}
scenario_slug=$(echo "$scenario" | tr '[:upper:]' '[:lower:]' | tr '-' '_')
world=${W257_WORLD:-$w257/world/w257_${scenario_slug}.sdf}
map_yaml=${W257_MAP_YAML:-$w257/maps/slam/w257_slam_map.yaml}
map_png=${W257_MAP_PNG:-$w257/maps/slam/w257_slam_map.png}
params=${W257_NAV2_PARAMS:-$w257/config/nav2_params_w257_slam.yaml}
map_offset_x=${W257_MAP_OFFSET_X:-2.6}
map_offset_y=${W257_MAP_OFFSET_Y:-0.0}
route=${W257_ROUTE:-$w257/routes/w257_patrol_slam.json}
vision_port=${W257_VISION_PORT:-8799}
run_timeout=${W257_RUN_TIMEOUT:-1800}
hold_after_done=${W257_HOLD_S:-90}
home_x=-2.60
home_y=0.00

run_id=${W257_RUN_ID:-"w257_$(date +%Y%m%d_%H%M%S)_$$"}
out="$w257/runs/$run_id"
gt_tmp="/tmp/$run_id"
mkdir -p "$out/logs" "$out/vision" "$out/patrol" "$out/gt" "$gt_tmp" "$w257/derived"

LOCK_FILE=/tmp/w257_stack.lock
exec 9>"$LOCK_FILE" || { echo "BLOCKED: cannot open lock $LOCK_FILE"; exit 11; }
if ! flock -n 9; then
  echo "BLOCKED: another W2.57 stack holds $LOCK_FILE"; exit 11
fi
echo "$$" > /tmp/w257_stack.pid
{
  echo "LAUNCH pid=$$ run_id=$run_id at=$(date -Is)"
  echo "SCENARIO=$scenario ROUTE=$route WORLD=$world MAP=$map_yaml"
  echo "PARAMS=$params MAP_PNG=$map_png MAP_OFFSET=($map_offset_x,$map_offset_y)"
  echo "SPAWN world=($home_x,$home_y) VISION_PORT=$vision_port"
} | tee -a "$out/logs/launch_record.log"
[ -f "$world" ] || { echo "BLOCKED: no world $world"; exit 6; }
[ -f "$map_yaml" ] || { echo "BLOCKED: no map $map_yaml (run ready/run_w257_slam_map.sh)"; exit 6; }
[ -f "$params" ] || { echo "BLOCKED: no nav2 params $params"; exit 6; }
[ -f "$route" ] || { echo "BLOCKED: no route $route"; exit 6; }
echo "$scenario" > "$out/scenario.txt"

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
vision_pid=""
patrol_pid=""
amcl_path_pid=""

teardown() {
  note "teardown (graded)"
  [ -n "$patrol_pid" ] && kill -INT "$patrol_pid" 2>/dev/null
  [ -n "$vision_pid" ] && kill -INT "$vision_pid" 2>/dev/null
  for p in "${pids[@]:-}"; do kill -INT "$p" 2>/dev/null; done
  for _ in $(seq 1 15); do
    pgrep -f "gz sim -s -r|nav2_|ros_gz_bridge|ros_gz_image|w257_vision_node|w257_patrol_node" \
      >/dev/null || break
    sleep 1
  done
  for p in "${pids[@]:-}"; do kill -TERM "$p" 2>/dev/null; done
  sleep 5
  for p in "${pids[@]:-}"; do kill -KILL "$p" 2>/dev/null; done
  sleep 5
  # Nav2 node processes are grandchildren of the bringup launch; signal them by
  # truncated /proc/<pid>/comm (Linux truncates to 15 chars), graded.
  COMM_RE='^(gz|gz_server|ruby|amcl|bt_navigator|controller_serv|planner_server|smoother_server|behavior_server|velocity_smooth|waypoint_follow|lifecycle_manag|map_server|image_bridge|parameter_bridg|robot_state_pub|route_server|collision_monit|opennav_docking)$'
  orphans() { ps -eo pid,comm | awk -v p="$COMM_RE" '$2 ~ p {print $1}' | tr '\n' ' '; }
  for sig in INT TERM KILL; do
    op=$(orphans)
    [ -z "${op// /}" ] && break
    kill -"$sig" $op 2>/dev/null
    [ "$sig" = "KILL" ] || sleep 5
  done
  sleep 2
  post=99
  for _ in $(seq 1 60); do
    post=$(pgrep -fc "gz sim -s -r|nav2_|ros_gz_bridge|ros_gz_image|w257_vision_node|w257_patrol_node" || true)
    [ "${post:-0}" = "0" ] && break
    sleep 1
  done
  echo "post_teardown_procs=${post:-0}" | tee -a "$out/logs/run.log"
}
trap teardown EXIT

pre=$(pgrep -fc "gz sim -s -r|nav2_|ros_gz_bridge|ros_gz_image|w257_vision_node|w257_patrol_node|w255_vision_node|w255_patrol_node" || true)
echo "preflight_procs=${pre:-0}" | tee "$out/logs/preflight.log"
[ "${pre:-0}" = "0" ] || { echo "BLOCKED: ${pre} ROS/Gazebo process(es) already running" | tee -a "$out/logs/preflight.log"; exit 5; }

note "xacro + sim + spawn at HOME"
xacro namespace:= "$robot_xacro" -o "$w257/derived/robot_w257.sdf" > "$out/logs/xacro.log" 2>&1 || exit 3
gz sim -s -r --iterations 1000000 "$world" > "$out/logs/gz_server.log" 2>&1 9>&- &
pids+=($!)
sleep 12
ros2 run ros_gz_sim create -name turtlebot3_waffle \
  -string "$(cat "$w257/derived/robot_w257.sdf")" \
  -x "$home_x" -y "$home_y" -z 0.01 -R 0 -P 0 -Y 0.0 > "$out/logs/spawn.log" 2>&1
spawn_rc=$?
echo "spawn_rc=$spawn_rc" | tee -a "$out/logs/run.log"
[ "$spawn_rc" = "0" ] || { note "BLOCKED: spawn failed"; exit 4; }
sleep 4

note "GT recorder (Gazebo dynamic_pose, independent of perception)"
timeout 10800 gz topic -e -t "$GT_TOPIC" --json-output > "$gt_tmp/gt_gz_raw.jsonl" 2> "$gt_tmp/gt_gz.err" 9>&- &
gtraw=$!
pids+=("$gtraw")
sleep 4
gt_bytes=$(wc -c < "$gt_tmp/gt_gz_raw.jsonl" 2>/dev/null || echo 0)
echo "gt_bytes_after_4s=$gt_bytes" | tee -a "$out/logs/run.log"

note "bridge + RSP + image bridge"
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$BRIDGE_YAML" -p expand_gz_topic_names:=true -p use_sim_time:=true \
  > "$out/logs/bridge.log" 2>&1 9>&- &
pids+=($!)
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p use_sim_time:=true -p robot_description:="$(cat "$project_urdf")" > "$out/logs/rsp.log" 2>&1 9>&- &
pids+=($!)
ros2 run ros_gz_image image_bridge /inspection/camera/image --ros-args \
  -r __node:=w257_camera_bridge > "$out/logs/image_bridge.log" 2>&1 9>&- &
pids+=($!)
sleep 6

note "nav2 bringup (AMCL, set_initial_pose at map 0,0)"
ros2 launch nav2_bringup bringup_launch.py \
  map:="$map_yaml" params_file:="$params" use_sim_time:=true autostart:=true \
  slam:=False use_composition:=False use_localization:=True > "$out/logs/nav2_bringup.log" 2>&1 9>&- &
pids+=($!)

note "readiness gate"
python3 "$root/artifacts/w2_45r2_startup_control/scripts/readiness_gate.py" "$out/gate.json" --timeout 360 \
  > "$out/gate.stdout" 2>&1
gate_rc=$?
echo "gate_rc=$gate_rc" | tee -a "$out/logs/run.log"
[ "$gate_rc" = "0" ] || { note "BLOCKED: gate failed"; exit 8; }

note "AMCL path recorder (passive TF trace)"
python3 "$w255/tools/record_amcl_path.py" --out "$out/amcl_path.jsonl" \
  > "$out/logs/amcl_path.log" 2>&1 9>&- &
amcl_path_pid=$!
pids+=("$amcl_path_pid")

note "W2.57 perception node"
( cd "$w257/src" && exec python3 w257_vision_node.py \
    --out "$out/vision" --port "$vision_port" \
    --scenario "$scenario" \
    --map-offset-x "$map_offset_x" --map-offset-y "$map_offset_y" \
    --map-png "$map_png" > "$out/logs/vision_node.log" 2>&1 ) 9>&- &
vision_pid=$!
pids+=("$vision_pid")
ready=0
for _ in $(seq 1 120); do
  code=$(curl -s -o "$out/vision/status_probe.json" -w '%{http_code}' \
    "http://127.0.0.1:$vision_port/status.json" 2>/dev/null || true)
  proc=0
  [ "$code" = "200" ] && proc=$(python3 -c "import json;print(json.load(open('$out/vision/status_probe.json'))['frames']['processed'])" 2>/dev/null || echo 0)
  shot=$(ls "$out/vision/frames/"*.jpg 2>/dev/null | head -1)
  if [ "${proc:-0}" -ge 5 ] && [ -n "$shot" ]; then ready=1; break; fi
  sleep 1
done
echo "vision_ready=$ready" | tee -a "$out/logs/run.log"
[ "$ready" = "1" ] || { note "BLOCKED: vision node produced no processed frames"; exit 9; }

note "patrol node (W2.57 copy of W2.55 node: goal-send retry)"
( cd "$w257/src" && exec python3 w257_patrol_node.py \
    --route "$route" --out "$out/patrol" \
    --perception-topic /perception/w257/live \
    > "$out/logs/patrol_node.log" 2>&1 ) 9>&- &
patrol_pid=$!
pids+=("$patrol_pid")

rm -f /tmp/w257_stop
echo "READY run_id=$run_id out=$out vision=$vision_port" | tee "$out/READY"
note "STACK READY — patrol auto-runs; stop with /tmp/w257_stop"

for _ in $(seq 1 "$run_timeout"); do
  [ -f /tmp/w257_stop ] && break
  if [ -f "$out/patrol/DONE" ]; then
    note "patrol DONE — stack stays up ${hold_after_done}s"
    for _ in $(seq 1 "$hold_after_done"); do
      [ -f /tmp/w257_stop ] && break
      sleep 1
    done
    break
  fi
  sleep 1
done

note "stopping nodes gracefully"
kill -INT "$patrol_pid" 2>/dev/null
for _ in $(seq 1 20); do [ -f "$out/patrol/summary.json" ] && break; sleep 1; done
sleep 2
kill -INT "$vision_pid" 2>/dev/null
for _ in $(seq 1 20); do [ -f "$out/vision/summary.json" ] && break; sleep 1; done
sleep 2
[ -n "$amcl_path_pid" ] && kill -INT "$amcl_path_pid" 2>/dev/null
sleep 1
kill -TERM "$gtraw" 2>/dev/null
sleep 2
cp "$gt_tmp/gt_gz_raw.jsonl" "$out/gt/gt_gz_raw.jsonl" 2>/dev/null || true
gzip -9 -c "$gt_tmp/gt_gz_raw.jsonl" > "$out/gt/gt_gz_raw.jsonl.gz" 2>/dev/null \
  && echo "gt_gz=$(wc -c < "$out/gt/gt_gz_raw.jsonl.gz")" | tee -a "$out/logs/run.log"

note "GT parse (offline, from the Gazebo pose dump)"
python3 "$w257/src/w257_gt_recorder.py" \
  --raw "$out/gt/gt_gz_raw.jsonl" --out "$out/gt" > "$out/logs/gt_parse.log" 2>&1
echo "gt_parse_rc=$?" | tee -a "$out/logs/run.log"
tail -2 "$out/logs/gt_parse.log" | tee -a "$out/logs/run.log"

note "inventory + scoring (offline, GT untouched)"
python3 "$w257/src/w257_inventory.py" --records "$out/vision/records.jsonl" \
  --out "$out/inventory.json" --scenario "$scenario" > "$out/logs/inventory.log" 2>&1
echo "inventory_rc=$?" | tee -a "$out/logs/run.log"
tail -1 "$out/logs/inventory.log" | tee -a "$out/logs/run.log"
python3 "$w257/tools/compare_inventory_gt_w257.py" --inventory "$out/inventory.json" \
  --gt "$out/gt/gt_summary.json" --out "$out/evaluation.json" --scenario "$scenario" \
  > "$out/logs/evaluation.log" 2>&1
echo "evaluation_rc=$?" | tee -a "$out/logs/run.log"
python3 "$w255/tools/amcl_vs_gt.py" --records "$out/vision/records.jsonl" \
  --robot "$out/gt/robot.jsonl" --patrol "$out/patrol/summary.json" \
  --path "$out/amcl_path.jsonl" \
  --map-offset-x "$map_offset_x" --map-offset-y "$map_offset_y" \
  --out "$out/amcl_eval.json" > "$out/logs/amcl_eval.log" 2>&1
echo "amcl_eval_rc=$?" | tee -a "$out/logs/run.log"
tail -3 "$out/logs/amcl_eval.log" | tee -a "$out/logs/run.log"

note "DONE out=$out"
trap - EXIT
teardown
rm -f /tmp/w257_stack.pid /tmp/w257_stop
exec 9>&- 2>/dev/null || true
