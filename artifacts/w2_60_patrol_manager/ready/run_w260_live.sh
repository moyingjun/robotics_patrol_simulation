#!/usr/bin/env bash
# W2.60 — Gazebo + Nav2/AMCL + W2.57 perception + W2.60 patrol manager + GT.
#
# Same stack as W2.57 (world / SLAM map / Nav2 params / route are the W2.57
# files, read-only); the only subjective change is the patrol node:
#   w257_patrol_node.py  ->  w260_patrol_node.py (manager + fault recovery)
#
# New vs W2.57
#   * /tmp/w260_pause  pauses the patrol (in-flight Nav2 goal canceled); deleting
#                      it resumes.  Pause is not a fault and never completes a
#                      station.
#   * <run>/manager/vision_restart.request  written by the manager when the
#     vision node stops producing frames; this launcher restarts the vision
#     node (bounded: the manager allows 1/station, 6/run).
#   * W260_RESUME_RUN=<run_id> resumes an interrupted run from its checkpoint
#     (completed stations are skipped, never re-observed).
#   * W2.60 does NOT reuse /tmp/w257_stop: stop with /tmp/w260_stop.
#
# Ports: vision 8800, console 8808 (W2.57 keeps 8799 / 8807).
# Stop:  wsl -d Ubuntu-24.04 -e touch /tmp/w260_stop
#
# NOTE on set -u: /opt/ros/jazzy/setup.bash dereferences unset variables, so
# nounset is deliberately NOT used (same reason as W2.57).
here=$(cd "$(dirname "$0")" && pwd)
w260=$(cd "$here/.." && pwd)
root=$(cd "$w260/../.." && pwd)
w257="$root/artifacts/w2_57"
w255="$root/artifacts/w2_55_scene_run"
warehouse="$root/indoor_patrol/warehouse"
robot_xacro="$warehouse/robot/gz_waffle_rgb.sdf.xacro"
project_urdf="$warehouse/robot/turtlebot3_waffle.urdf"

scenario=${W260_SCENARIO:-SCN-A}
scenario_slug=$(echo "$scenario" | tr '[:upper:]' '[:lower:]' | tr '-' '_')
world=${W260_WORLD:-$w257/world/w257_${scenario_slug}.sdf}
map_yaml=${W260_MAP_YAML:-$w257/maps/slam/w257_slam_map.yaml}
map_png=${W260_MAP_PNG:-$w257/maps/slam/w257_slam_map.png}
params=${W260_NAV2_PARAMS:-$w257/config/nav2_params_w257_slam.yaml}
map_offset_x=${W260_MAP_OFFSET_X:-2.6}
map_offset_y=${W260_MAP_OFFSET_Y:-0.0}
route=${W260_ROUTE:-$w257/routes/w257_patrol_slam.json}
policy=${W260_POLICY:-$w260/config/w260_manager.yaml}
vision_port=${W260_VISION_PORT:-8800}
run_timeout=${W260_RUN_TIMEOUT:-1800}
hold_after_done=${W260_HOLD_S:-90}
home_x=-2.60
home_y=0.00

resume_run=${W260_RESUME_RUN:-}
if [ -n "$resume_run" ]; then
  run_id="$resume_run"
  # Resume continues the original run directory.  W2.60 runs live under
  # $w260/runs; the W2.57 path is only a compatibility fallback for old ids.
  if [ -d "$w260/runs/$run_id" ]; then
    out="$w260/runs/$run_id"
  else
    out="$w257/runs/$run_id"
  fi
  [ -d "$out" ] || { echo "BLOCKED: resume run dir not found: $w260/runs/$run_id"; exit 6; }
  resume_flag=--resume
else
  run_id=${W260_RUN_ID:-"w260_$(date +%Y%m%d_%H%M%S)_$$"}
  out="$w260/runs/$run_id"
  resume_flag=
fi
launch_id="$(date +%Y%m%d_%H%M%S)_$$"
gt_tmp="/tmp/${run_id}_${launch_id}"
mkdir -p "$out/logs" "$out/vision" "$out/patrol" "$out/gt" "$out/manager" \
         "$gt_tmp" "$w260/derived"

LOCK_FILE=/tmp/w260_stack.lock
exec 9>"$LOCK_FILE" || { echo "BLOCKED: cannot open lock $LOCK_FILE"; exit 11; }
if ! flock -n 9; then
  echo "BLOCKED: another W2.60 stack holds $LOCK_FILE"; exit 11
fi
echo "$$" > /tmp/w260_stack.pid
{
  echo "LAUNCH pid=$$ run_id=$run_id at=$(date -Is) resume='$resume_flag'"
  echo "SCENARIO=$scenario ROUTE=$route WORLD=$world MAP=$map_yaml"
  echo "PARAMS=$params MAP_PNG=$map_png MAP_OFFSET=($map_offset_x,$map_offset_y)"
  echo "SPAWN world=($home_x,$home_y) VISION_PORT=$vision_port POLICY=$policy"
} | tee -a "$out/logs/launch_record.log"
[ -f "$world" ] || { echo "BLOCKED: no world $world"; exit 6; }
[ -f "$map_yaml" ] || { echo "BLOCKED: no map $map_yaml"; exit 6; }
[ -f "$params" ] || { echo "BLOCKED: no nav2 params $params"; exit 6; }
[ -f "$route" ] || { echo "BLOCKED: no route $route"; exit 6; }
[ -f "$policy" ] || { echo "BLOCKED: no manager policy $policy"; exit 6; }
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
restart_watch_pid=""
VISION_PID_FILE="$out/vision/.vision.pid"
current_vision_pid() { cat "$VISION_PID_FILE" 2>/dev/null || echo ''; }

# Cross-project safety: every child inherits this token, and teardown signals
# only processes whose /proc/<pid>/environ carries it. No comm-name kills, so
# a second project's Gazebo/Nav2 stack can never be taken down here.
export W260_RUN_TOKEN="$run_id"
token_pids() {
  local d p st
  for d in /proc/[0-9]*; do
    p=${d#/proc/}
    [ "$p" = "$$" ] && continue
    # A zombie still carries the token in /proc/<pid>/environ but is already
    # dead; counting it as a survivor made teardown report 1 residual process
    # (D2 evidence, run 184704).  It is reaped when this launcher exits.
    st=$(sed -n 's/^.*) //p' "$d/stat" 2>/dev/null | cut -d' ' -f1)
    [ "$st" = "Z" ] && continue
    tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx "W260_RUN_TOKEN=$run_id" && echo "$p"
  done
}

teardown() {
  note "teardown (graded, token-scoped)"
  [ -n "$restart_watch_pid" ] && kill -TERM "$restart_watch_pid" 2>/dev/null
  [ -n "$patrol_pid" ] && kill -INT "$patrol_pid" 2>/dev/null
  for p in $(token_pids); do kill -INT "$p" 2>/dev/null; done
  for _ in $(seq 1 20); do
    [ -z "$(token_pids)" ] && break
    sleep 1
  done
  for p in $(token_pids); do kill -TERM "$p" 2>/dev/null; done
  sleep 5
  for p in $(token_pids); do kill -KILL "$p" 2>/dev/null; done
  sleep 3
  survivors=$(token_pids)
  post=$(printf '%s\n' "$survivors" | grep -c . 2>/dev/null || true)
  for p in $survivors; do
    echo "post_teardown_survivor pid=$p cmd=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null)" \
      | tee -a "$out/logs/run.log"
  done
  echo "post_teardown_token_pids=${post:-0}" | tee -a "$out/logs/run.log"
}
trap teardown EXIT

pre=$(pgrep -fc "gz sim -s -r|nav2_|ros_gz_bridge|ros_gz_image|w257_vision_node|w260_patrol_node|w255_vision_node|w255_patrol_node" || true)
echo "preflight_procs=${pre:-0}" | tee "$out/logs/preflight.log"
[ "${pre:-0}" = "0" ] || { echo "BLOCKED: ${pre} ROS/Gazebo process(es) already running" | tee -a "$out/logs/preflight.log"; exit 5; }

rm -f /tmp/w260_stop /tmp/w260_pause "$out/manager/vision_restart.request"

note "xacro + sim + spawn at HOME"
xacro namespace:= "$robot_xacro" -o "$w260/derived/robot_w260.sdf" > "$out/logs/xacro.log" 2>&1 || exit 3
gz sim -s -r --iterations 1000000 "$world" > "$out/logs/gz_server.log" 2>&1 9>&- &
pids+=($!)
sleep 12
ros2 run ros_gz_sim create -name turtlebot3_waffle \
  -string "$(cat "$w260/derived/robot_w260.sdf")" \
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
  -r __node:=w260_camera_bridge > "$out/logs/image_bridge.log" 2>&1 9>&- &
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

# The vision node may be restarted by the watcher (a subshell), so its PID is
# kept in a file (VISION_PID_FILE / current_vision_pid are defined above the
# teardown trap; an early exit used to call an as-yet-undefined function).
start_vision() {
  ( cd "$w257/src" && exec python3 w257_vision_node.py \
      --out "$out/vision" --port "$vision_port" \
      --scenario "$scenario" \
      --map-offset-x "$map_offset_x" --map-offset-y "$map_offset_y" \
      --map-png "$map_png" >> "$out/logs/vision_node.log" 2>&1 ) 9>&- &
  vision_pid=$!
  echo "$vision_pid" > "$VISION_PID_FILE"
  pids+=("$vision_pid")
}

wait_vision_ready() {
  local ready=0 code proc shot
  for _ in $(seq 1 120); do
    code=$(curl -s -o "$out/vision/status_probe.json" -w '%{http_code}' \
      "http://127.0.0.1:$vision_port/status.json" 2>/dev/null || true)
    proc=0
    [ "$code" = "200" ] && proc=$(python3 -c "import json;print(json.load(open('$out/vision/status_probe.json'))['frames']['processed'])" 2>/dev/null || echo 0)
    shot=$(ls "$out/vision/frames/"*.jpg 2>/dev/null | head -1)
    if [ "${proc:-0}" -ge 5 ] && [ -n "$shot" ]; then ready=1; break; fi
    sleep 1
  done
  echo "$ready"
}

note "W2.57 perception node (vision :$vision_port)"
: > "$out/logs/vision_node.log"
start_vision
ready=$(wait_vision_ready)
echo "vision_ready=$ready" | tee -a "$out/logs/run.log"
[ "$ready" = "1" ] || { note "BLOCKED: vision node produced no processed frames"; exit 9; }

# Vision restart watcher: the manager writes manager/vision_restart.request when
# the perception stream goes stale.  One request = one graded restart of the
# vision node; the manager bounds how many requests it makes.
(
  last_seq=0
  while [ ! -f /tmp/w260_stop ]; do
    if [ -f "$out/manager/vision_restart.request" ]; then
      seq=$(python3 -c "import json;print(json.load(open('$out/manager/vision_restart.request')).get('seq',0))" 2>/dev/null || echo 0)
      if [ "${seq:-0}" -gt "$last_seq" ]; then
        last_seq=$seq
        old=$(current_vision_pid)
        echo "[$(date +%H:%M:%S)] VISION RESTART requested (seq=$seq old_pid=$old)" >> "$out/logs/run.log"
        [ -n "$old" ] && kill -INT "$old" 2>/dev/null
        for _ in $(seq 1 20); do [ -n "$old" ] && kill -0 "$old" 2>/dev/null || break; sleep 0.5; done
        sleep 1
        start_vision
        rdy=$(wait_vision_ready)
        echo "[$(date +%H:%M:%S)] VISION RESTART done pid=$(current_vision_pid) ready=$rdy (seq=$seq)" >> "$out/logs/run.log"
      fi
    fi
    sleep 1
  done
) 9>&- &
restart_watch_pid=$!

note "patrol manager node (W2.60: retries / pause / checkpoint / breaker)"
( cd "$w260/src" && exec python3 w260_patrol_node.py \
    --route "$route" --out "$out" --policy "$policy" \
    --perception-topic /perception/w257/live \
    --vision-port "$vision_port" \
    --stop-flag /tmp/w260_stop --pause-flag /tmp/w260_pause \
    $resume_flag \
    >> "$out/logs/patrol_node.log" 2>&1 ) 9>&- &
patrol_pid=$!
pids+=("$patrol_pid")

echo "READY run_id=$run_id out=$out vision=$vision_port console=8808" | tee "$out/READY"
note "STACK READY — manager auto-runs; pause=/tmp/w260_pause stop=/tmp/w260_stop"

for _ in $(seq 1 "$run_timeout"); do
  [ -f /tmp/w260_stop ] && break
  if [ -f "$out/patrol/DONE" ]; then
    note "patrol DONE — stack stays up ${hold_after_done}s"
    for _ in $(seq 1 "$hold_after_done"); do
      [ -f /tmp/w260_stop ] && break
      sleep 1
    done
    break
  fi
  sleep 1
done

note "stopping nodes gracefully"
kill -INT "$restart_watch_pid" 2>/dev/null     # no more vision restarts
kill -INT "$patrol_pid" 2>/dev/null
# The adapter may need up to 20 s to have Nav2 cancel an in-flight goal before
# it can write STOPPED; 20 s was too tight (real-run fix, W2.60-R1).
for _ in $(seq 1 40); do [ -f "$out/patrol/summary.json" ] && break; sleep 1; done
sleep 2
vp=$(current_vision_pid)
[ -n "$vp" ] && kill -INT "$vp" 2>/dev/null
for _ in $(seq 1 20); do [ -f "$out/vision/summary.json" ] && break; sleep 1; done
sleep 2
[ -n "$amcl_path_pid" ] && kill -INT "$amcl_path_pid" 2>/dev/null
sleep 1
kill -TERM "$gtraw" 2>/dev/null
sleep 2
# D5 (W2.67-06R1): a resume relaunches Gazebo and its sim clock restarts at 0,
# so writing that dump into gt/ replaced the interrupted launch's real mission
# GT.  That is exactly how run 165143 ended up with "spawn pose, truncated at
# t_sim 143.5": the visible files were the *resume* launch's, not the mission's.
# Each launch now gets its own temp dir; a resume keeps its GT under
# gt/launches/<launch_id>/ and never overwrites the mission's gt/ files.
gt_dest="$out/gt"
if [ -n "$resume_flag" ]; then
  gt_dest="$out/gt/launches/$launch_id"
fi
mkdir -p "$gt_dest"
printf '{"launch_id": "%s", "resume": %s, "started_at": "%s"}\n' \
  "$launch_id" "$([ -n "$resume_flag" ] && echo true || echo false)" "$(date -Is)" \
  > "$gt_dest/launch.json"
cp "$gt_tmp/gt_gz_raw.jsonl" "$gt_dest/gt_gz_raw.jsonl" 2>/dev/null || true
gzip -9 -c "$gt_tmp/gt_gz_raw.jsonl" > "$gt_dest/gt_gz_raw.jsonl.gz" 2>/dev/null \
  && echo "gt_gz=$(wc -c < "$gt_dest/gt_gz_raw.jsonl.gz")" | tee -a "$out/logs/run.log"
echo "gt_dest=$gt_dest (launch_id=$launch_id resume='$resume_flag')" | tee -a "$out/logs/run.log"

note "GT parse (offline, from the Gazebo pose dump)"
gt_parse_log="$out/logs/gt_parse.log"
[ -n "$resume_flag" ] && gt_parse_log="$gt_dest/gt_parse.log"
python3 "$w257/src/w257_gt_recorder.py" \
  --raw "$gt_dest/gt_gz_raw.jsonl" --out "$gt_dest" > "$gt_parse_log" 2>&1
echo "gt_parse_rc=$?" | tee -a "$out/logs/run.log"

note "inventory + scoring (offline, GT untouched)"
if [ -f "$out/vision/records.jsonl" ]; then
  python3 "$w257/src/w257_inventory.py" --records "$out/vision/records.jsonl" \
    --out "$out/inventory.json" --scenario "$scenario" > "$out/logs/inventory.log" 2>&1
  echo "inventory_rc=$?" | tee -a "$out/logs/run.log"
  python3 "$w257/tools/compare_inventory_gt_w257.py" --inventory "$out/inventory.json" \
    --gt "$out/gt/gt_summary.json" --out "$out/evaluation.json" --scenario "$scenario" \
    > "$out/logs/evaluation.log" 2>&1
  echo "evaluation_rc=$?" | tee -a "$out/logs/run.log"
fi
python3 "$w255/tools/amcl_vs_gt.py" --records "$out/vision/records.jsonl" \
  --robot "$out/gt/robot.jsonl" --patrol "$out/patrol/summary.json" \
  --path "$out/amcl_path.jsonl" \
  --map-offset-x "$map_offset_x" --map-offset-y "$map_offset_y" \
  --out "$out/amcl_eval.json" > "$out/logs/amcl_eval.log" 2>&1
echo "amcl_eval_rc=$?" | tee -a "$out/logs/run.log"

note "manager summary (offline scoring of the recovery behaviour)"
python3 "$w260/tools/score_w260.py" --run "$out" > "$out/logs/manager_score.log" 2>&1 || true
tail -3 "$out/logs/manager_score.log" | tee -a "$out/logs/run.log"

note "DONE out=$out"
trap - EXIT
teardown
rm -f /tmp/w260_stack.pid /tmp/w260_stop /tmp/w260_pause
exec 9>&- 2>/dev/null || true
