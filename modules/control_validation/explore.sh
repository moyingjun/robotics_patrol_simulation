#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
project=$(cd "$here/../.." && pwd)
if [ "${1:-}" != private ]; then
  exec unshare -Urnm --propagation private bash "$here/explore.sh" private
fi
ip link set lo up
mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w26711r3-explore-shm /dev/shm
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
read -r W11_CONTROL_CPUS W11_BACKGROUND_CPUS < <(python3 -B "$here/../mission_ui/affinity11.py")
export W11_CONTROL_CPUS W11_BACKGROUND_CPUS
taskset -pc "$W11_BACKGROUND_CPUS" "$$" >/dev/null
rid="w266o_$(date +%Y%m%d_%H%M%S)_$(python3 -c 'import secrets; print(secrets.token_hex(5))')"
export GZ_PARTITION="w26711r3_explore_$rid"
export GZ_SIM_RESOURCE_PATH="$project/modules/inventory_mapping/models:$project/modules/shelf_assets/models:/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models:/opt/ros/jazzy/share"
export SDF_PATH="$GZ_SIM_RESOURCE_PATH"
r="$here/exploration/$rid"
mkdir -p "$here/exploration"
printf '%s\n' "$rid" > "$here/exploration/latest"
python3 -B "$here/w266_online_launcher.py" "$rid" > "$here/exploration/$rid-launch.log" 2>&1 &
launcher=$!
http=http://127.0.0.1:8848
release="$project/modules/stop_integration/candidate_8848/backend/tools/w266_stop_stack.py"
cleanup() {
  set +e
  if [ -s "$r/run_meta.json" ] && [ -s "$r/control/stop_worker_ready.json" ]; then
    curl -sS --max-time 10 -X POST -H "Origin: $http" -H 'Content-Type: application/json' \
      -d "$(printf '{"run_id":"%s","operator":true,"action":"stop"}' "$rid")" "$http/api/operator/stop" \
      > "$r/stop-request.json"
    for _ in $(seq 1 55); do
      [ ! -s "$r/stop_verification.json" ] || break
      sleep 1
    done
  fi
  if [ -s "$r/run_meta.json" ]; then
    python3 -B "$release" --run-dir "$r" > "$r/release.json" 2>&1
  fi
  if kill -0 "$launcher" 2>/dev/null; then kill -TERM "$launcher" 2>/dev/null; fi
  wait "$launcher" 2>/dev/null
  if [ -n "${recorder:-}" ]; then
    kill -TERM "$recorder" 2>/dev/null
    wait "$recorder" 2>/dev/null
    python3 -B "$project/modules/inventory_mapping/src/w257_gt_recorder.py" \
      --raw "$r/gt/gt_gz_raw.jsonl" --out "$r/gt" > "$r/gt/parse.log" 2>&1
  fi
}
trap cleanup EXIT
for _ in $(seq 1 230); do
  if [ -s "$r/control/stop_worker_ready.json" ] && [ -f "$r/READY" ] && curl -fsS "$http/api/health" > "$r/health.json"; then
    break
  fi
  kill -0 "$launcher" 2>/dev/null || exit 10
  sleep 1
done
test -f "$r/READY"
# The frozen submission guard requires the capability of the launcher we own.
run_token=$(python3 -B - "$r/run_meta.json" "$rid" "$launcher" <<'PY'
import json, sys
from pathlib import Path
metadata, run_id, pid = sys.argv[1:]
row = json.loads(Path(metadata).read_text())
if row["run_id"] != run_id or row["state"] != "READY" or row["pid"] != int(pid):
    raise SystemExit("Explorer run identity was not established")
print(row["run_token"])
PY
)
mkdir -p "$r/gt"
gz topic -e -t /world/default/dynamic_pose/info --json-output > "$r/gt/gt_gz_raw.jsonl" 2> "$r/gt/subscriber.log" &
recorder=$!
W266_RUN_TOKEN="$run_token" python3 -B "$here/frontier_live.py" "$r" > "$r/explorer.log" 2>&1
