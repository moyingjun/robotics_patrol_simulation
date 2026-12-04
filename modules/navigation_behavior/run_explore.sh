#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
project=$(cd "$here/../.." && pwd)
if [ "${1:-}" != private ]; then
  [[ "${1:-full}" = full || "$1" = stop ]] || exit 2
  exec unshare -Urnm --propagation private bash "$here/run_explore.sh" private "${1:-full}"
fi
profile="$2"
ip link set lo up
mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w212p2-explore-shm /dev/shm
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=194 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
read -r W11_CONTROL_CPUS W11_BACKGROUND_CPUS < <(python3 -B "$here/../mission_ui/affinity11.py")
export W11_CONTROL_CPUS W11_BACKGROUND_CPUS
taskset -pc "$W11_BACKGROUND_CPUS" "$$" >/dev/null
rid="w266o_$(date +%Y%m%d_%H%M%S)_$(tr -d '-' < /proc/sys/kernel/random/uuid | cut -c1-10)"
export GZ_PARTITION="w212p2_explore_$rid"
export GZ_SIM_RESOURCE_PATH="$project/modules/inventory_mapping/models:$project/modules/shelf_assets/models:/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models:/opt/ros/jazzy/share"
export SDF_PATH="$GZ_SIM_RESOURCE_PATH"
r="$here/exploration/$rid"
mkdir -p "$r"
echo "$profile" > "$r/profile"
echo "exploration=$r"
python3 -B "$here/w266_online_launcher.py" "$rid" > "$r/launcher.log" 2>&1 &
launcher=$!
http=http://127.0.0.1:8848
release="$project/modules/stop_integration/candidate_8848/backend/tools/w266_stop_stack.py"
cleanup() {
  set +e
  if [ -s "$r/run_meta.json" ] && [ -s "$r/control/stop_worker_ready.json" ]; then
    local body
    body=$(printf '{"run_id":"%s","operator":true,"action":"stop"}' "$rid")
    curl --noproxy 127.0.0.1 -sS --max-time 12 -X POST -H "Origin: $http" -H 'Content-Type: application/json' -d "$body" "$http/api/operator/stop" > "$r/stop-request.json"
    for _ in $(seq 1 40); do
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
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for _ in $(seq 1 230); do
  if [ -s "$r/control/stop_worker_ready.json" ] && [ -f "$r/READY" ] && curl --noproxy 127.0.0.1 -fsS "$http/api/health" > "$r/health.json"; then
    break
  fi
  kill -0 "$launcher" 2>/dev/null || exit 14
  sleep 1
done
test -f "$r/READY"
run_token=$(python3 -B - "$r/run_meta.json" "$rid" "$launcher" <<'PY'
import json, sys
meta=json.load(open(sys.argv[1]))
if meta["run_id"]!=sys.argv[2] or meta.get("state")!="READY" or meta["pid"]!=int(sys.argv[3]):
    raise SystemExit("Explorer run identity was not established")
print(meta["run_token"])
PY
)
python3 -B "$here/gt_stream.py" "$r/gt.jsonl" > "$r/gt.log" 2>&1 &
recorder=$!
set +e
W266_RUN_TOKEN="$run_token" python3 -B "$here/dynamic_explore.py" "$r" "$profile" > "$r/explorer.log" 2>&1
code=$?
echo "$code" > "$r/explorer.exit"
exit "$code"
