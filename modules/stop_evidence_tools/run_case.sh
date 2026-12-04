#!/usr/bin/env bash
set -eo pipefail
d=$(cd "$(dirname "$0")" && pwd)
p=$(cd "$d/../.." && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
mkdir -p "$d/raw"
http=http://127.0.0.1:8848
mode=$1
case "$mode" in
  to_pose|through_poses|waypoints|keyboard) ;;
  *) exit 2;;
esac
tag="$d/raw/$mode${CLOSEOUT_TAG:-}"
if [ "${CLOSEOUT_ATTACH:-0}" = 1 ]; then
  id=$(cat "$tag.run")
else
  id="$(date +w266o_%Y%m%d_%H%M%S)_$(python3 -c 'import secrets;print(secrets.token_hex(5))')"
  printf '%s\n' "$id" > "$tag.run"
  bash "$d/start.sh" "$id" > "$tag-launch.log" 2>&1 &
  runner=$!
fi
r="$d/runs/$id"
echo "RUN $mode $id"
for _ in $(seq 1 220); do
  if [ -s "$r/control/stop_worker_ready.json" ] && grep -q '"state": "READY"' "$r/run_meta.json" && curl -fsS "$http/api/health" > "$tag-health.json"; then break; fi
  if [ -e "$r/BLOCKED.json" ] || [ -e "$r/teardown.json" ]; then cat "$tag-launch.log"; exit 10; fi
  sleep 1
done
test -s "$r/control/stop_worker_ready.json"
if [ "$mode" = keyboard ]; then
  timeout 100 python3 -B "$d/keyboard_probe.py" "$r" "$tag-client.jsonl" > "$tag-client.log" 2>&1 && rc=0 || rc=$?
else
  timeout 90 python3 -B "$d/acceptance.py" "$r" "$mode" "$tag-client.jsonl" > "$tag-client.log" 2>&1 && rc=0 || rc=$?
fi
echo "CLIENT rc=$rc"
if ! [ -e "$r/control/stop_state.json" ]; then
  curl -fsS -X POST -H "Origin: $http" -H 'Content-Type: application/json' \
    -d "$(printf '{"run_id":"%s","operator":true,"action":"stop"}' "$id")" "$http/api/operator/stop" >"$tag-fallback-stop.json"
fi
for _ in $(seq 1 105); do
  if [ -s "$r/stop_verification.json" ] && grep -Eq '"state": "STOPPED"|"state": "STOP_FAILED"' "$r/control/stop_state.json"; then break; fi
  sleep 1
done
test -s "$r/stop_verification.json"
curl -fsS --max-time 8 "$http/api/state" > "$tag-final.json"
python3 - "$r/stop_verification.json" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
stop=d["cancel"]
print("STOP",d["ok"],stop["phase"],stop.get("joint_window_s"),stop.get("action_outcomes"),d["teardown"]["remaining_token_pids"])
PY
python3 -B "$p/modules/stop_integration/candidate_8848/backend/tools/w266_stop_stack.py" --run-dir "$r" > "$tag-release.json"
if [ -n "${runner:-}" ]; then wait "$runner"; fi
echo "RELEASED $mode $id"
