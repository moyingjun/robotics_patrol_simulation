#!/usr/bin/env bash
# Detached console and owned dependencies; never starts a simulation.
set -e
script=$(readlink -f "$0")
if [[ "$0" != "$script" ]]; then exec bash "$script" "$@"; fi
source /opt/ros/jazzy/setup.bash
export TZ=Asia/Shanghai
profile=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$profile/logs/console_runs"
mode=${1:---detached}
if [[ "$mode" != --detached && "$mode" != --foreground ]]; then
 echo 'Usage: start_console.sh [--detached|--foreground]'; exit 2
fi
if [[ "$mode" == --detached ]]; then
 command -v setsid >/dev/null || { echo 'setsid unavailable; no dependency installed.'; exit 2; }
 if ss -ltnH 'sport = :8765' | grep -q .; then echo 'Port 8765 occupied; no duplicate started.'; exit 1; fi
 run_id=$(python3 -c 'import uuid; print(uuid.uuid4().hex)')
 folder="$profile/logs/console_runs/$run_id"; mkdir "$folder"
 nohup setsid env WAREHOUSE_CONSOLE_RUN_ID="$run_id" bash "$script" --foreground < /dev/null > "$folder/supervisor.log" 2>&1 &
 echo "Console startup submitted; run $run_id; log $folder/supervisor.log"
 for attempt in $(seq 1 20); do
  if python3 - "$run_id" <<'PY'
import json,sys,urllib.request
try:
 value=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/health',timeout=.4))
 assert value['service']=='warehouse_panel' and value['run_id']==sys.argv[1]
except Exception:sys.exit(1)
PY
  then echo 'Console HTTP ready; sensor/Nav2 health must be checked separately.'; exit 0; fi
  [[ ! -f "$folder/exit.json" ]] || { echo 'Console exited; inspect exit.json.'; exit 1; }
  sleep .5
 done
 echo 'Readiness unconfirmed; inspect this run, do not launch another.'; exit 3
fi
exec 9>"$profile/logs/console_instance.lock"
flock -n 9 || { echo 'Another supervisor owns this project; no duplicate.'; exit 1; }
if ss -ltnH 'sport = :8765' | grep -q .; then echo 'Console port occupied.'; exit 1; fi
run_id=${WAREHOUSE_CONSOLE_RUN_ID:-$(python3 -c 'import uuid; print(uuid.uuid4().hex)')}
export WAREHOUSE_CONSOLE_RUN_ID="$run_id"
folder="$profile/logs/console_runs/$run_id"; mkdir -p "$folder"
echo $$ > "$profile/logs/current_console.pid"
echo "$run_id" > "$profile/logs/current_console_run.id"
owned=();panel_pid='';panel_exit='UNKNOWN';stop_reason='panel_exit'
python3 - "$folder/start.json" "$$" "$run_id" <<'PY'
from datetime import datetime
import json,os,sys
from pathlib import Path
keys=('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_STATIC_PEERS')
Path(sys.argv[1]).write_text(json.dumps({'supervisor_pid':int(sys.argv[2]),'run_id':sys.argv[3],
 'started_at':datetime.now().astimezone().isoformat(),'environment':{k:os.environ.get(k) for k in keys}},indent=2)+'\n')
PY
cleanup() {
 local supervisor_exit=$1
 trap - EXIT INT TERM HUP
 set +e
 if [[ -n "$panel_pid" ]] && kill -0 "$panel_pid" 2>/dev/null; then
  kill -INT "$panel_pid" 2>/dev/null
  for i in $(seq 1 50); do kill -0 "$panel_pid" 2>/dev/null || break; sleep .5; done
 fi
 if [[ -n "$panel_pid" && "$panel_exit" == UNKNOWN ]] && ! kill -0 "$panel_pid" 2>/dev/null; then
  wait "$panel_pid"; panel_exit=$?
 fi
 for dependency in "${owned[@]}"; do
  command_line=$(ps -p "$dependency" -o args= || true)
  if [[ "$command_line" == *'indoor_patrol/laya/venv'*'/bin/laya-serve'* || "$command_line" == *'warehouse_camera_bridge'* || "$command_line" == *'warehouse/scripts/start_laya.sh'* || "$command_line" == *'warehouse/scripts/start_camera_bridge.sh'* ]]; then
   kill -TERM "$dependency" 2>/dev/null
  fi
 done
 python3 - "$folder/exit.json" "$$" "$panel_pid" "$panel_exit" "$supervisor_exit" "$stop_reason" <<'PY'
from datetime import datetime
import json,sys
from pathlib import Path
Path(sys.argv[1]).write_text(json.dumps({'supervisor_pid':int(sys.argv[2]),'panel_pid':sys.argv[3],
 'panel_exit_code':sys.argv[4],'supervisor_exit_code':int(sys.argv[5]),'reason':sys.argv[6],
 'exited_at':datetime.now().astimezone().isoformat()},indent=2)+'\n')
PY
 wait 2>/dev/null || true
}
trap 'cleanup "$?"' EXIT
trap 'stop_reason=SIGINT; exit 130' INT
trap 'stop_reason=SIGTERM; exit 143' TERM
trap 'stop_reason=SIGHUP; exit 129' HUP
bridge_pid=$(cat "$profile/logs/current_camera_bridge.pid" 2>/dev/null || true)
if [[ -z "$bridge_pid" ]] || ! ps -p "$bridge_pid" -o args= | grep -q 'warehouse_camera_bridge'; then
 bash "$profile/scripts/start_camera_bridge.sh" & owned+=("$!")
fi
if ! python3 -c 'import urllib.request; urllib.request.urlopen("http://127.0.0.1:8766/health",timeout=1)' >/dev/null 2>&1; then
 bash "$profile/scripts/start_laya.sh" > "$profile/logs/laya_console_supervisor.log" 2>&1 & owned+=("$!")
fi
python3 -u "$profile/scripts/panel_server.py" > "$profile/logs/panel_server.log" 2>&1 &
panel_pid=$!
echo "Console process $panel_pid: http://127.0.0.1:8765; run $run_id"
set +e
wait "$panel_pid"; panel_exit=$?
set -e
exit "$panel_exit"
