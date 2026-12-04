#!/usr/bin/env bash
# W2.67-15-S2-C1: one isolated Phase A zero-target standby run + read-only S2 HTTP.
# No preview/confirm/execute/pause/resume/stop/finish is ever sent by this script.
set -eo pipefail

here=$(cd -- "$(dirname -- "$0")" && pwd)
artifacts=$(cd -- "$here/.." && pwd)
phase_a="$artifacts/navigation_preview"
port=${W267C1_PORT:-8890}
stop_flag=${W267C1_STOP_FLAG:-/tmp/w267s2c1_stop}
lock=/tmp/w260_stack.lock

procs=0
for pat in '[g]z sim' '[r]os2 launch' '[s]lam_toolbox' '[a]mcl' '[w]260_manager' \
           '[o]bserver.py' '[s]top_worker.py' '[o]perator_service.py' '[b]ringup_closeout'; do
    if pgrep -f "$pat" >/dev/null 2>&1; then
        echo "BUSY pattern=$pat"
        pgrep -af "$pat" || true
        procs=1
    fi
done
if [ "$procs" -ne 0 ]; then
    echo "Refusing to start: an existing Gazebo/ROS stack is running (procs!=0)." >&2
    exit 10
fi
if ss -ltn 2>/dev/null | grep -q ":$port "; then
    echo "Refusing to start: port $port is already in use." >&2
    exit 11
fi
if [ -e "$stop_flag" ]; then
    echo "Stop flag already exists: $stop_flag" >&2
    exit 12
fi

rid="w267s2c1_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
dest="$here/runs/$rid"
log="$here/logs/$rid"
mkdir -p "$here/runs" "$log"

source /opt/ros/jazzy/setup.bash
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=196 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$rid" PYTHONDONTWRITEBYTECODE=1
export PHASE1_OUTER_NET
PHASE1_OUTER_NET=$(readlink /proc/self/ns/net)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER

cat > "$log/launch.json" <<EOF
{
  "schema": "w26715.s2.c1.launch.1",
  "run_id": "$rid",
  "dest": "$dest",
  "port": $port,
  "ros_domain_id": "196",
  "gz_partition": "$rid",
  "read_only": true,
  "phase_a_dir": "$phase_a",
  "started_at_utc": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "stop_flag": "$stop_flag",
  "lock": "$lock"
}
EOF
echo "run=$rid"
echo "dest=$dest"
echo "log=$log"

stage_pid=""
server_pid=""
live=""
stopped=0

stop_server(){
    if [ -n "$server_pid" ] && kill -0 "$server_pid" 2>/dev/null; then
        kill -TERM "$server_pid" 2>/dev/null || true
        for _ in $(seq 50); do
            kill -0 "$server_pid" 2>/dev/null || break
            sleep 0.1
        done
        kill -0 "$server_pid" 2>/dev/null && kill -KILL "$server_pid" 2>/dev/null || true
        wait "$server_pid" 2>/dev/null || true
    fi
}

finalize(){
    [ "$stopped" -eq 1 ] && return 0
    stopped=1
    if [ -n "$live" ] && [ -d "$live" ]; then
        date -u +%Y-%m-%dT%H:%M:%SZ > "$live/control/finalize"
        echo "finalize_touched=$live/control/finalize"
    fi
}

cleanup(){
    finalize
    if [ -n "$stage_pid" ] && kill -0 "$stage_pid" 2>/dev/null; then
        wait "$stage_pid" 2>/dev/null || true
    fi
    stop_server
}
trap cleanup EXIT
trap 'exit 130' INT TERM

unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w267c1-shm /dev/shm
    exec python3 -B "$1/stage_a_run.py" "$2" "$3" "$4"
' stageC1 "$phase_a" "$rid" "$dest" normal >"$log/stage.log" 2>&1 &
stage_pid=$!
echo "stage_pid=$stage_pid"

for _ in $(seq 200); do
    if [ -s "$dest/live.path" ]; then break; fi
    if ! kill -0 "$stage_pid" 2>/dev/null; then
        echo "Phase A stage exited before live.path" >&2
        tail -80 "$log/stage.log" >&2 || true
        exit 14
    fi
    sleep 1
done
test -s "$dest/live.path" || { echo "live.path timeout" >&2; tail -80 "$log/stage.log" >&2; exit 15; }
live=$(cat "$dest/live.path")
echo "live=$live"

bash -lc "source /opt/ros/jazzy/setup.bash; exec python3 -B '$here/src/live_server.py' --dest '$dest' --evidence '$log' --port $port" \
    >"$log/server.log" 2>&1 &
server_pid=$!
echo "server_pid=$server_pid"

ready=0
for _ in $(seq 80); do
    if python3 - "$port" <<'PY' >/dev/null 2>&1
import json, sys, urllib.request
with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/api/s2/health", timeout=1) as response:
    payload = json.load(response)
raise SystemExit(0 if payload.get("ok") else 1)
PY
    then ready=1; break; fi
    if ! kill -0 "$server_pid" 2>/dev/null; then
        echo "live_server exited during startup" >&2
        tail -80 "$log/server.log" >&2 || true
        exit 16
    fi
    sleep 0.5
done
if [ "$ready" -ne 1 ]; then
    echo "live_server health did not become ready" >&2
    tail -80 "$log/server.log" >&2 || true
    exit 17
fi

python3 - "$here/evidence/current_run.json" "$rid" "$dest" "$live" "$port" <<'PY'
import json, sys, datetime
path, rid, dest, live, port = sys.argv[1:6]
payload = {
    "schema": "w26715.s2.c1.current_run.1",
    "run_id": rid,
    "dest": dest,
    "live": live,
    "port": int(port),
    "url": f"http://127.0.0.1:{port}/",
    "health": f"http://127.0.0.1:{port}/api/s2/health",
    "started_at": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
    "read_only": True,
}
with open(path, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
PY
echo "LIVE_READY http://127.0.0.1:$port/ run=$rid"
echo "To stop: touch $stop_flag"

while [ ! -e "$stop_flag" ]; do
    if ! kill -0 "$stage_pid" 2>/dev/null; then
        echo "Phase A stage exited unexpectedly; stopping adapter" >&2
        break
    fi
    sleep 1
done

finalize
wait "$stage_pid" || true
stop_server

rc=0
python3 - "$dest" "$log" "$rid" <<'PY' || rc=$?
import json, os, sys, datetime, pathlib
dest, log = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
rid = sys.argv[3]
def read(name):
    try:
        return json.loads((dest / name).read_text(encoding="utf-8"))
    except Exception:
        return None
receipt = read("control/cancel_result.json")
cleanup = read("cleanup.json")
summary = {
    "schema": "w26715.s2.c1.stop.1",
    "run_id": str(rid),
    "stopped_at": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
    "receipt_phase": (receipt or {}).get("phase"),
    "receipt_ok": (receipt or {}).get("ok"),
    "active_before": (receipt or {}).get("active_before"),
    "remaining_active": (receipt or {}).get("remaining_active"),
    "joint_window_s": (receipt or {}).get("joint_window_s"),
    "quiet": (receipt or {}).get("quiet"),
    "unverified_motion_risk": (receipt or {}).get("unverified_motion_risk"),
    "cleanup_lock_released": (cleanup or {}).get("lock_released"),
    "cleanup_remaining_pids": (cleanup or {}).get("remaining_token_pids"),
    "cleanup_error": (cleanup or {}).get("error"),
    "evidence_copied": (dest / "map.json").is_file() and (dest / "proof.json").is_file(),
}
(log / "stop.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({"stop": summary["receipt_phase"], "active_before": summary["active_before"],
                  "cleanup_remaining_pids": summary["cleanup_remaining_pids"]}, ensure_ascii=False))
raise SystemExit(0 if (receipt or {}).get("ok") and (cleanup or {}).get("lock_released") else 1)
PY
echo "STOPPED run=$rid rc=$rc"
exit "$rc"
