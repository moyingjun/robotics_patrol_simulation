#!/usr/bin/env bash
# W2.67-22: retained W2.67-21 preflight; additive workbench gateway.
#   stack-only  start the stack and workbench server only (the only mode)
#
# Safety: this launcher never starts a mission, never sends a goal and never
# drives the robot.  It leaves the stack in safe standby for the operator.
set -eo pipefail

candidate=$(cd -- "$(dirname -- "$0")" && pwd)
artifacts=$(cd -- "$candidate/.." && pwd)
here="$artifacts/patrol_integration/integration"
gateway_script="$candidate/host/autonomy_gateway.py"
if [ "${W26723_OBSTACLE_INTEGRATION:-0}" = 1 ]; then
    workstream="$artifacts/obstacle_integration/workstreams/03_dynamic_obstacle"
    gateway_script="$workstream/fix/host/autonomy_gateway.py"
    export W26723_OBSTACLE_AGENT="$workstream/fix/host/c6_obstacle_agent.py"
    candidate="$workstream/runtime"
fi
overlay=${W26717B_NAV2_OVERLAY:-/tmp/w267c0r2-nav2}
gateway_port=${W26717B_GATEWAY_PORT:-8923}
proxy_port=${W26717B_PROXY_PORT:-8924}
stop_flag=${W26717B_STOP_FLAG:-/tmp/w267_22_stop}
mode=${1:-stack-only}
case "$mode" in
    stack-only) ;;
    auto) echo "auto mode is disabled in W2.67-17-B: the operator performs the real acceptance." >&2; exit 2 ;;
    *) echo "usage: bash run_live.sh [stack-only]" >&2; exit 2 ;;
esac

[ -f "$overlay/install/setup.bash" ] || { echo "missing Nav2 overlay at $overlay" >&2; exit 9; }

procs=0
for pat in '[g]z sim' '[r]os2 launch' '[s]lam_toolbox' '[a]mcl' '[w]260_manager' \
           '[o]bserver.py' '[s]top_worker.py' '[o]perator_service.py' '[b]ringup_closeout' \
           '[c]2_probe.py' '[c]2_probe_candidate.py' 'camera_and_voice/host/[s]tage.py' '[c]2_watch.py' '[c]4_stage.py' '[c]5_stage.py' '[c]6_stage.py' \
           '[c]6_collector.py' '[c]6_codex_bridge.py' '[c]6_obstacle_agent.py' \
           '[w]267_16_stage.py' '[w]267_17_b_stage.py' '[w]267_16_arbiter.py' '[t]ask_operator.py' \
           '[p]atrol_worker.py' '[c]4_arbiter.py' '[c]5_arbiter.py' \
           '[h]ost/server.py' '[h]ost/live_server.py' 'camera_and_voice/host/[g]ateway.py' 'session_launch/host/[a]utonomy_gateway.py' '03_dynamic_obstacle/fix/host/[a]utonomy_gateway.py' '[a]pi_proxy.py' '[p]lanner_server'; do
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
for port in "$gateway_port" "$proxy_port"; do
    if ss -ltn 2>/dev/null | grep -q ":$port "; then
        echo "Refusing to start: port $port is already in use." >&2
        exit 11
    fi
done
if [ -e "$stop_flag" ]; then
    rm -f "$stop_flag"
fi

rid="w26717b_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
dest="$candidate/runs/$rid"
log="$candidate/logs/$rid"
receipts="/tmp/w26717b-receipts-$rid"
mkdir -p "$candidate/runs" "$log" "$candidate/evidence"
install -d -m 700 "$receipts"

source /opt/ros/jazzy/setup.bash
source "$overlay/install/setup.bash"
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=198 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$rid" PYTHONDONTWRITEBYTECODE=1
export W26715_NAVFN_RECEIPTS="$receipts"
export PHASE1_OUTER_NET
PHASE1_OUTER_NET=$(readlink /proc/self/ns/net)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER

{
    echo "git_head=$(git -C "$overlay/src" rev-parse HEAD 2>/dev/null || true)"
    echo "pkg_prefix=$(ros2 pkg prefix nav2_planner)"
    echo "costmap_prefix=$(ros2 pkg prefix nav2_costmap_2d)"
    sha256sum "$overlay/install/lib/libnav2_navfn_planner.so" \
              "$overlay/install/lib/libnav2_costmap_2d_core.so"
} >"$log/overlay_provenance.txt" 2>&1
if ! grep -q "^pkg_prefix=$overlay" "$log/overlay_provenance.txt"; then
    echo "Nav2 overlay does not take precedence over the system install" >&2
    cat "$log/overlay_provenance.txt" >&2
    exit 13
fi

cat > "$log/launch.json" <<EOF
{
  "schema": "w26717b.launch.1",
  "run_id": "$rid",
  "dest": "$dest",
  "mode": "$mode",
  "gateway_port": $gateway_port,
  "proxy_port": $proxy_port,
  "ros_domain_id": "198",
  "gz_partition": "$rid",
  "overlay": "$overlay",
  "started_at_utc": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "stop_flag": "$stop_flag",
  "auto_drive": false
}
EOF
echo "run=$rid"
echo "dest=$dest"
echo "log=$log"

stage_pid=""; server_pid=""; proxy_pid=""; live=""; stopped=0

stop_proc(){
    pid=$1
    [ -n "$pid" ] || return 0
    kill -0 "$pid" 2>/dev/null || return 0
    kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 100); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        for _ in $(seq 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    fi
    kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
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
    stop_proc "$server_pid"
    stop_proc "$proxy_pid"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w26717b-shm /dev/shm
    exec python3 -B "$1/stage.py" "$2" "$3"
' w26717b "$artifacts/camera_and_voice/host" "$rid" "$dest" >"$log/stage.log" 2>&1 &
stage_pid=$!
echo "stage_pid=$stage_pid"

for _ in $(seq 480); do
    if [ -s "$dest/live.path" ]; then break; fi
    if ! kill -0 "$stage_pid" 2>/dev/null; then
        echo "W2.67-17-B stage exited before live.path" >&2
        tail -200 "$log/stage.log" >&2 || true
        exit 14
    fi
    sleep 1
done
test -s "$dest/live.path" || { echo "live.path timeout" >&2; tail -200 "$log/stage.log" >&2; exit 15; }
live=$(cat "$dest/live.path")
echo "live=$live"

W26717B_GATEWAY_PORT="$gateway_port" python3 -B "$gateway_script" "$live" >"$log/server.log" 2>&1 &
server_pid=$!
python3 -B "$here/tools/api_proxy.py" "$proxy_port" 127.0.0.1 "$gateway_port" >"$log/proxy.log" 2>&1 &
proxy_pid=$!
echo "server_pid=$server_pid proxy_pid=$proxy_pid"

ready=0
for _ in $(seq 120); do
    if python3 - "$proxy_port" <<'PY' >/dev/null 2>&1
import json, sys, urllib.request
with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/api/w2/status", timeout=2) as response:
    payload = json.load(response)
raise SystemExit(0 if payload.get("run_id") else 1)
PY
    then ready=1; break; fi
    if ! kill -0 "$server_pid" 2>/dev/null; then
        echo "workbench server exited during startup" >&2
        tail -80 "$log/server.log" >&2 || true
        exit 16
    fi
    sleep 0.5
done
[ "$ready" -eq 1 ] || { echo "workbench status did not become ready" >&2; tail -80 "$log/server.log" >&2; exit 17; }

python3 - "$candidate/evidence/current_run.json" "$rid" "$dest" "$live" "$proxy_port" "$mode" <<'PY'
import datetime, json, sys
path, rid, dest, live, proxy_port, mode = sys.argv[1:7]
payload = {"schema": "w26717b.current_run.1", "run_id": rid, "dest": dest,
           "live": live, "mode": mode, "proxy_port": int(proxy_port),
           "proxy_url": f"http://127.0.0.1:{proxy_port}/",
           "started_at": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
           "ros_domain_id": "198", "auto_drive": False}
with open(path, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
PY
echo "LIVE_READY run=$rid url=http://127.0.0.1:$proxy_port/"
echo "To stop: touch $stop_flag"
echo "safe standby: no mission, no navigation goal, no nonzero velocity was sent"

stack_budget=${W26717B_STACK_SECONDS:-2400}
for _ in $(seq "$stack_budget"); do
    if ! kill -0 "$stage_pid" 2>/dev/null; then break; fi
    if [ -e "$stop_flag" ]; then break; fi
    sleep 1
done
if kill -0 "$stage_pid" 2>/dev/null; then
    echo "stage still running; requesting finalize" >&2
    finalize
    wait "$stage_pid" 2>/dev/null || true
fi
wait "$stage_pid" || true
echo "stage_exited"

[ -d "$receipts" ] && cp -a "$receipts" "$dest/navfn-receipts" 2>/dev/null || true
stop_proc "$server_pid"
stop_proc "$proxy_pid"

rc=0
python3 - "$dest" "$log" "$rid" "$gateway_port" "$proxy_port" <<'PY' || rc=$?
import datetime, json, os, pathlib, subprocess, sys
dest, log = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
rid, gateway_port, proxy_port = sys.argv[3:6]
def read(name):
    try:
        return json.loads((dest / name).read_text(encoding="utf-8"))
    except Exception:
        return None
cleanup = read("cleanup.json")
stop = read("control/cancel_result.json")
status = read("control/patrol_status.json")
def listeners(port):
    out = subprocess.run(["ss", "-ltnH"], capture_output=True, text=True).stdout
    return [line for line in out.splitlines() if f":{port} " in line]
patterns = ["gz sim", "ros2 launch", "slam_toolbox", "amcl", "planner_server",
            "observer.py", "stop_worker.py", "operator_service.py", "task_operator.py", "c2_probe.py",
            "c2_probe_candidate.py", "camera_and_voice/host/stage.py",
            "c2_watch.py", "c6_stage.py", "c6_collector.py", "c6_codex_bridge.py",
            "c6_obstacle_agent.py", "w267_17_b_stage.py", "w267_16_arbiter.py",
            "patrol_worker.py", "c5_arbiter.py", "host/server.py", "host/live_server.py",
            "camera_and_voice/host/gateway.py", "session_launch/host/autonomy_gateway.py", "03_dynamic_obstacle/fix/host/autonomy_gateway.py", "api_proxy.py"]
residual = []
own = {os.getpid(), os.getppid()}
marker = "w26717b.stop.1"
for pattern in patterns:
    out = subprocess.run(["pgrep", "-af", pattern], capture_output=True, text=True).stdout.strip()
    lines = []
    for line in out.splitlines():
        if marker in line:
            continue
        try:
            pid = int(line.split()[0])
        except (ValueError, IndexError):
            continue
        if pid in own:
            continue
        lines.append(line)
    if lines:
        residual.append({"pattern": pattern, "pids": lines})
summary = {
    "schema": marker, "run_id": rid,
    "stopped_at": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
    "stop_phase": (stop or {}).get("phase"), "stop_ok": (stop or {}).get("ok"),
    "patrol_state": (status or {}).get("state"),
    "cleanup_failure": (cleanup or {}).get("failure"),
    "cleanup_stop_error": (cleanup or {}).get("stop_error"),
    "lock_released": (cleanup or {}).get("lock_released_and_reacquired"),
    "remaining_token_pids": (cleanup or {}).get("remaining_token_pids"),
    "residual_processes": residual,
    "listeners_after": {"gateway": listeners(gateway_port), "proxy": listeners(proxy_port)},
}
(log / "stop.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps({"stop": summary["stop_phase"], "residual": len(residual),
                  "lock_released": summary["lock_released"]}, ensure_ascii=False))
raise SystemExit(0 if (summary["stop_ok"] is True and summary["stop_phase"] == "STOPPED_SETTLED"
                      and summary["cleanup_failure"] is None and summary["cleanup_stop_error"] is None
                      and summary["lock_released"] is True and summary["remaining_token_pids"] == []
                      and not residual and not any(summary["listeners_after"].values())) else 1)
PY
echo "STOPPED run=$rid rc=$rc"
exit "$rc"
