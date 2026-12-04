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
gateway_script="$artifacts/reporting/host/gateway_candidate.py"
# No external override may switch the gateway or enable the obstacle agent.
unset W26723_OBSTACLE_INTEGRATION W26723_OBSTACLE_AGENT W26725_SOURCE_ROOT PYTHONPATH W26717B_JOY_BRIDGE
export W26725_SOURCE_ROOT="$(cd -- "$artifacts/.." && pwd)"
overlay=${W26717B_NAV2_OVERLAY:-/tmp/w267c0r2-nav2}
gateway_port=${W26717B_GATEWAY_PORT:-8943}
proxy_port=${W26717B_PROXY_PORT:-8944}
mkdir -p "$candidate/evidence"
mode=${1:-stack-only}
case "$mode" in
    stack-only) ;;
    auto) echo "auto mode is disabled in W2.67-17-B: the operator performs the real acceptance." >&2; exit 2 ;;
    *) echo "usage: bash run_integrated.sh [stack-only]" >&2; exit 2 ;;
esac
export W268_SCENE="${2:-baseline}" W268_BACKUP=0
case "$W268_SCENE" in
    baseline|qr|qr-anomaly|qr-random|stock) ;;
    qr-backup) export W268_BACKUP=1 ;;
    *) echo "usage: start_demo.cmd [baseline|qr|qr-anomaly|qr-backup|qr-random]" >&2; exit 2 ;;
esac

# Serialize ownership of current_run.json, including preflight failures.
exec 9>>"$candidate/evidence/launcher.lock"
flock -n 9 || { echo "Another integrated launcher owns current_run.json" >&2; exit 10; }

rid="w26717b_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
stop_flag="$candidate/evidence/stop.$rid"
dest="$candidate/runs/$rid"
log="$candidate/logs/$rid"
receipts="/tmp/w26717b-receipts-$rid"
started_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)
stage_pid=""; server_pid=""; proxy_pid=""; live=""
starting_child=0; interrupted=0

write_current(){
    python3 - "$candidate/evidence/current_run.json" "$rid" "$dest" "$live" \
        "$proxy_port" "$mode" "$started_at" "$1" "${2:-0}" "$stop_flag" <<'PY'
import datetime, json, os, sys, tempfile
from pathlib import Path

path, rid, dest, live, proxy_port, mode, started_at, state, rc, stop_flag = sys.argv[1:]
active = state == "ACTIVE"
payload = {"schema": "w26717b.current_run.1", "run_id": rid, "dest": dest,
           "state": state, "live": live if active else None, "mode": mode,
           "proxy_port": int(proxy_port),
           "proxy_url": f"http://127.0.0.1:{proxy_port}/" if active else None,
           "stop_flag": stop_flag if state in {"STARTING", "ACTIVE"} else None,
           "started_at": started_at, "ros_domain_id": "198", "auto_drive": False}

def atomic_write(target):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=target.parent,
                                         prefix=target.name + ".", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(payload, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        os.replace(temporary, target)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)

archive_error = None
if state in {"FINISHED", "FAILED"}:
    payload["finished_at"] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")
    payload["exit_code"] = int(rc)
    try:
        archive = Path(dest)
        archive.mkdir(parents=True, exist_ok=True)
        (archive / "live.path").unlink(missing_ok=True)
        atomic_write(archive / "launcher_result.json")
    except OSError as error:
        archive_error = error
        payload.update(state="FAILED", exit_code=int(rc) or 1)
atomic_write(Path(path))
if archive_error is not None:
    raise archive_error
PY
}

child_alive(){
    [ -n "$1" ] || return 1
    case $'\n'"$(jobs -pr; jobs -ps)"$'\n' in
        *$'\n'"$1"$'\n'*) return 0 ;;
        *) return 1 ;;
    esac
}

wait_for_exit(){
    local pid=$1 polls=$2
    while child_alive "$pid"; do
        (( polls > 0 )) || return 1
        polls=$((polls - 1))
        sleep 0.1
    done
}

stop_proc(){
    local pid=$1
    [ -n "$pid" ] || return 0
    if child_alive "$pid"; then
        kill -TERM "$pid" 2>/dev/null || true
        if ! wait_for_exit "$pid" 30; then
            kill -KILL "$pid" 2>/dev/null || true
            wait_for_exit "$pid" 20 || return 1
        fi
    fi
    wait "$pid" 2>/dev/null || true
}

finalize(){
    child_alive "$stage_pid" || return 0
    if [ -n "$live" ] && date -u +%Y-%m-%dT%H:%M:%SZ > "$live/control/finalize"; then
        echo "finalize_touched=$live/control/finalize"
    else
        # The stage handles TERM as KeyboardInterrupt and enters its scoped
        # STOP and cleanup even before it publishes live.path.
        kill -TERM "$stage_pid" 2>/dev/null || true
    fi
}

kill_scoped_survivors(){
    # Used only after the stage failed to finish cleanup. A pidfd pins each
    # process lifetime while the exact, per-run environment token is checked.
    timeout -k 1s 5s python3 - "$rid" <<'PY'
import os, signal, sys
from pathlib import Path

token = f"W260_RUN_TOKEN={sys.argv[1]}".encode()
for entry in Path("/proc").iterdir():
    if not entry.name.isdecimal() or int(entry.name) in (os.getpid(), os.getppid()):
        continue
    try:
        fd = os.pidfd_open(int(entry.name))
        try:
            if token in (entry / "environ").read_bytes().split(b"\0"):
                signal.pidfd_send_signal(fd, signal.SIGKILL)
        finally:
            os.close(fd)
    except (ProcessLookupError, FileNotFoundError, PermissionError):
        continue
PY
}

on_signal(){
    interrupted=$1
    # Capture the PID before acting on a signal received between & and $!.
    [ "$starting_child" -eq 1 ] || exit "$interrupted"
}

wait_for_stage_close(){
    local polls=1500 late_checked=0
    while child_alive "$stage_pid"; do
        (( polls > 0 )) || return 1
        if [ -z "$live" ] && [ "$late_checked" -eq 0 ] && [ -s "$dest/live.path" ]; then
            late_checked=1
            local pending_live
            pending_live=$(cat "$dest/live.path")
            if check_run_files "$pending_live"; then
                live=$pending_live
                finalize
            fi
        fi
        polls=$((polls - 1))
        sleep 0.1
    done
}


cleanup(){
    local rc=$? stage_rc=0 cleanup_rc=0 state=FAILED
    trap '' INT TERM
    trap - EXIT
    set +e
    write_current STOPPING "$rc" || cleanup_rc=1
    finalize
    stop_proc "$proxy_pid" || cleanup_rc=1
    stop_proc "$server_pid" || cleanup_rc=1
    if [ -n "$stage_pid" ]; then
        if ! wait_for_stage_close; then
            echo "stage cleanup timed out; escalating for run=$rid" >&2
            kill -KILL "$stage_pid" 2>/dev/null || true
            wait_for_exit "$stage_pid" 20 || cleanup_rc=1
            stage_rc=1
        fi
        if ! child_alive "$stage_pid"; then
            wait "$stage_pid" 2>/dev/null || stage_rc=$?
        fi
        echo "stage_exited rc=$stage_rc"
        if [ -d "$receipts" ] && [ -d "$dest" ]; then
            timeout -k 2s 15s cp -a "$receipts" "$dest/navfn-receipts" || cleanup_rc=1
        fi
        if ! write_stop_summary; then
            cleanup_rc=1
            kill_scoped_survivors || true
        fi
    else
        cleanup_rc=1
    fi
    if [ "$rc" -eq 0 ] && [ "$stage_rc" -eq 0 ] && [ "$cleanup_rc" -eq 0 ]; then
        state=FINISHED
    elif [ "$rc" -eq 0 ]; then
        rc=1
    fi
    # 先记录启动器终态，再交接报告。Collector 依据该回执核对运行归属。
    write_current "$state" "$rc" || { [ "$rc" -ne 0 ] || rc=1; }
    # 如果任务 worker 已退出，先从归档补写可能缺失的任务级简报。
    if ! (cd -- "$W26725_SOURCE_ROOT" && python3 -B -m backend.archive_task_fallback "$dest"); then
        echo "中断任务简报补写失败 run=$rid" >&2
    fi
    if ! python3 -B "$artifacts/reporting/host/report_handoff.py" "$dest" "$rid" "$candidate/reports"; then
        echo "巡检报告生成失败 run=$rid archive=$dest" >&2
        if [ "$rc" -eq 0 ]; then
            rc=1
        fi
    fi
    echo "STOPPED run=$rid rc=$rc"
    exit "$rc"
}

main(){
trap cleanup EXIT
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
write_current STARTING

if [ -z "${W26717B_NAV2_OVERLAY+x}" ] && [ ! -f "$overlay/install/setup.bash" ]; then
    overlay=$(bash "$W26725_SOURCE_ROOT/packages/nav2/prepare.sh") || exit 9
fi
[ -f "$overlay/install/setup.bash" ] || { echo "missing Nav2 overlay at $overlay" >&2; exit 9; }
[ -s "$artifacts/navigation_behavior/route.xml" ] || {
    echo "missing Nav2 behavior tree: $artifacts/navigation_behavior/route.xml" >&2
    exit 9
}

# W2.68 starts only in its own user/network/mount namespace and Gazebo partition.
# The launcher flock and stage lock are specific to this candidate.
for port in "$gateway_port" "$proxy_port"; do
    if ss -ltn 2>/dev/null | grep -q ":$port "; then
        echo "Refusing to start: port $port is already in use." >&2
        exit 11
    fi
done
mkdir -p "$candidate/runs" "$log"
install -d -m 700 "$receipts"

source /opt/ros/jazzy/setup.bash
source "$overlay/install/setup.bash"
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export W268_STACK_LOCK="$candidate/evidence/stage.lock"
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

starting_child=1
unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w26717b-shm /dev/shm
    exec python3 -B "$1/w267_17_b_stage.py" "$2" "$3"
' w26717b "$artifacts/reporting/host" "$rid" "$dest" 9>&- >"$log/stage.log" 2>&1 &
stage_pid=$!
starting_child=0
[ "$interrupted" -eq 0 ] || exit "$interrupted"
echo "stage_pid=$stage_pid"

for _ in $(seq 480); do
    [ ! -e "$stop_flag" ] || exit 130
    if [ -s "$dest/live.path" ]; then break; fi
    if ! child_alive "$stage_pid"; then
        echo "W2.67-17-B stage exited before live.path" >&2
        tail -200 "$log/stage.log" >&2 || true
        exit 14
    fi
    sleep 1
done
test -s "$dest/live.path" || { echo "live.path timeout" >&2; tail -200 "$log/stage.log" >&2; exit 15; }
pending_live=$(cat "$dest/live.path")
check_run_files "$pending_live" || exit 18
live=$pending_live
echo "live=$live"

starting_child=1
W26717B_GATEWAY_PORT="$gateway_port" python3 -B "$gateway_script" "$live" 9>&- >"$log/server.log" 2>&1 &
server_pid=$!
python3 -B "$here/tools/api_proxy.py" "$proxy_port" 127.0.0.1 "$gateway_port" 9>&- >"$log/proxy.log" 2>&1 &
proxy_pid=$!
starting_child=0
[ "$interrupted" -eq 0 ] || exit "$interrupted"
echo "server_pid=$server_pid proxy_pid=$proxy_pid"

ready=0
for _ in $(seq 120); do
    [ ! -e "$stop_flag" ] || exit 130
    if check_workbench; then ready=1; break; else probe_rc=$?; fi
    [ "$probe_rc" -ne 2 ] || { echo "workbench status run_id mismatch" >&2; exit 18; }
    if ! child_alive "$server_pid" || ! child_alive "$proxy_pid" || ! child_alive "$stage_pid"; then
        echo "workbench, proxy or stage exited during startup" >&2
        tail -80 "$log/server.log" >&2 || true
        exit 16
    fi
    sleep 0.5
done
[ "$ready" -eq 1 ] || { echo "workbench status did not become ready" >&2; tail -80 "$log/server.log" >&2 || true; exit 17; }
check_run_files "$live" || exit 18
child_alive "$stage_pid" && child_alive "$server_pid" && child_alive "$proxy_pid" || exit 16
write_current ACTIVE
echo "LIVE_READY run=$rid url=http://127.0.0.1:$proxy_port/"
echo "To stop: touch $stop_flag"
echo "safe standby: no mission, no navigation goal, no nonzero velocity was sent"

stack_budget=${W26717B_STACK_SECONDS:-2400}
for _ in $(seq "$stack_budget"); do
    if [ -e "$stop_flag" ] || ! child_alive "$stage_pid"; then break; fi
    if ! child_alive "$server_pid" || ! child_alive "$proxy_pid"; then
        echo "workbench or proxy exited during standby" >&2
        exit 16
    fi
    sleep 1
done
}

check_run_files(){
    python3 - "$rid" "$1" <<'PY'
import json, sys
from pathlib import Path

rid, live = sys.argv[1:]
run = Path(live)
if not run.is_absolute() or run.name != rid or not (run / "control").is_dir():
    raise SystemExit("live.path does not identify this run")
for name in ("run_meta.json", "c2-preflight.json"):
    try:
        payload = json.loads((run / name).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        payload = None
    if not isinstance(payload, dict) or payload.get("run_id") != rid:
        raise SystemExit(f"{name} run_id mismatch or missing")
PY
}

check_workbench(){
    timeout -k 1s 4s python3 - "$proxy_port" "$rid" <<'PY'
import json, sys, urllib.request

port, rid = sys.argv[1:]
try:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/w2/status", timeout=2) as response:
        payload = json.load(response)
except (OSError, ValueError):
    raise SystemExit(1)
raise SystemExit(0 if isinstance(payload, dict) and payload.get("run_id") == rid else 2)
PY
}

write_stop_summary(){
    timeout -k 2s 15s python3 - "$dest" "$log" "$rid" "$gateway_port" "$proxy_port" <<'PY'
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
marker = "w26717b.stop.1"
residual = (cleanup or {}).get("remaining_token_pids") or []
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
raise SystemExit(0 if ((cleanup or {}).get("run_id") == rid
                      and summary["stop_ok"] is True and summary["stop_phase"] == "STOPPED_SETTLED"
                      and summary["cleanup_failure"] is None and summary["cleanup_stop_error"] is None
                      and summary["lock_released"] is True and summary["remaining_token_pids"] == []
                      and not residual and not any(summary["listeners_after"].values())) else 1)
PY
}

main; exit
