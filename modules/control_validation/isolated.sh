#!/usr/bin/env bash
set -eo pipefail
d=$(cd -- "$(dirname -- "$0")" && pwd)
p=$(cd "$d/../.." && pwd)
c="$p/modules/stop_evidence_tools"
cd "$d"
read -r W11_CONTROL_CPUS W11_BACKGROUND_CPUS < <(python3 -B "$d/../mission_ui/affinity11.py")
export W11_CONTROL_CPUS W11_BACKGROUND_CPUS
taskset -pc "$W11_BACKGROUND_CPUS" "$$" >/dev/null
ip link set lo up
mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w26711r3-shm /dev/shm
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export W260_RUN_ID="w260_$(date +%Y%m%d_%H%M%S)_w211r3_${RANDOM}"
export W10_ACTIVE_DATA="$W09_SOCKET_DIR/runtime-data"
export CLOSEOUT_DIR="$c" CLOSEOUT_FORMAL_RUN="$W09_SOCKET_DIR/runs/$W260_RUN_ID"
export GZ_PARTITION="w26711r3_$W260_RUN_ID"
export W260_HOLD_S="${W12_HOLD_S:-3600}"
mkdir -p "$W10_ACTIVE_DATA" "$d/raw/$W260_RUN_ID" "$CLOSEOUT_FORMAL_RUN"
logs="$d/raw/$W260_RUN_ID"
r="$d/runtime/$W260_RUN_ID"
python3 -B "$c/prepare_formal.py" "$r"
python3 - "$p" "$r" "$W10_ACTIVE_DATA" "$CLOSEOUT_FORMAL_RUN" "$logs" <<'PY'
from pathlib import Path
import json, os, sys, yaml
p,r,data,run,logs=map(Path,sys.argv[1:])
route_file=Path(os.environ.get("W10_ROUTE_CATALOG", p/"modules/inventory_mapping/routes/w257_patrol_slam.json")).resolve(strict=True)
scene_file=Path(os.environ.get("W10_SCENE_CATALOG", p/"modules/inventory_mapping/config/scene_resolved.json")).resolve(strict=True)
(run/"catalog.json").write_text(json.dumps({"route": str(route_file), "scene": str(scene_file)}))
(logs/"runtime-paths.json").write_text(json.dumps({"control":str(run),"data":str(data/run.name)}))
route=json.loads(route_file.read_text())
route["stations"]=[] if os.environ.get("W211_AUTO_REGRESSION") != "1" else [
    row for rack in ("A2", "B1") for row in route["stations"] if row["target"] == rack]
route["description"]="HOME 初始化。无预设巡检站点。"
(r/"home_only.json").write_text(json.dumps(route, ensure_ascii=False), encoding="utf-8")
params=r/"nav2_closeout.yaml"
nav=yaml.safe_load(params.read_text())
nav["collision_monitor"]["ros__parameters"]["stop_pub_timeout"]=3600.0
params.write_text(yaml.safe_dump(nav,sort_keys=False))
entry=r/"run_w260_live.sh"
src=entry.read_text()
fresh = 'out=$(python3 -B "$w260/tools/history_paths.py" new "$run_id") || exit 6'
resume = 'out=$(python3 -B "$w260/tools/history_paths.py" resume "$run_id") || exit 6'
assert src.count(fresh) == src.count(resume) == 1
src = src.replace(fresh, f'out="{data}/$run_id"')
src = src.replace(resume, 'echo "BLOCKED: isolated validation requires a fresh run"; exit 6')
original='"$CLOSEOUT_DIR/arbiter.py"'
assert src.count(original)==1
src=src.replace(original, repr(str(r.parents[1].parent / "mission_ui" / "arbiter11.py")))
src=src.replace('python3 -B '+repr(str(r.parents[1].parent / "mission_ui" / "arbiter11.py")), 'taskset -c "$W11_CONTROL_CPUS" python3 -B '+repr(str(r.parents[1].parent / "mission_ui" / "arbiter11.py")))
src=src.replace('python3 -B "$CLOSEOUT_DIR/stop_worker.py"', 'taskset -c "$W11_CONTROL_CPUS" python3 -B "$CLOSEOUT_DIR/stop_worker.py"')
src = src.replace('"$gt_tmp" "$w260/derived"', '"$gt_tmp"')
assert src.count('$w260/derived/robot_w260.sdf') == 2
src = src.replace('$w260/derived/robot_w260.sdf', '$out/robot_w211.sdf')
budget = r.parents[1] / "stop_budget.py"
assert src.count(' --iterations 1000000') == 1
src = src.replace(' --iterations 1000000', '')
marker = 'note "patrol manager node (W2.60: retries / pause / checkpoint / breaker)"'
assert src.count(marker) == 1
watch = (f'python3 -B {str(budget)!r} "$motion_run" --simulation-limit "${{W211R3_SIM_LIMIT:-3000}}" '
         '>"$motion_run/logs/stop-budget.log" 2>&1 9>&- &\npids+=("$!")\n')
src = src.replace(marker, watch + marker)
if os.environ.get("W211R3_RESUME_AUTO") == "1":
  checkpoint = r.parents[1] / "raw/auto-resume-checkpoint.json"
  captured = json.loads(checkpoint.read_text())
  assert os.environ.get("W211_AUTO_REGRESSION") == "1" and captured["phase"] == "PAUSED"
  assert captured["stations_order"] == [row["name"] for row in route["stations"]]
  assert captured["completed"] == ["obs_A2"] and captured["run_id"] != run.name
  src = src.replace(marker, f'cp -- {str(checkpoint)!r} "$out/manager/mission_state.json"\n'
                    'note "loaded approved AUTO checkpoint input for this isolated dispatch"\n' + marker)
  argument = '    $resume_flag \\\n'
  assert src.count(argument) == 1
  src = src.replace(argument, '    --resume \\\n')
marker = 'note "stopping nodes gracefully"'
assert src.count(marker) == 1
verify = (f'if [ ! -s "$motion_run/control/cancel_result.json" ]; then\n'
          f'  python3 -B {str(budget)!r} "$motion_run" >"$motion_run/logs/teardown-stop.log" 2>&1 '
          '|| note "formal STOP proof unavailable before grace teardown"\nfi\n')
src = src.replace(marker, verify + marker)
entry.write_text(src)
PY
export W260_ROUTE="$r/home_only.json" W260_NAV2_PARAMS="$r/nav2_closeout.yaml"
printf '%s\n' "$W260_RUN_ID" > "$d/raw/live.run"
{
  printf 'outside_net=%s\ninside_net=%s\n' "$W09_OUTER_NET" "$(readlink /proc/self/ns/net)"
  printf 'isolated_shm='; findmnt -n -o SOURCE -T /dev/shm
  printf 'control_cpus=%s background_cpus=%s\n' "$W11_CONTROL_CPUS" "$W11_BACKGROUND_CPUS"
  printf 'domain_id=%s\n' "$ROS_DOMAIN_ID"
} > "$logs/namespace.txt"
python3 -B "$d/readonly12.py" "$r/console_state" > "$logs/w260-readonly.log" 2>&1 &
state=$!
python3 -B "$d/web12.py" > "$logs/mission-api.log" 2>&1 &
web=$!
archive_candidate() {
  kill "$state" "$web" 2>/dev/null || true
  wait "$web" 2>/dev/null || true
  mkdir -p "$d/runs/$W260_RUN_ID" "$d/runtime-data/$W260_RUN_ID"
  cp -a -- "$CLOSEOUT_FORMAL_RUN/." "$d/runs/$W260_RUN_ID/"
  if [ -d "$W10_ACTIVE_DATA/$W260_RUN_ID" ]; then
    data="$W10_ACTIVE_DATA/$W260_RUN_ID"
    dest="$d/runtime-data/$W260_RUN_ID"
    if [ -s "$data/gt/gt_gz_raw.jsonl.gz" ] && gzip -t "$data/gt/gt_gz_raw.jsonl.gz"; then
      tar -C "$data" --exclude='./gt/gt_gz_raw.jsonl' -cf - . | tar -C "$dest" -xf -
    else
      cp -a -- "$data/." "$dest/"
    fi
  fi
  printf '%s committed\n' "$W260_RUN_ID" > "$logs/archive-complete"
}
trap archive_candidate EXIT
bash "$r/run_w260_live.sh" > "$logs/formal-launch.log" 2>&1
