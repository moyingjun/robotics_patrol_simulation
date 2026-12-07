#!/usr/bin/env bash
set -eo pipefail
d=$(cd -- "$(dirname -- "$0")" && pwd)
p=$(cd "$d/../.." && pwd)
c="$p/modules/stop_evidence_tools"
cd "$d"
read -r W11_CONTROL_CPUS W11_BACKGROUND_CPUS < <(python3 -B "$d/affinity11.py")
export W11_CONTROL_CPUS W11_BACKGROUND_CPUS
taskset -pc "$W11_BACKGROUND_CPUS" "$$" >/dev/null
ip link set lo up
mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w26710r1-shm /dev/shm
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=86 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export W260_RUN_ID="w260_$(date +%Y%m%d_%H%M%S)_w210r1"
export W10_ACTIVE_DATA="$W09_SOCKET_DIR/runtime-data"
export CLOSEOUT_DIR="$c" CLOSEOUT_FORMAL_RUN="$W09_SOCKET_DIR/runs/$W260_RUN_ID"
export GZ_PARTITION="w26710r1_$W260_RUN_ID"
export W260_HOLD_S="${W11_HOLD_S:-840}"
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
route["stations"]=[]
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
src=src.replace(original, repr(str(r.parents[1] / "arbiter11.py")))
src=src.replace('python3 -B '+repr(str(r.parents[1] / "arbiter11.py")), 'taskset -c "$W11_CONTROL_CPUS" python3 -B '+repr(str(r.parents[1] / "arbiter11.py")))
src=src.replace('python3 -B "$CLOSEOUT_DIR/stop_worker.py"', 'taskset -c "$W11_CONTROL_CPUS" python3 -B "$CLOSEOUT_DIR/stop_worker.py"')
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
python3 -B "$d/readonly11.py" "$r/console_state" > "$logs/w260-readonly.log" 2>&1 &
state=$!
python3 -B "$d/web11.py" > "$logs/mission-api.log" 2>&1 &
web=$!
archive_candidate() {
  kill "$state" "$web" 2>/dev/null || true
  wait "$web" 2>/dev/null || true
  mkdir -p "$d/runs/$W260_RUN_ID" "$d/runtime-data/$W260_RUN_ID"
  cp -a -- "$CLOSEOUT_FORMAL_RUN/." "$d/runs/$W260_RUN_ID/"
  if [ -d "$W10_ACTIVE_DATA/$W260_RUN_ID" ]; then
    cp -a -- "$W10_ACTIVE_DATA/$W260_RUN_ID/." "$d/runtime-data/$W260_RUN_ID/"
  fi
  printf '%s committed\n' "$W260_RUN_ID" > "$logs/archive-complete"
}
trap archive_candidate EXIT
bash "$r/run_w260_live.sh" > "$logs/formal-launch.log" 2>&1
