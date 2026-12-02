#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
profile=${1:-normal}
[[ "$profile" = normal || "$profile" = fixture ]] || exit 2
rid="w213a_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
dest="$here/runs/$rid"
source /opt/ros/jazzy/setup.bash
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=195 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$rid" PYTHONDONTWRITEBYTECODE=1
export PHASE1_OUTER_NET
PHASE1_OUTER_NET=$(readlink /proc/self/ns/net)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
echo "run=$rid"
unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w213a-shm /dev/shm
    exec python3 -B "$1/stage_a_run.py" "$2" "$3" "$4"
' stageA "$here" "$rid" "$dest" "$profile" &
sim=$!
cleanup(){
    if [ -n "${gateway:-}" ]; then kill -TERM "$gateway" 2>/dev/null || true; wait "$gateway" 2>/dev/null || true; fi
    if kill -0 "$sim" 2>/dev/null; then kill -TERM "$sim" 2>/dev/null || true; wait "$sim" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for _ in $(seq 160); do
    if [ -s "$dest/live.path" ]; then break; fi
    kill -0 "$sim" 2>/dev/null || exit 14
    sleep 1
done
test -s "$dest/live.path"
env -u W260_RUN_TOKEN -u W266_RUN_TOKEN python3 -B "$here/http_gateway.py" "$dest" > "$dest/gateway.log" 2>&1 &
gateway=$!
echo "candidate=$dest http://127.0.0.1:8873/"
wait "$sim"
