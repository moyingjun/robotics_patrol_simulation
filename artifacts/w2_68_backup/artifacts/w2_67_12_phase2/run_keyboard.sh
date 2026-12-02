#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
rid="w212p2k_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
dest="$here/keyboard/$rid"
mkdir -p "$here/keyboard"
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=193 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$rid" PYTHONDONTWRITEBYTECODE=1
export PHASE2_OUTER_NET=$(readlink /proc/self/ns/net)
export PHASE1_OUTER_NET="$PHASE2_OUTER_NET"
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
unshare -Urnm --propagation private bash -ec '
  ip link set lo up
  mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w212p2-shm /dev/shm
  exec python3 -B "$1/keyboard_run.py" "$2" "$3"
' p2 "$here" "$rid" "$dest" &
sim=$!
cleanup() {
  if [ -n "${gate:-}" ]; then kill -TERM "$gate" 2>/dev/null || true; wait "$gate" 2>/dev/null || true; fi
  if kill -0 "$sim" 2>/dev/null; then kill -TERM "$sim" 2>/dev/null || true; wait "$sim" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for _ in $(seq 120); do
  if [ -s "$dest/live.path" ]; then break; fi
  kill -0 "$sim" 2>/dev/null || exit 14
  sleep 1
done
test -s "$dest/live.path"
env -u W260_RUN_TOKEN -u W266_RUN_TOKEN python3 -B "$here/keyboard_gateway.py" "$dest" > "$dest/gateway.log" 2>&1 &
gate=$!
echo "candidate=$dest http://127.0.0.1:8872/"
wait "$sim"
