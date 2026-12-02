#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
profile=${1:-faults}
[[ "$profile" = faults || "$profile" = normal ]] || { echo 'Usage: bash run.sh [faults|normal] [previous-proof.json]'; exit 2; }
run_id="w212p1_$(date -u +%Y%m%dT%H%M%S)_$(cat /proc/sys/kernel/random/uuid | cut -c1-8)"
echo "run_id=$run_id"
export W260_RUN_ID="$run_id" W260_RUN_TOKEN="$run_id" W266_RUN_TOKEN="$run_id"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=192 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$run_id" PYTHONDONTWRITEBYTECODE=1
export PHASE1_OUTER_NET
PHASE1_OUTER_NET=$(readlink /proc/self/ns/net)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_SECURITY_ENABLE
source /opt/ros/jazzy/setup.bash
exec unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid w212p1-shm /dev/shm
    exec python3 -B "$1/standby.py" "$2" "$3" "$4"
' phase1 "$here" "$run_id" "$profile" "${2:-}"
