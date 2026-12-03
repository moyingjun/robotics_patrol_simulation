#!/usr/bin/env bash
set -eo pipefail
d=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY
export CLOSEOUT_DIR="$d"
export W260_RUN_ID="w260_$(date +%Y%m%d_%H%M%S)_closeout"
export CLOSEOUT_FORMAL_RUN="$d/formal/$W260_RUN_ID"
r="$d/formal_runtime/$W260_RUN_ID"
python3 -B "$d/prepare_formal.py" "$r"
export W260_NAV2_PARAMS="$r/nav2_closeout.yaml"
printf '%s\n' "$W260_RUN_ID" > "${CLOSEOUT_FORMAL_MARKER:-$d/raw/formal.run}"
exec bash "$r/run_w260_live.sh"
