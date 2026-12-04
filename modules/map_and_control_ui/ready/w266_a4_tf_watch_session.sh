#!/usr/bin/env bash
# W2.66-A4 O-20: start the TF watcher in its own persistent WSL session.
# The watcher is read-only and must be started before the launcher so the
# first map->base_footprint resolution is timed precisely.
#
#   bash ready/w266_a4_tf_watch_session.sh <out_jsonl> [duration_s]
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
out="${1:?usage: w266_a4_tf_watch_session.sh OUT_JSONL [DURATION_S]}"
duration="${2:-900}"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
unset ROS_LOCALHOST_ONLY
cd "$root/modules/map_and_control_ui"
exec python3 -B tools/w266_a4_tf_watch.py --out "$out" --duration "$duration"
