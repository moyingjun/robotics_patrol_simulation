#!/usr/bin/env bash
# W2.66-A4 read-only observer session.
#
# Keeps a WSL session alive for the duration of the probe so the JSONL record
# (map/costmap/TF/odom/lifecycle/action/resource) covers the live run.  The
# probe subscribes only; it publishes nothing and sends no goal.
#
#   bash ready/w266_a4_probe_session.sh <run_dir> [duration_s]
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
run_dir="${1:?usage: w266_a4_probe_session.sh RUN_DIR [DURATION_S]}"
duration="${2:-660}"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
unset ROS_LOCALHOST_ONLY
cd "$root/modules/map_and_control_ui"
exec python3 -B tools/w266_a4_probe.py \
  --run-dir "$run_dir" \
  --duration "$duration" \
  --stop-file "/tmp/w266_probe_stop_$(basename "$run_dir")"
