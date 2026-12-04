#!/usr/bin/env bash
# W2.57 unified console: static page + supervisor over run_w257_slam_patrol.sh.
# Binds 0.0.0.0 (WSL2 mirrored networking; 127.0.0.1 would not be reachable from
# Windows).  This process never touches Gazebo/ROS itself; it only:
#   - starts the existing run entry point (single instance, launcher flock),
#   - requests stop via /tmp/w257_stop (the launcher's graded teardown),
#   - reads run files + vision /status.json + /proc and recomputes inventory
#     with the same w257_inventory.py used by the runs.
here=$(cd "$(dirname "$0")" && pwd)
w257=$(cd "$here/.." && pwd)
cd "$w257" || exit 1
exec python3 -u "$w257/web/server_a4.py" --bind 0.0.0.0 --port "${W257_CONSOLE_PORT:-8807}"
