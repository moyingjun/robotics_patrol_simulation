#!/usr/bin/env bash
# W2.60 unified console: W2.57 static page + W2.60 mission-manager panel.
#
# Binds 0.0.0.0 (WSL2 mirrored networking; 127.0.0.1 would not be reachable
# from Windows).  This process never touches Gazebo/ROS itself; it only:
#   - starts ready/run_w260_live.sh (single instance via the launcher's flock),
#   - stops it with /tmp/w260_stop, pauses it with /tmp/w260_pause,
#   - resumes an interrupted run with W260_RESUME_RUN=<run_id>,
#   - reads run files + manager checkpoint + vision /status.json + /proc and
#     recomputes inventory with the W2.57 w257_inventory.py (read-only reuse).
#
# Port: 8808 (W2.57 console keeps 8807; W2.56 8806, W2.55 8805).
here=$(cd "$(dirname "$0")" && pwd)
w260=$(cd "$here/.." && pwd)
cd "$w260" || exit 1
exec python3 -u "$w260/web/server_w260.py" --bind 0.0.0.0 --port "${W260_CONSOLE_PORT:-8808}"
