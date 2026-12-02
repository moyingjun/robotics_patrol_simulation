#!/usr/bin/env bash
# Stop only the camera bridge identified by this project's PID and node name.
set -e
profile=$(cd "$(dirname "$0")/.." && pwd)
pid=$(cat "$profile/logs/current_camera_bridge.pid")
args=$(ps -p "$pid" -o args= || true)
if [[ "$args" != *'/ros_gz_image/image_bridge'*'warehouse_camera_bridge'* ]]; then
 echo 'PID does not match this project camera bridge; no signal sent.'; exit 1
fi
kill -TERM "$pid"
for i in $(seq 1 20); do
 if ! kill -0 "$pid" 2>/dev/null; then echo 'Project camera bridge stopped.'; exit 0; fi
 sleep .25
done
echo 'Camera bridge still shutting down; inspect its PID.'; exit 1
