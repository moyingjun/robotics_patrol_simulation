#!/usr/bin/env bash
set -e
pid=${1:?Usage: stop_launch.sh PID}
args=$(ps -p "$pid" -o args= || true)
if [[ "$args" != *'ros2 launch nav2_bringup tb3_simulation_launch.py'* ]]; then echo "PID $pid is not the expected simulation launch"; exit 1; fi
# Gazebo's GUI may outlive its intermediate shell. Record only the known
# descendants before shutdown, and signal only the exact GUI command later.
gui_pids=()
for child in $(pgrep -P "$pid" || true); do
 for grandchild in $(pgrep -P "$child" || true); do
  cmd=$(ps -p "$grandchild" -o args= || true)
  if [[ "$cmd" == 'gz sim -v4 -g' ]]; then gui_pids+=("$grandchild"); fi
 done
done
echo "Stopping simulation launch $pid"
kill -INT "$pid"
for i in $(seq 1 30); do
 if ! kill -0 "$pid" 2>/dev/null; then
  for gui in "${gui_pids[@]}"; do
   cmd=$(ps -p "$gui" -o args= || true)
   if [[ "$cmd" == 'gz sim -v4 -g' ]]; then kill -INT "$gui"; fi
  done
  exit 0
 fi
 sleep 1
done
echo 'Launch did not stop within 30 seconds.'; exit 1
