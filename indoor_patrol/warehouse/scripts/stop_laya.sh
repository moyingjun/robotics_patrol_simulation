#!/usr/bin/env bash
set -e
profile=$(cd "$(dirname "$0")/.." && pwd)
pid=$(cat "$profile/logs/current_laya.pid")
args=$(ps -p "$pid" -o args= || true)
expected="$HOME/.local/share/indoor_patrol/laya/venv/bin/laya-serve"
expected_cuda="$HOME/.local/share/indoor_patrol/laya/venv_cuda/bin/laya-serve"
if [[ "$args" != *"$expected"* && "$args" != *"$expected_cuda"* ]]; then
 echo 'PID does not match this project Laya service; no signal sent.'; exit 1
fi
kill -TERM "$pid"
for i in $(seq 1 20); do
 if ! kill -0 "$pid" 2>/dev/null; then echo 'Project Laya service stopped.'; exit 0; fi
 sleep .5
done
echo 'Service did not exit within 10 seconds.'; exit 1
