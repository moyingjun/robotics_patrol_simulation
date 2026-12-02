#!/usr/bin/env bash
set -e
profile=$(cd "$(dirname "$0")/.." && pwd)
pid=$(cat "$profile/logs/current_console.pid")
args=$(ps -p "$pid" -o args= || true)
if [[ "$args" != *'/warehouse/scripts/start_console.sh'* ]]; then
 echo 'PID does not match this project console; no signal sent.'; exit 1
fi
kill -TERM "$pid"
for i in $(seq 1 60); do
 if ! kill -0 "$pid" 2>/dev/null; then echo 'Console closed; owned dependencies cleaned up.'; exit 0; fi
 sleep .5
done
echo 'Console still shutting down; inspect current task cancellation.'; exit 1
