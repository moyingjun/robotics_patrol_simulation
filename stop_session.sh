#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
evidence=modules/session_launch/evidence
if [[ -f "$evidence/session.lock" ]] && ! flock -n "$evidence/session.lock" true; then
    touch "$evidence/session.stop"
    echo "STOP requested. Leave the demo window open until cleanup finishes."
else
    bash modules/session_launch/request_stop.sh
fi
