#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
evidence=artifacts/w2_67_22/evidence
if [[ -f "$evidence/session.lock" ]] && ! flock -n "$evidence/session.lock" true; then
    touch "$evidence/session.stop"
    echo "STOP requested. Leave the demo window open until cleanup finishes."
else
    bash artifacts/w2_67_22/request_stop.sh
fi
