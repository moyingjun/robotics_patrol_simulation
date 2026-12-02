#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if [ ! -f evidence/launcher.lock ] || flock -n evidence/launcher.lock true; then
    echo "No demo launcher is running."
    exit 0
fi
python3 -B - <<'PY'
import json
from pathlib import Path
import re
from time import sleep

evidence = Path("evidence").resolve()
for _ in range(10):
    try:
        record = json.loads((evidence / "current_run.json").read_text(encoding="utf-8"))
    except (FileNotFoundError, ValueError):
        record = {}
    state = record.get("state")
    if state == "STOPPING":
        print("The demo is already stopping.")
        break
    run_id = record.get("run_id") or ""
    if state in {"STARTING", "ACTIVE"} and re.fullmatch(r"w26717b_\d{8}T\d{6}_[0-9a-f]{8}", run_id):
        flag = evidence / f"stop.{run_id}"
        if record.get("stop_flag") != str(flag):
            raise SystemExit("Stop request refused: run identity does not match.")
        flag.touch()
        print("Stop requested. Wait for STOPPED in the demo window.")
        break
    sleep(0.1)
else:
    raise SystemExit("The launcher has not published a stop target. Retry in a moment.")
PY
