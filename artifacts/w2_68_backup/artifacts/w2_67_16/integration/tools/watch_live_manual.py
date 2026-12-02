#!/usr/bin/env python3
"""Record real stack status and Gazebo ground truth while the operator drives.

Read-only observer: it never claims, publishes or touches the page.  Run it
inside WSL next to the live run directory.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
import urllib.request
from pathlib import Path

run_id = sys.argv[1]
live = Path(sys.argv[2])
out = Path(sys.argv[3])
seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 1200.0
interval = 0.1
status_url = "http://127.0.0.1:8887/api/w2/status"
gt_path = live / "gt.jsonl"
out.parent.mkdir(parents=True, exist_ok=True)


def yaw_of(q):
    x, y, z, w = q["x"], q["y"], q["z"], q["w"]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def last_gt():
    try:
        with gt_path.open("rb") as stream:
            stream.seek(0, os.SEEK_END)
            size = stream.tell()
            back = min(size, 4096)
            stream.seek(size - back)
            lines = stream.read().decode("utf-8", "replace").splitlines()
        for line in reversed(lines):
            if line.strip():
                row = json.loads(line)
                xyz = row["xyz"]
                return {"x": xyz["x"], "y": xyz["y"], "z": xyz["z"],
                        "yaw": yaw_of(row["q"]), "monotonic": row.get("monotonic")}
    except (OSError, ValueError, KeyError):
        return None
    return None


def status():
    with urllib.request.urlopen(status_url, timeout=2) as response:
        return json.load(response)


started = time.monotonic()
with out.open("w", encoding="utf-8") as sink:
    while time.monotonic() - started < seconds:
        t = time.monotonic() - started
        row = {"t": round(t, 3), "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
        try:
            state = status()
            teleop = state.get("teleop") or {}
            robot = state.get("robot") or {}
            row.update({
                "run_id": state.get("run_id"),
                "mode": (state.get("mode") or {}).get("current"),
                "phase": ((state.get("mode") or {}).get("switch") or {}).get("phase"),
                "stop": (state.get("system") or {}).get("stop_latched"),
                "arbiter": (state.get("system") or {}).get("arbiter_ready"),
                "pose": robot.get("pose"),
                "velocity": robot.get("velocity"),
                "owner": teleop.get("owner"),
                "lease_client": teleop.get("lease_client"),
                "sessions": teleop.get("sessions") or {},
                "usb": teleop.get("usb") or {},
                "camera": state.get("camera") or {},
            })
        except Exception as error:  # a transient status read must not end the record
            row["status_error"] = f"{type(error).__name__}: {error}"
        row["gt"] = last_gt()
        sink.write(json.dumps(row, ensure_ascii=False) + "\n")
        sink.flush()
        time.sleep(interval)
print(json.dumps({"out": str(out), "seconds": seconds, "run_id": run_id}))
