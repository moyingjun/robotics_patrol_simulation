#!/usr/bin/env python3
"""Short, recoverable process pause for A4 supervisor checks.

Only processes carrying this run's ``W266_RUN_TOKEN`` are selected:
``slam`` picks SLAM Toolbox, ``gazebo`` the gz server, ``bridge`` the
ros_gz bridge that supplies odometry/TF.  ``SIGSTOP`` pauses, ``SIGCONT``
resumes.  No process is killed, no process-name-wide command is used and no
FastDDS semaphore is touched.  This is the F-02/F-03 test method, not a
production control path.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Sequence


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def token_procs(token: str) -> list[dict[str, object]]:
    needle = f"W266_RUN_TOKEN={token}".encode()
    rows: list[dict[str, object]] = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            env = (proc / "environ").read_bytes().split(b"\0")
            if needle not in env:
                continue
            cmdline = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                "utf-8", "replace"
            )
        except OSError:
            continue
        rows.append({"pid": int(proc.name), "cmdline": cmdline})
    return rows


def slam_procs(rows: list[dict[str, object]]) -> list[int]:
    return [
        int(row["pid"])
        for row in rows
        if "slam_toolbox" in str(row["cmdline"])
        or "online_async_launch" in str(row["cmdline"])
    ]


def gazebo_procs(rows: list[dict[str, object]]) -> list[int]:
    return [int(row["pid"]) for row in rows if "gz sim" in str(row["cmdline"])]


def bridge_procs(rows: list[dict[str, object]]) -> list[int]:
    """TF/odom source: the ros_gz bridge.  Pausing it removes odom->base_footprint."""
    return [
        int(row["pid"])
        for row in rows
        if "parameter_bridge" in str(row["cmdline"])
        or "ros_gz_bridge" in str(row["cmdline"])
    ]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--action", choices=("stop", "cont", "status"), required=True)
    parser.add_argument(
        "--target",
        choices=("slam", "gazebo", "bridge"),
        default="slam",
        help=(
            "slam: stop map+TF source; gazebo: freeze physics/clock (map ages, "
            "TF cache remains); bridge: stop the odom/TF bridge (TF lost, SLAM "
            "keeps publishing)"
        ),
    )
    args = parser.parse_args(argv)
    meta = json.loads((Path(args.run_dir) / "run_meta.json").read_text(encoding="utf-8"))
    token = str(meta.get("run_token", ""))
    if not token:
        print(json.dumps({"ok": False, "error": "no run_token"}))
        return 2
    rows = token_procs(token)
    if args.target == "gazebo":
        pids = gazebo_procs(rows)
    elif args.target == "bridge":
        pids = bridge_procs(rows)
    else:
        pids = slam_procs(rows)
    payload = {
        "schema": "w266-fault-inject/1",
        "action": args.action,
        "target": args.target,
        "run_id": meta.get("run_id"),
        "at_utc": utc_now(),
        "token_processes": len(rows),
        "target_pids": pids,
        "signal": None,
    }
    if args.action == "status":
        payload["ok"] = bool(pids)
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0 if pids else 4
    if not pids:
        payload["ok"] = False
        payload["error"] = f"no token-owned {args.target} process"
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 4
    sig = signal.SIGSTOP if args.action == "stop" else signal.SIGCONT
    payload["signal"] = int(sig)
    for pid in pids:
        try:
            os.kill(pid, sig)
        except OSError as exc:
            payload.setdefault("errors", []).append({"pid": pid, "error": str(exc)})
    time.sleep(0.2)
    payload["ok"] = "errors" not in payload
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0 if payload["ok"] else 4


if __name__ == "__main__":
    sys.exit(main())
