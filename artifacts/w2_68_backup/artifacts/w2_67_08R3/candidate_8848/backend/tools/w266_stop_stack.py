#!/usr/bin/env python3
"""Verify Nav2 cancellation and Gazebo stop, then reuse token-scoped teardown."""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from ros_stop_all import verify_navigation_stop
from w266_stop_control import (
    stop_outcome, utc_now, write_record,
)


class StopError(Exception):
    pass




def staged_teardown(launcher, token, keep_gateway):
    record = launcher.staged_stop(token)
    left = launcher.owned_pids(token, launcher.proc_table())
    residual = launcher.preflight_count()
    port_free = not launcher.port_in_use(8848)
    return {
        "ok": not left and residual == 0 and (port_free or keep_gateway),
        "stages": record.attempts,
        "remaining_token_pids": left,
        "post_teardown_procs_excluding_status_gateway": residual,
        "post_teardown_procs": None if keep_gateway else residual,
        "port_8848_free": port_free,
        "status_gateway_retained": keep_gateway,
        "semaphores_deleted": False,
        "duration_s": round(record.duration_s, 4),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--cancel-goal", action="store_true")
    parser.add_argument("--cancel-timeout", type=float, default=20.0)
    parser.add_argument("--no-teardown", action="store_true")
    parser.add_argument("--keep-gateway", action="store_true")
    args = parser.parse_args(argv)
    if not 0 < args.cancel_timeout <= 20:
        parser.error("--cancel-timeout must be in (0, 20]")
    if args.keep_gateway and (not args.cancel_goal or args.no_teardown):
        parser.error("--keep-gateway requires a verified operator stop with teardown")

    import w266_online_launcher as launcher

    run_dir = Path(args.run_dir).resolve()
    try:
        meta = json.loads((run_dir / "run_meta.json").read_text(encoding="utf-8"))
        token = meta["run_token"]
        if not isinstance(token, str) or not token or meta["run_id"] != run_dir.name:
            raise ValueError("run metadata does not identify this run")
        if args.cancel_goal and meta.get("state") != "READY":
            raise ValueError("verified STOP requires the currently READY online run")
        if args.keep_gateway:
            parent = next((p for p in launcher.proc_table() if p.pid == os.getppid()), None)
            if (parent is None or "w266_map_gateway.py" not in parent.cmdline
                    or f"W266_RUN_TOKEN={token}".encode() not in parent.environ.split(b"\0")):
                raise ValueError("retained parent is not the run's map gateway")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}))
        return 2

    navigation = {}
    if args.cancel_goal:
        try:
            logs = run_dir / "logs"
            logs.mkdir(exist_ok=True)
            with (logs / "stop_trace.jsonl").open("a", encoding="utf-8", buffering=1) as log:
                def emit(event, **fields):
                    row = {"utc": utc_now(), "monotonic": time.monotonic(),
                           "event": event, **fields}
                    log.write(json.dumps(row, allow_nan=False) + "\n")

                if not launcher.owned_pids(token, launcher.proc_table()):
                    raise StopError("run_has_no_owned_simulation_processes")
                navigation = verify_navigation_stop(args.cancel_timeout, emit, run_dir)
                emit("navigation_stop", **navigation)
        except Exception as exc:
            navigation = {"ok": False, "error": str(exc)}

    teardown = {}
    if not args.no_teardown:
        try:
            teardown = staged_teardown(launcher, token, args.keep_gateway)
        except Exception as exc:
            teardown = {"ok": False, "error": f"teardown_failed: {exc}"}

    ok, reason = stop_outcome(navigation, teardown)
    payload = {
        "schema": "w266-teardown/2", "run_id": meta["run_id"],
        "ended_at": utc_now(), "ok": ok, "reason": reason,
        "cancel": navigation or None, "teardown": teardown or None,
    }
    name = "stop_verification.json" if args.cancel_goal else "teardown.json"
    write_record(run_dir / name, payload)
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    if not args.cancel_goal:
        return 0 if teardown.get("ok") is True else 8
    return 0 if ok else 8


if __name__ == "__main__":
    sys.exit(main())

