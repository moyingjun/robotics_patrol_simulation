#!/usr/bin/env python3
"""Read-only TF first-solve watcher for W2.66-A4 O-07.

Started *before* the launcher so the first ``map -> base_footprint``
resolution can be timed precisely instead of bounded by a later gate.  It
subscribes to ``/tf`` and ``/tf_static`` only, publishes nothing, never sends a
goal and never touches the stack.

It polls ``Buffer.can_transform("base_footprint", "map")`` every 100 ms and
writes one JSON object per event/line to ``--out`` plus a summary JSON:

* ``watch_started``  wall-clock epoch when the watcher came up
* ``slam_seen``      first time a node basename ``slam_toolbox`` was in the graph
* ``first_solve``    first successful map->base_footprint lookup
* ``summary``        offsets between them (``first_solve_from_watch_s``,
                     ``first_solve_from_slam_seen_s``)

Exit codes: 0 solved, 4 not solved before ``--duration``.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True)
    parser.add_argument("--duration", type=float, default=900.0)
    parser.add_argument("--stop-file", default=None)
    args = parser.parse_args(argv)

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
    except Exception as exc:
        print(json.dumps({"ok": False, "error": f"ROS import failed: {exc}"}))
        return 2

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    handle = out.open("w", encoding="utf-8")

    def emit(kind: str, **fields: Any) -> None:
        row = {"kind": kind, "utc": utc_now(), "t_epoch": time.time(), **fields}
        handle.write(json.dumps(row, ensure_ascii=False) + "\n")
        handle.flush()

    rclpy.init()
    node = Node("w266_a4_tf_watch")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    TransformListener(buffer, node)
    started_epoch = time.time()
    emit("watch_started", pid=__import__("os").getpid())

    slam_seen_epoch: float | None = None
    solve_epoch: float | None = None
    deadline = time.monotonic() + float(args.duration)
    stop_file = Path(args.stop_file) if args.stop_file else None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if stop_file is not None and stop_file.exists():
                emit("stop_file")
                break
            if slam_seen_epoch is None:
                names = node.get_node_names_and_namespaces()
                if any((name or "").rstrip("/").endswith("slam_toolbox") for name, _ in names) or any(
                    name == "slam_toolbox" for name, _ in names
                ):
                    slam_seen_epoch = time.time()
                    emit("slam_seen")
            try:
                ok = bool(buffer.can_transform("base_footprint", "map", Time()))
            except Exception:
                ok = False
            if ok and solve_epoch is None:
                solve_epoch = time.time()
                emit("first_solve")
                break
    finally:
        solved = solve_epoch is not None
        summary = {
            "schema": "w266-a4-tf-watch/1",
            "ok": solved,
            "started_utc": datetime.fromtimestamp(started_epoch, timezone.utc).isoformat(),
            "slam_seen_epoch": slam_seen_epoch,
            "first_solve_epoch": solve_epoch,
            "first_solve_from_watch_s": (
                round(solve_epoch - started_epoch, 3) if solved else None
            ),
            "first_solve_from_slam_seen_s": (
                round(solve_epoch - slam_seen_epoch, 3)
                if solved and slam_seen_epoch is not None
                else None
            ),
            "slam_seen_from_watch_s": (
                round(slam_seen_epoch - started_epoch, 3)
                if slam_seen_epoch is not None
                else None
            ),
        }
        emit("summary", **summary)
        handle.close()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
        out.with_suffix(".summary.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if solved else 4


if __name__ == "__main__":
    sys.exit(main())
