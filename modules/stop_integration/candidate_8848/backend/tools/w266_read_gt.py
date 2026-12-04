#!/usr/bin/env python3
"""Read the TurtleBot pose from Gazebo dynamic_pose/info (independent GT).

The Gazebo transport topic ``/world/default/dynamic_pose/info`` is not bridged
to ROS, so this sample is independent of SLAM, AMCL and ``/odom``.  The tool
takes one message, parses the turtlebot pose and writes JSON.  It never
publishes, never commands motion and never changes simulation state.

    python3 -B tools/w266_read_gt.py --out evidence/A4/gt_before.json
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Sequence

POSE_RE = re.compile(
    r'name: "turtlebot3_waffle"\s*'
    r"id: \d+\s*"
    r"position \{\s*"
    r"x: (?P<x>[-+0-9.eE]+)\s*"
    r"y: (?P<y>[-+0-9.eE]+)\s*"
    r"z: (?P<z>[-+0-9.eE]+)\s*"
    r"\}\s*"
    r"orientation \{\s*"
    r"x: (?P<qx>[-+0-9.eE]+)\s*"
    r"y: (?P<qy>[-+0-9.eE]+)\s*"
    r"z: (?P<qz>[-+0-9.eE]+)\s*"
    r"w: (?P<qw>[-+0-9.eE]+)\s*"
    r"\}",
    re.S,
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def parse_pose(text: str) -> dict[str, float] | None:
    match = POSE_RE.search(text)
    if not match:
        return None
    values = {key: float(value) for key, value in match.groupdict().items()}
    qx, qy, qz, qw = values["qx"], values["qy"], values["qz"], values["qw"]
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    values["yaw_rad"] = yaw
    return values


def read_gt(timeout_s: float) -> tuple[dict[str, float] | None, str]:
    try:
        result = subprocess.run(
            ["gz", "topic", "-e", "-t", "/world/default/dynamic_pose/info", "-n", "1"],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return None, f"gz topic failed: {exc}"
    pose = parse_pose(result.stdout or "")
    if pose is None:
        return None, (result.stderr or result.stdout or "no turtlebot pose")[-500:]
    return pose, ""


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=None)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--map-offset-x", type=float, default=2.6)
    parser.add_argument("--map-offset-y", type=float, default=0.0)
    args = parser.parse_args(argv)
    pose, error = read_gt(args.timeout)
    payload: dict[str, object] = {
        "schema": "w266-gt-pose/1",
        "source": "/world/default/dynamic_pose/info",
        "independent_of": ["slam_toolbox", "amcl", "nav_msgs/Odometry"],
        "at_utc": utc_now(),
        "ok": pose is not None,
    }
    if pose is not None:
        payload["world"] = {
            "x": pose["x"],
            "y": pose["y"],
            "z": pose["z"],
            "yaw_rad": pose["yaw_rad"],
        }
        payload["map_offset"] = {"x": args.map_offset_x, "y": args.map_offset_y}
        payload["map"] = {
            "x": pose["x"] + args.map_offset_x,
            "y": pose["y"] + args.map_offset_y,
            "yaw_rad": pose["yaw_rad"],
        }
    else:
        payload["error"] = error
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if args.out:
        target = Path(args.out)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if pose is not None else 4


if __name__ == "__main__":
    sys.exit(main())
