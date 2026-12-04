#!/usr/bin/env python3
"""Runtime gate for the W2.66 map/operator gateway.

Polls the gateway's real HTTP API until ``/api/map/meta`` reports a map that
was rendered from the live ``OccupancyGrid``.  This is a gate, not a second
source of truth: it only accepts metadata whose ``source`` is
``nav_msgs/OccupancyGrid`` and whose PNG role is ``display_only``.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def fetch_json(url: str, timeout_s: float = 2.0) -> dict[str, Any]:
    with urllib.request.urlopen(url, timeout=timeout_s) as response:
        payload = json.loads(response.read().decode("utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("response is not a JSON object")
    return payload


def wait_for_gateway(
    base_url: str,
    timeout_s: float,
    poll_s: float = 1.0,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    deadline = time.monotonic() + max(1.0, timeout_s)
    attempts: list[dict[str, Any]] = []
    last_error = ""
    while time.monotonic() < deadline:
        attempt: dict[str, Any] = {"at_utc": utc_now()}
        try:
            health = fetch_json(f"{base_url}/api/health")
            attempt["health"] = health
            meta = fetch_json(f"{base_url}/api/map/meta")
            attempt["meta"] = meta
            problems: list[str] = []
            if not health.get("ok"):
                problems.append("health not ok")
            if not health.get("map_ready"):
                problems.append("map not ready")
            for key in ("width", "height", "resolution", "origin", "frame_id", "map_id", "stamp"):
                if key not in meta:
                    problems.append(f"missing {key}")
            if meta.get("source") != "nav_msgs/OccupancyGrid":
                problems.append(f"source={meta.get('source')!r}")
            if meta.get("navigation_truth") != "nav_msgs/OccupancyGrid":
                problems.append(f"navigation_truth={meta.get('navigation_truth')!r}")
            if meta.get("png_role") != "display_only":
                problems.append(f"png_role={meta.get('png_role')!r}")
            if not isinstance(meta.get("width"), int) or meta.get("width", 0) <= 0:
                problems.append("invalid width")
            if not isinstance(meta.get("height"), int) or meta.get("height", 0) <= 0:
                problems.append("invalid height")
            if not isinstance(meta.get("resolution"), (int, float)) or meta.get("resolution", 0) <= 0:
                problems.append("invalid resolution")
            if not isinstance(meta.get("origin"), list) or len(meta.get("origin", [])) != 3:
                problems.append("invalid origin")
            if meta.get("frame_id") != "map":
                problems.append(f"frame_id={meta.get('frame_id')!r}")
            attempt["problems"] = problems
            attempts.append(attempt)
            if not problems:
                return meta, attempts
            last_error = "; ".join(problems)
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as exc:
            last_error = str(exc)
            attempt["error"] = last_error
            attempts.append(attempt)
        time.sleep(max(0.05, poll_s))
    raise TimeoutError(f"gateway did not become ready: {last_error}")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8848)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--out", default=None)
    args = parser.parse_args(argv)
    base_url = f"http://{args.host}:{int(args.port)}"
    started = utc_now()
    payload: dict[str, Any] = {
        "schema": "w266-gateway-check/1",
        "started_at": started,
        "base_url": base_url,
        "ok": False,
    }
    try:
        meta, attempts = wait_for_gateway(base_url, args.timeout)
        payload.update(
            {
                "ok": True,
                "ended_at": utc_now(),
                "meta": meta,
                "attempts": attempts,
                "map_id": meta.get("map_id"),
                "width": meta.get("width"),
                "height": meta.get("height"),
                "resolution": meta.get("resolution"),
            }
        )
        rc = 0
    except Exception as exc:
        payload.update(
            {
                "ok": False,
                "ended_at": utc_now(),
                "error": str(exc),
            }
        )
        rc = 8
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if args.out:
        target = Path(args.out)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    print(text, end="")
    return rc


if __name__ == "__main__":
    sys.exit(main())
