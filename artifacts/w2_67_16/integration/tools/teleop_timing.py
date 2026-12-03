#!/usr/bin/env python3
"""Read the page's own /api/w2/teleop round-trip timings (read-only)."""
from __future__ import annotations

import json
import sys
import urllib.request

from cdp_client import CDP

port = int(sys.argv[1]) if len(sys.argv) > 1 else 59183
base = f"http://127.0.0.1:{port}"
page = next(p for p in json.load(urllib.request.urlopen(base + "/json/list", timeout=5))
            if p.get("type") == "page" and "127.0.0.1:8887" in (p.get("url") or ""))
cdp = CDP(page["webSocketDebuggerUrl"])
try:
    rows = cdp.evaluate(
        "performance.getEntriesByType('resource')"
        ".filter(e => e.name.includes('/api/w2/teleop')).slice(-30)"
        ".map(e => ({ms:Math.round(e.duration), start:Math.round(e.startTime),"
        " size:e.transferSize}))")
    print(json.dumps(rows, ensure_ascii=False, indent=1))
finally:
    cdp.close()
