#!/usr/bin/env python3
"""Reload the live C6 page so edited static assets take effect (no input)."""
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
    cdp.send("Page.enable")
    cdp.reload(timeout=60)
    print(json.dumps({"ok": True, "url": page.get("url")}))
finally:
    cdp.close()
