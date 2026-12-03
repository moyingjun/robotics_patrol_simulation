#!/usr/bin/env python3
"""Probe the live page's own fetch path (read-only)."""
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
    out = {
        "statusFetch": cdp.evaluate(
            "fetch('/api/w2/status',{cache:'no-store'}).then(async r => "
            "({ok:r.ok, status:r.status, run:(await r.json()).run_id}))"
            ".catch(e => ({error:String(e)}))", await_promise=True),
        "resource": cdp.evaluate(
            "performance.getEntriesByType('resource')"
            ".filter(e => e.name.includes('/api/w2/status')).slice(-5)"
            ".map(e => ({ms:Math.round(e.duration), size:e.transferSize}))"),
        "conn": cdp.evaluate("({text:document.getElementById('connection').textContent,"
                             "hidden:document.hidden, focus:document.hasFocus()})"),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
finally:
    cdp.close()
