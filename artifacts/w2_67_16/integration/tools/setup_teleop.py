#!/usr/bin/env python3
"""Reload the live page and switch the stack into TELEOP through its own UI."""
from __future__ import annotations

import json
import sys
import time
import urllib.request

from cdp_client import CDP

port = int(sys.argv[1]) if len(sys.argv) > 1 else 59183
base = f"http://127.0.0.1:{port}"
page = next(p for p in json.load(urllib.request.urlopen(base + "/json/list", timeout=5))
            if p.get("type") == "page" and "127.0.0.1:8887" in (p.get("url") or ""))
cdp = CDP(page["webSocketDebuggerUrl"])


def status():
    return json.load(urllib.request.urlopen("http://127.0.0.1:8887/api/w2/status", timeout=5))


try:
    cdp.send("Page.enable")
    cdp.reload(timeout=60)
    time.sleep(3)
    mode = status()["mode"]["current"]
    if mode != "TELEOP":
        cdp.evaluate("document.querySelector('.mode-tab[data-mode=\"TELEOP\"]').click()")
        time.sleep(0.5)
        cdp.evaluate("document.querySelector('#switch-confirm').click()")
    deadline = time.time() + 60
    last = None
    while time.time() < deadline:
        last = status()
        switch = last["mode"]["switch"]
        if last["mode"]["current"] == "TELEOP" and not switch.get("busy") and switch.get("phase") == "READY":
            break
        time.sleep(1)
    print(json.dumps({
        "mode": last["mode"]["current"], "phase": last["mode"]["switch"].get("phase"),
        "busy": last["mode"]["switch"].get("busy"), "stop": last["system"]["stop_latched"],
        "arbiter": last["system"]["arbiter_ready"], "sessions": list(last["teleop"]["sessions"]),
        "page": cdp.evaluate("({url:location.href, focus:document.hasFocus(), hidden:document.hidden,"
                             " conn:document.getElementById('connection').textContent})"),
    }, ensure_ascii=False, indent=1))
finally:
    cdp.close()
