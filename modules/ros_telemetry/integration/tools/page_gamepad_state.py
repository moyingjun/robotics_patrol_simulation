#!/usr/bin/env python3
"""Read-only: current page focus, gamepad visibility and teleop panel state."""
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
    out = cdp.evaluate(r"""(() => {
      const pads = Array.from(navigator.getGamepads?.() || []).filter(Boolean).map(p => ({
        id:p.id, index:p.index, mapping:p.mapping, connected:p.connected,
        axes:Array.from(p.axes || []), pressed:Array.from(p.buttons || [])
          .map((b,i) => b.pressed ? i : -1).filter(i => i >= 0),
      }));
      return {
        focus: document.hasFocus(), hidden: document.hidden,
        visibility: document.visibilityState,
        connection: document.getElementById('connection')?.textContent,
        badge: document.getElementById('teleop-badge')?.textContent,
        summary: document.querySelector('.c5-gamepad__summary')?.textContent,
        message: document.querySelector('.c5-gamepad__message')?.textContent,
        pads,
        teleopCalls: performance.getEntriesByType('resource')
          .filter(e => e.name.includes('/api/w2/teleop')).length,
      };
    })()""")
    print(json.dumps(out, ensure_ascii=False, indent=1))
finally:
    cdp.close()
