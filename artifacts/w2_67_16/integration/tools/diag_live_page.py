#!/usr/bin/env python3
"""Read-only diagnostic of the live C6 page (no input injected)."""
from __future__ import annotations

import json
import sys
import urllib.request

from cdp_client import CDP

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 59183
BASE = f"http://127.0.0.1:{PORT}"

page = next(p for p in json.load(urllib.request.urlopen(BASE + "/json/list", timeout=5))
            if p.get("type") == "page" and "127.0.0.1:8887" in (p.get("url") or ""))
cdp = CDP(page["webSocketDebuggerUrl"])
try:
    cdp.send("Runtime.enable")
    out = cdp.evaluate(r"""(() => {
      const q = (s) => document.querySelector(s);
      const t = (s) => q(s)?.textContent || '';
      return {
        hidden: document.hidden, visibility: document.visibilityState,
        hasFocus: document.hasFocus(), online: navigator.onLine,
        connection: t('#connection'),
        badge: t('#teleop-badge'), note: t('#teleop-note'), noteHidden: q('#teleop-note')?.hidden,
        owner: t('#teleop-owner'), velocity: t('#teleop-velocity'),
        gpSummary: t('.c5-gamepad__summary'),
        gpDevices: Array.from(document.querySelectorAll('.c5-gamepad__device')).map(d => d.textContent),
        gpMessage: t('.c5-gamepad__message'), gpMessageHidden: q('.c5-gamepad__message')?.hidden,
        cameraSrc: q('#camera-image')?.getAttribute('src'), cameraHidden: q('#camera-image')?.hidden,
        cameraNatural: q('#camera-image')?.naturalWidth, cameraStamp: t('#camera-stamp'),
        cameraRate: t('#camera-empty'),
        logTop: t('#event-list')?.slice(0, 200),
        pads: Array.from(navigator.getGamepads?.() || []).filter(Boolean).map(p => ({
          id: p.id, axes: Array.from(p.axes), buttons: p.buttons.map(b => b.value),
        })),
      };
    })()""")
    out["raf"] = cdp.evaluate(
        "new Promise(res => { let n=0; const t0=performance.now();"
        " function f(){ n++; if (performance.now()-t0 < 600) requestAnimationFrame(f);"
        " else res({frames:n, elapsedMs: Math.round(performance.now()-t0)}); }"
        " requestAnimationFrame(f); })", await_promise=True)
    out["timer"] = cdp.evaluate(
        "new Promise(res => { const t0=performance.now();"
        " setTimeout(() => res({fired:true, elapsedMs: Math.round(performance.now()-t0)}), 250); })",
        await_promise=True)
    print(json.dumps(out, ensure_ascii=False, indent=2))
finally:
    cdp.close()
