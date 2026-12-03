#!/usr/bin/env python3
"""Diagnostic only: measure the host teleop gamepad round-trip from the page.

This creates a zero-velocity browser_gamepad lease with client
``diag-latency``, sends a few zero frames and releases it.  It is not physical
gamepad evidence and must never be reported as such.
"""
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
JS = r"""
(async () => {
  const post = async (body) => {
    const t = performance.now();
    const r = await fetch('/api/w2/teleop', {method:'POST',
      headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
    const j = await r.json().catch(() => ({}));
    return {ms: Math.round(performance.now() - t), status: r.status, j};
  };
  const st = await fetch('/api/w2/status', {cache:'no-store'}).then(r => r.json());
  const runId = st.run_id;
  const claim = await post({run_id: runId, op:'claim', source:'browser_gamepad', client:'diag-latency'});
  const out = {mode: st.mode?.current, runId, claim};
  const sid = claim.j?.session;
  if (sid) {
    out.frames = [];
    for (let i = 0; i < 4; i++) {
      out.frames.push(await post({run_id: runId, op:'gamepad', session:sid, forward:0.0, left:0.0,
        buttons:[], low:false, connected:true, focused:true}));
      await new Promise(r => setTimeout(r, 50));
    }
    out.release = await post({run_id: runId, op:'release', session:sid, reason:'diag'});
  }
  return out;
})()
"""
try:
    print(json.dumps(cdp.evaluate(JS, await_promise=True), ensure_ascii=False, indent=1))
finally:
    cdp.close()
