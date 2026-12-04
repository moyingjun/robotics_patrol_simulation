#!/usr/bin/env python3
"""Diagnostic only: record the page's real teleop calls and gamepad samples.

Wraps window.fetch in the live page (no input is injected) so a later
``read_page_trace.py`` can show whether claim/frame requests were actually
sent and what the browser saw from the physical pad.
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
(() => {
  if (window.__c6TraceInstalled) return {installed: true, already: true};
  window.__c6TraceInstalled = true;
  window.__c6Calls = [];
  window.__c6Samples = [];
  const original = window.fetch.bind(window);
  window.fetch = async (...args) => {
    const url = String(args[0]?.url || args[0]);
    if (!url.includes('/api/w2/teleop')) return original(...args);
    const started = performance.now();
    const body = args[1]?.body ? String(args[1].body) : null;
    let status = null, answer = null, error = null;
    try {
      const response = await original(...args);
      status = response.status;
      answer = await response.clone().json().catch(() => null);
      return response;
    } catch (failure) {
      error = String(failure);
      throw failure;
    } finally {
      window.__c6Calls.push({at: Math.round(started), ms: Math.round(performance.now() - started),
        body, status, answer, error});
      if (window.__c6Calls.length > 4000) window.__c6Calls.splice(0, 2000);
    }
  };
  setInterval(() => {
    let pad = null;
    try {
      pad = Array.from(navigator.getGamepads?.() || []).filter(Boolean)[0] || null;
    } catch {}
    window.__c6Samples.push({
      at: Math.round(performance.now()), focus: document.hasFocus(), hidden: document.hidden,
      pad: pad ? {id: pad.id, mapping: pad.mapping, axes: Array.from(pad.axes || []),
        pressed: Array.from(pad.buttons || []).map((b, i) => b.pressed ? i : -1).filter(i => i >= 0)} : null,
      summary: document.querySelector('.c5-gamepad__summary')?.textContent,
      message: document.querySelector('.c5-gamepad__message')?.textContent,
    });
    if (window.__c6Samples.length > 4000) window.__c6Samples.splice(0, 2000);
  }, 100);
  return {installed: true};
})()
"""
try:
    print(json.dumps(cdp.evaluate(JS), ensure_ascii=False))
finally:
    cdp.close()
