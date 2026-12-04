#!/usr/bin/env python3
"""Read the physical gamepad through the Chrome Gamepad API.

This probe never injects input.  It launches a normal Chrome window (headless
Chrome exposes no physical gamepads), displays exactly what the page's own
``navigator.getGamepads()`` returns, and records the raw axes/buttons over
time.  The operator may need to press a button once before Chrome exposes the
device; the probe waits and says so in its output.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.parse
from pathlib import Path

from cdp_client import CDP, Chrome
from page_c5 import CHROME

HTML = """<!doctype html><meta charset="utf-8">
<title>C6 physical gamepad identity</title>
<style>
body{font:16px/1.45 Consolas,monospace;background:#10151c;color:#e8eef5;margin:24px}
h1{font-size:20px;margin:0 0 12px}
#hint{color:#f2c14e;margin-bottom:16px}
pre{white-space:pre-wrap;background:#1a2230;padding:16px;border-radius:8px}
</style>
<h1>C6 physical gamepad — Chrome Gamepad API</h1>
<div id="hint">If the list below is empty, press any button on the gamepad once.</div>
<pre id="out">reading…</pre>
<script>
function snap(){
  const pads = Array.from(navigator.getGamepads ? navigator.getGamepads() : []);
  return pads.map(p => p ? {
    index:p.index, id:p.id, mapping:p.mapping, connected:p.connected,
    timestamp:p.timestamp,
    axes:Array.from(p.axes||[]),
    buttons:Array.from(p.buttons||[]).map((b,i)=>({i,pressed:!!b.pressed,touched:!!b.touched,value:b.value})),
  } : null);
}
function draw(){
  document.getElementById('out').textContent = JSON.stringify(snap(), null, 2);
  requestAnimationFrame(draw);
}
window.__snap = snap;
draw();
</script>
"""


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    os.environ["C6_CHROME_HEADLESS"] = "0"
    chrome = None
    cdp = None
    records = []
    result = {"ok": False, "error": None, "first": None, "records": 0,
              "source": "navigator.getGamepads() in a normal Windows Chrome window",
              "chrome": CHROME}
    try:
        chrome = Chrome(CHROME, window_size=(1100, 820))
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.send("Page.bringToFront")
        url = "data:text/html;charset=utf-8," + urllib.parse.quote(HTML, safe="")
        cdp.navigate(url, timeout=30)
        deadline = time.monotonic() + max(3.0, args.seconds)
        first = None
        last = None
        while time.monotonic() < deadline:
            state = cdp.evaluate("window.__snap ? window.__snap() : null") or []
            live = [p for p in state if p and p.get("connected")]
            if live:
                record = {"at": time.time(), "pads": live}
                encoded = json.dumps(live, sort_keys=True)
                if encoded != last:
                    records.append(record)
                    last = encoded
                if first is None:
                    first = live
                    break
            time.sleep(0.25)
        result["first"] = first
        result["records"] = len(records)
        (out / "gamepad_identity_raw.jsonl").write_text(
            "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in records),
            encoding="utf-8")
        if first:
            cdp.screenshot(out / "gamepad_identity.png", full_page=False)
            result["ok"] = True
        else:
            cdp.screenshot(out / "gamepad_identity_empty.png", full_page=False)
            result["error"] = "no connected gamepad exposed before timeout"
    except Exception as error:              # probe failure is evidence too
        result["error"] = f"{type(error).__name__}: {error}"
    finally:
        if cdp is not None:
            try:
                cdp.close()
            except Exception:
                pass
        if chrome is not None:
            chrome.close()
    (out / "gamepad_identity.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
