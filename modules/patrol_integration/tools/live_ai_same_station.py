#!/usr/bin/env python3
"""One AI task with a station goal and a rack inspection at the same station."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("C6_CHROME_HEADLESS", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "ros_telemetry" / "integration" / "tools"))
from cdp_client import CDP, Chrome  # noqa: E402

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8911/")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    result = {"schema": "w26717b.ai_same_station.v1", "steps": []}

    def save():
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    chrome = Chrome(CHROME, window_size=(1440, 1000))
    try:
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.navigate(args.url)
        fetch = lambda p: cdp.evaluate("fetch(%r,{cache:'no-store'}).then(r=>r.json())" % p,
                                       await_promise=True, timeout=15)
        status = lambda: fetch("/api/w2/status")

        def wait(pred, timeout, label):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    value = pred()
                    if value:
                        return value
                except Exception:
                    pass
                time.sleep(0.25)
            raise TimeoutError(label)

        initial = wait(lambda: (lambda s: s if s.get("source") == "LIVE" else None)(status()), 30, "LIVE")
        result["run_id"] = initial["run_id"]

        if status()["mode"]["current"] != "AI":
            cdp.evaluate("document.querySelector('.mode-tab[data-mode=\"AI\"]').click()")
            wait(lambda: cdp.evaluate("Boolean(document.querySelector('#switch-dialog[open]'))"), 8, "dialog")
            cdp.evaluate("document.getElementById('switch-confirm').click()")
        wait(lambda: (lambda s: s if s["mode"]["current"] == "AI" and not s["mode"]["switch"]["busy"] else None)(
            status()), 45, "AI mode")

        cdp.evaluate("document.getElementById('ai-clear').click()")
        time.sleep(0.4)
        rect = cdp.evaluate(
            "(() => { const e=document.querySelector('[data-station-id=\"view:obs_A1\"]');"
            " const r=e.getBoundingClientRect(); return {x:r.left+r.width/2,y:r.top+r.height/2}; })()")
        cdp.send("Input.dispatchMouseEvent", {"type": "mouseMoved", "x": rect["x"], "y": rect["y"]})
        cdp.send("Input.dispatchMouseEvent", {"type": "mousePressed", "x": rect["x"], "y": rect["y"],
                                              "button": "left", "buttons": 1, "clickCount": 1})
        cdp.send("Input.dispatchMouseEvent", {"type": "mouseReleased", "x": rect["x"], "y": rect["y"],
                                              "button": "left", "buttons": 0, "clickCount": 1})
        time.sleep(0.8)
        added = cdp.evaluate(
            "(() => { const b=document.querySelector('#inventory-racks .rack-group .btn-small');"
            " if (!b) return false; b.click(); return true; })()")
        if not added:
            raise RuntimeError("rack draft button unavailable")
        goals = wait(lambda: cdp.evaluate("document.querySelectorAll('#ai-goals .goal-row').length"), 10, "two goals")
        result["steps"].append({"step": "draft", "goals": goals,
                                "text": cdp.evaluate("document.getElementById('ai-goals').innerText")[:200]})

        cdp.evaluate("document.getElementById('ai-preview').click()")
        wait(lambda: cdp.evaluate("!document.getElementById('ai-start').disabled"), 90, "preview")
        result["steps"].append({"step": "preview", "legs": cdp.evaluate("document.getElementById('ai-legs').innerText")[:600]})
        cdp.evaluate("document.getElementById('ai-start').click()")
        running = wait(lambda: (lambda s: s if s["ai"]["phase"] in ("RUNNING", "COMPLETED") else None)(status()),
                       40, "running")
        final = wait(lambda: (lambda s: s if s["ai"]["phase"] in ("COMPLETED", "FAILED", "CANCELED") else None)(
            status()), 480, "terminal")
        legs = final["ai"].get("legs") or []
        captures = [{
            "goal": leg.get("goal"),
            "ok": leg.get("ok"),
            "station": (leg.get("observation") or {}).get("window", {}).get("station"),
            "frames": (leg.get("observation") or {}).get("window", {}).get("frames"),
            "raw_saved": (leg.get("observation") or {}).get("window", {}).get("raw_saved"),
        } for leg in legs]
        result["steps"].append({"step": "finished", "phase": final["ai"]["phase"],
                                "error": final["ai"].get("error"), "captures": captures})
        save()
        cdp.close()
    except Exception as error:
        result["failed_step"] = f"{type(error).__name__}: {error}"
        save()
        raise
    finally:
        chrome.close()
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
