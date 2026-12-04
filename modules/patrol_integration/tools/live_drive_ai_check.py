#!/usr/bin/env python3
"""Drive TELEOP (WASD) and a mixed AI task on the real W2.67-17-B page.

Uses the product's own tabs, map clicks and buttons through CDP.  The Chrome
window is visible so the page can report real focus; focus is never spoofed.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("C6_CHROME_HEADLESS", "1")
HERE = Path(__file__).resolve().parent
B = HERE.parent
sys.path.insert(0, str(B.parent / "ros_telemetry" / "integration" / "tools"))
from cdp_client import CDP, Chrome  # noqa: E402

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8911/")
    parser.add_argument("--out", required=True)
    parser.add_argument("--screenshot", required=True)
    args = parser.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    result = {"schema": "w26717b.drive_ai.v1", "url": args.url, "steps": []}

    def save():
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    def step(name, **fields):
        result["steps"].append({"step": name, **fields})
        save()

    chrome = Chrome(CHROME, window_size=(1440, 1000))
    try:
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.navigate(args.url)
        fetch = lambda path: cdp.evaluate(
            "fetch(%r, {cache:'no-store'}).then(r => r.json())" % path, await_promise=True, timeout=10)
        status = lambda: fetch("/api/w2/status")

        def wait(predicate, timeout, label):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    value = predicate()
                    if value:
                        return value
                except Exception:
                    pass
                time.sleep(0.25)
            raise TimeoutError(label)

        initial = wait(lambda: (lambda s: s if s.get("source") == "LIVE" else None)(status()), 30, "LIVE status")
        result["run_id"] = initial["run_id"]
        step("loaded", mode=initial["mode"]["current"])

        focused = cdp.evaluate("document.hasFocus()")
        if not focused:
            cdp.evaluate("window.focus(); void 0")
            time.sleep(0.8)
            focused = cdp.evaluate("document.hasFocus()")
        result["has_focus"] = focused

        def switch(mode):
            if status()["mode"]["current"] != mode:
                selector = '.mode-tab[data-mode="%s"]' % mode
                cdp.evaluate("document.querySelector(%s).click()" % json.dumps(selector))
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    if cdp.evaluate("Boolean(document.querySelector('#switch-dialog[open]'))"):
                        break
                    time.sleep(0.3)
                    if not cdp.evaluate("Boolean(document.querySelector('#switch-dialog[open]'))"):
                        cdp.evaluate("document.querySelector(%s)?.click()" % json.dumps(selector))
                else:
                    raise RuntimeError("switch dialog did not open: " + json.dumps({
                        "mode": status()["mode"],
                        "toast": cdp.evaluate("document.getElementById('toast')?.textContent || ''"),
                        "nav": status()["manual_nav"]["phase"]}, ensure_ascii=False))
                cdp.evaluate("document.getElementById('switch-confirm').click()")
            return wait(lambda: (lambda s: s if (s["mode"]["current"] == mode and not s["mode"]["switch"]["busy"]) else None)(status()), 45, mode + " mode")

        switch("TELEOP")
        step("mode_teleop")

        drive = {"sent": False, "max_linear": 0.0, "owner_seen": False}
        if not focused:
            drive["blocked"] = "document.hasFocus() is false; no key was sent"
        else:
            for kind, code, key, vk in (("keyDown", "KeyW", "w", 87), ("keyDown", "KeyA", "a", 65)):
                cdp.send("Input.dispatchKeyEvent", {"type": kind, "code": code, "key": key,
                                                    "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk})
            drive["sent"] = True
            end = time.monotonic() + 0.75
            try:
                while time.monotonic() < end:
                    s = status()
                    drive["max_linear"] = max(drive["max_linear"], abs(float(s["robot"]["velocity"]["linear"])))
                    drive["owner_seen"] |= bool(s["robot"]["owner"])
                    time.sleep(0.1)
            finally:
                for code, key, vk in (("KeyW", "w", 87), ("KeyA", "a", 65)):
                    cdp.send("Input.dispatchKeyEvent", {"type": "keyUp", "code": code, "key": key,
                                                        "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk})
            released = wait(lambda: (lambda s: s if (
                float(s["robot"]["velocity"]["linear"]) == 0.0
                and float(s["robot"]["velocity"]["angular"]) == 0.0
                and s["robot"]["owner"] is None) else None)(status()), 12, "released")
            drive["released"] = {"velocity": released["robot"]["velocity"], "owner": released["robot"]["owner"]}
        step("wasd", **drive)

        switch("AI")
        step("mode_ai")

        def click_selector(selector):
            rect = cdp.evaluate(
                "(() => { const el = document.querySelector(%s); if (!el) return null;"
                " const r = el.getBoundingClientRect();"
                " return r.width ? {x: r.left + r.width / 2, y: r.top + r.height / 2} : null; })()"
                % json.dumps(selector))
            if not rect:
                raise RuntimeError("missing or hidden " + selector)
            cdp.send("Input.dispatchMouseEvent", {"type": "mousePressed", "x": rect["x"], "y": rect["y"],
                                                  "button": "left", "buttons": 1, "clickCount": 1})
            cdp.send("Input.dispatchMouseEvent", {"type": "mouseReleased", "x": rect["x"], "y": rect["y"],
                                                  "button": "left", "buttons": 0, "clickCount": 1})
            time.sleep(0.4)

        click_selector('[data-station-id="view:obs_A1"]')
        goals = wait(lambda: cdp.evaluate("document.querySelectorAll('#ai-goals .goal-row').length"), 8, "station goal")
        step("ai_add_station", goals=goals)

        context = fetch("/api/w2/context")
        m = context["map"]
        target = {"x_mm": 600, "y_mm": 0}
        fx = (target["x_mm"] - m["origin_x_mm"]) / (m["width"] * m["resolution_mm"])
        fy = 1 - (target["y_mm"] - m["origin_y_mm"]) / (m["height"] * m["resolution_mm"])
        rect = cdp.evaluate(
            "(() => { const r = document.getElementById('map-overlay').getBoundingClientRect();"
            " return {left:r.left, top:r.top, width:r.width, height:r.height}; })()")
        x, y = rect["left"] + fx * rect["width"], rect["top"] + fy * rect["height"]
        cdp.send("Input.dispatchMouseEvent", {"type": "mousePressed", "x": x, "y": y,
                                              "button": "left", "buttons": 1, "clickCount": 1})
        cdp.send("Input.dispatchMouseEvent", {"type": "mouseReleased", "x": x, "y": y,
                                              "button": "left", "buttons": 0, "clickCount": 1})
        goals = wait(lambda: cdp.evaluate("document.querySelectorAll('#ai-goals .goal-row').length"), 8, "point goal")
        step("ai_add_point", goals=goals, point=target)

        click_selector('[data-slot-id="A1-L1-C1"]')
        goals = wait(lambda: cdp.evaluate("document.querySelectorAll('#ai-goals .goal-row').length"), 8, "slot goal")
        step("ai_add_slot", goals=goals)

        cdp.evaluate("document.getElementById('ai-preview').click()")
        wait(lambda: cdp.evaluate("!document.getElementById('ai-start').disabled"), 90, "AI preview ready")
        legs = cdp.evaluate("document.getElementById('ai-legs').innerText")
        step("ai_preview", legs=legs[:800])

        cdp.evaluate("document.getElementById('ai-start').click()")
        running = wait(lambda: (lambda s: s if s["ai"]["phase"] in ("RUNNING", "COMPLETED") else None)(status()),
                       40, "AI running")
        step("ai_started", phase=running["ai"]["phase"])

        final = wait(lambda: (lambda s: s if s["ai"]["phase"] in ("COMPLETED", "FAILED", "CANCELED") else None)(status()),
                     480, "AI terminal")
        inventory = final.get("inventory") or {}
        rows = inventory.get("slots") or []
        step("ai_finished", phase=final["ai"]["phase"], error=final["ai"].get("error"),
             inventory_source=inventory.get("source"),
             observed=[row.get("slot_id") for row in rows
                       if row.get("observation_source") not in (None, "NOT_OBSERVED")],
             occupied=sum(1 for row in rows if row.get("state") == "OCCUPIED"),
             empty=sum(1 for row in rows if row.get("state") == "EMPTY"),
             unknown=sum(1 for row in rows if row.get("state") in (None, "UNKNOWN")))

        shot = Path(args.screenshot)
        shot.parent.mkdir(parents=True, exist_ok=True)
        cdp.screenshot(shot, full_page=False)
        result["screenshot"] = str(shot)
        result["limits"] = [
            "GT is NOT_SCORED; the AI run proves the capture/route path, not profile accuracy.",
            "UNKNOWN and NOT_DETECTED are not counted as recognised.",
        ]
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
