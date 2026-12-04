#!/usr/bin/env python3
"""Drive the real W2.67-17-B page over CDP: TELEOP, WASD, map navigation, STOP.

Every action uses the product's own DOM controls.  No API shortcut, no state
spoofing, and no fabricated focus: when the page reports no focus the drive
step is reported BLOCKED instead of being forced.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
B = HERE.parent
sys.path.insert(0, str(B.parent / "ros_telemetry" / "integration" / "tools"))
from cdp_client import CDP, Chrome  # noqa: E402

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"


class Session:
    def __init__(self, cdp: CDP, url: str):
        self.cdp, self.url = cdp, url

    def status(self):
        return self.cdp.evaluate(
            "fetch('/api/w2/status', {cache:'no-store'}).then(r => r.json())", await_promise=True, timeout=8)

    def context(self):
        return self.cdp.evaluate(
            "fetch('/api/w2/context', {cache:'no-store'}).then(r => r.json())", await_promise=True, timeout=8)

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            try:
                value = predicate()
                if value:
                    return value
            except Exception as exc:  # page may be mid-navigation
                last = exc
            time.sleep(0.2)
            self.cdp.evaluate("void 0")
        raise TimeoutError(f"{label} not reached in {timeout}s; last={last}")

    def click(self, selector):
        ok = self.cdp.evaluate(
            "(() => { const el = document.querySelector(%r); if (!el) return false; el.click(); return true; })()"
            % selector)
        if not ok:
            raise RuntimeError(f"missing element {selector}")
        time.sleep(0.3)

    def key(self, kind, code, key, vk):
        self.cdp.send("Input.dispatchKeyEvent", {
            "type": kind, "code": code, "key": key, "windowsVirtualKeyCode": vk,
            "nativeVirtualKeyCode": vk})

    def overlay_point(self, x_mm, y_mm):
        return self.cdp.evaluate(
            "(() => { const el = document.getElementById('map-overlay');"
            " const r = el.getBoundingClientRect(); return {left:r.left, top:r.top, width:r.width, height:r.height}; })()")


def run(url: str, out: Path, screenshot: Path) -> dict:
    chrome = Chrome(CHROME, window_size=(1440, 1000))
    result: dict = {"schema": "w26717b.live_interaction.v1", "url": url, "steps": []}
    step = lambda name, **fields: result["steps"].append({"step": name, **fields})
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    try:
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.navigate(url)
        page = Session(cdp, url)
        initial = page.wait(lambda: (lambda s: s if s.get("source") == "LIVE" else None)(page.status()),
                            30, "LIVE status")
        result["run_id"] = initial["run_id"]
        result["source"] = initial["source"]
        step("loaded", mode=initial["mode"]["current"], stop_latched=initial["system"]["stop_latched"],
             restful=initial["system"]["restful"], owner=initial["robot"]["owner"])

        focused = cdp.evaluate("document.hasFocus()")
        if not focused:
            cdp.evaluate("window.focus(); void 0")
            time.sleep(0.4)
            focused = cdp.evaluate("document.hasFocus()")
        result["has_focus"] = focused

        # ---- switch to TELEOP through the tab and its confirmation dialog
        if initial["mode"]["current"] != "TELEOP":
            page.click('.mode-tab[data-mode="TELEOP"]')
            page.wait(lambda: cdp.evaluate("Boolean(document.querySelector('#switch-dialog[open]'))"),
                      5, "switch dialog")
            page.click("#switch-confirm")
        teleop = page.wait(lambda: (lambda s: s if s["mode"]["current"] == "TELEOP" else None)(page.status()),
                           40, "TELEOP mode")
        step("mode_switch", current=teleop["mode"]["current"], phase=teleop["mode"]["switch"]["phase"],
             restful=teleop["system"]["restful"])

        # ---- WASD: hold W+A briefly, then release; never leave keys down
        drive = {"sent": False, "max_linear": 0.0, "owner_seen": False, "released": None}
        if not result["has_focus"]:
            drive["blocked"] = "document.hasFocus() is false; no key was sent"
        else:
            page.key("keyDown", "KeyW", "w", 87)
            page.key("keyDown", "KeyA", "a", 65)
            drive["sent"] = True
            end = time.monotonic() + 0.75
            try:
                while time.monotonic() < end:
                    s = page.status()
                    linear = abs(float(s["robot"]["velocity"]["linear"]))
                    drive["max_linear"] = max(drive["max_linear"], linear)
                    drive["owner_seen"] |= bool(s["robot"]["owner"])
                    time.sleep(0.1)
            finally:
                page.key("keyUp", "KeyW", "w", 87)
                page.key("keyUp", "KeyA", "a", 65)
            released = page.wait(lambda: (lambda s: s if (
                float(s["robot"]["velocity"]["linear"]) == 0.0
                and float(s["robot"]["velocity"]["angular"]) == 0.0
                and s["system"]["restful"] and s["robot"]["owner"] is None) else None)(page.status()),
                12, "keys released and restful")
            drive["released"] = {"linear": released["robot"]["velocity"]["linear"],
                                 "owner": released["robot"]["owner"],
                                 "restful": released["system"]["restful"]}
        step("wasd", **drive)

        # ---- right-click navigation target computed from the live context
        context = page.context()
        map_info = context["map"]
        station = next((item for item in context.get("stations", [])
                        if item.get("id") == "view:obs_A1"), None)
        pose = (station or {}).get("pose") or {}
        if "x_mm" in pose and "y_mm" in pose:
            target = {"x_mm": pose["x_mm"], "y_mm": pose["y_mm"], "origin": "station obs_A1"}
        else:
            base = page.status()["robot"]["pose"]
            target = {"x_mm": base["x_mm"] + 500, "y_mm": base["y_mm"], "origin": "robot pose +0.5 m"}
        fx = (target["x_mm"] - map_info["origin_x_mm"]) / (map_info["width"] * map_info["resolution_mm"])
        fy = 1 - (target["y_mm"] - map_info["origin_y_mm"]) / (map_info["height"] * map_info["resolution_mm"])
        rect = page.overlay_point(target["x_mm"], target["y_mm"])
        x, y = rect["left"] + fx * rect["width"], rect["top"] + fy * rect["height"]
        cdp.send("Input.dispatchMouseEvent", {"type": "mousePressed", "x": x, "y": y,
                                              "button": "right", "buttons": 2, "clickCount": 1})
        cdp.send("Input.dispatchMouseEvent", {"type": "mouseReleased", "x": x, "y": y,
                                              "button": "right", "buttons": 0, "clickCount": 1})
        dock = page.wait(lambda: cdp.evaluate(
            "(() => { const d = document.getElementById('nav-dock');"
            " return d && !d.hidden ? d.innerText.slice(0, 200) : ''; })()"), 55, "navigation preview")
        step("map_right_click", target=target, click=[round(x, 1), round(y, 1)], dock=dock[:200])

        page.click("#nav-confirm")
        moving = page.wait(lambda: (lambda s: s if (
            abs(float(s["robot"]["velocity"]["linear"])) > 0.02
            or s["manual_nav"]["phase"] == "NAVIGATING") else None)(page.status()), 30, "navigation start")
        step("navigation_started", phase=moving["manual_nav"]["phase"],
             velocity=moving["robot"]["velocity"], target=moving["manual_nav"].get("target"))

        # ---- STOP while the goal is active
        time.sleep(2.0)
        before = page.status()
        page.click("#stop-button")
        page.wait(lambda: cdp.evaluate("Boolean(document.querySelector('#stop-dialog[open]'))"),
                  5, "stop dialog")
        page.click("#stop-confirm")
        settled = page.wait(lambda: (lambda s: s if (
            (s["system"].get("stop") or {}).get("phase") == "STOPPED_SETTLED") else None)(page.status()),
                            120, "STOPPED_SETTLED")
        stop_info = settled["system"].get("stop") or {}
        after = settled
        home = {"x_mm": 0, "y_mm": 0}
        pose_now = after["robot"]["pose"]
        distance_from_home = ((pose_now["x_mm"] - home["x_mm"]) ** 2 + (pose_now["y_mm"] - home["y_mm"]) ** 2) ** 0.5
        step("stop_during_motion", phase=stop_info.get("phase"),
             velocity_before=before["robot"]["velocity"],
             manual_nav_before=before["manual_nav"]["phase"],
             velocity_after=after["robot"]["velocity"], owner=after["robot"]["owner"],
             active_uuid=after["robot"]["active_uuid"],
             restful=after["system"]["restful"],
             stop_latched=after["system"]["stop_latched"],
             manual_nav_after=after["manual_nav"]["phase"],
             pose_after_mm=pose_now, distance_from_home_m=round(distance_from_home, 3),
             quiet=stop_info.get("quiet"))

        screenshot.parent.mkdir(parents=True, exist_ok=True)
        cdp.screenshot(screenshot, full_page=False)
        result["screenshot"] = str(screenshot)
        cdp.close()
    except Exception as error:
        result["failed_step"] = f"{type(error).__name__}: {error}"
        Path(out).write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        raise
    finally:
        chrome.close()
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8911/")
    parser.add_argument("--out", required=True)
    parser.add_argument("--screenshot", required=True)
    args = parser.parse_args()
    evidence = run(args.url, Path(args.out), Path(args.screenshot))
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(evidence, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
