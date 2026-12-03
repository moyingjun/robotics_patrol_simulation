#!/usr/bin/env python3
"""W2.67-15-S2-C6-MANUAL phase A: PATROL + keyboard acceptance.

Runs a normal Chrome window against the live isolated stack.  Every operator
action goes through the page's own controls (mode tabs, dialogs, keyboard
events, patrol endpoints); the robot pose is read back from the page's live
``/api/w2/status``.  No ROS or motion API is called from this process.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
import urllib.request
from pathlib import Path

from cdp_client import CDP, Chrome
from page_c5 import CHROME, Demo, click, to_windows
from page_c6_full import start_patrol_subset

os.environ["C6_CHROME_HEADLESS"] = "0"

VK = {
    "KeyW": (87, "w"), "KeyS": (83, "s"), "KeyA": (65, "a"), "KeyD": (68, "d"),
    "ArrowUp": (38, "ArrowUp"), "ArrowDown": (40, "ArrowDown"),
    "ArrowLeft": (37, "ArrowLeft"), "ArrowRight": (39, "ArrowRight"),
    "ShiftLeft": (16, "Shift"), "ControlLeft": (17, "Control"),
}


def key(cdp: CDP, code: str, down: bool) -> None:
    vk, label = VK[code]
    cdp.send("Input.dispatchKeyEvent", {
        "type": "keyDown" if down else "keyUp", "code": code, "key": label,
        "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk,
    })


def pose_mm(status):
    pose = status.get("pose") or {}
    return [pose.get("x_mm"), pose.get("y_mm"), pose.get("yaw_urad")]


def dist(a, b):
    if not a or not b or a[0] is None or b[0] is None:
        return None
    return round(math.hypot(a[0] - b[0], a[1] - b[1]), 1)


def velocity(status):
    return (status.get("velocity") or {}).get("linear") or 0.0


def wait_zero(demo, seconds=2.0):
    deadline = time.monotonic() + seconds
    last = None
    while time.monotonic() < deadline:
        last = demo.status()
        if abs(velocity(last)) < 0.005:
            return last
        time.sleep(0.15)
    return last


def direct_status():
    """Host-side status for the window where the page itself is offline."""
    with urllib.request.urlopen("http://127.0.0.1:8887/api/w2/status", timeout=5) as response:
        raw = json.load(response)
    return {
        "run": raw.get("run_id"), "mode": (raw.get("mode") or {}).get("current"),
        "pose": (raw.get("robot") or {}).get("pose"),
        "velocity": (raw.get("robot") or {}).get("velocity"),
        "teleop": raw.get("teleop") or {},
        "stopLatched": (raw.get("system") or {}).get("stop_latched"),
    }


def hold(demo, codes, seconds, label):
    demo.cdp.send("Page.bringToFront")
    before = demo.status()
    for code in codes:
        key(demo.cdp, code, True)
    samples = []
    started = time.monotonic()
    while time.monotonic() - started < seconds:
        row = demo.status()
        samples.append({"t": round(time.monotonic() - started, 2),
                        "v": round(velocity(row), 4),
                        "av": round((row.get("velocity") or {}).get("angular") or 0, 4),
                        "pose": pose_mm(row),
                        "gear": demo.cdp.evaluate(
                            "document.getElementById('teleop-gear')?.textContent || ''"),
                        "owner": (row.get("teleop") or {}).get("lease_client")})
        time.sleep(0.2)
    for code in reversed(codes):
        key(demo.cdp, code, False)
    after_release = wait_zero(demo)
    after = demo.status()
    valid = [s["pose"] for s in samples if s["pose"] and s["pose"][0] is not None]
    if not (after.get("pose") and after["pose"].get("x_mm") is not None):
        after = after_release
    start_pose = pose_mm(before)
    end_pose = pose_mm(after)
    yaw_delta = None
    if start_pose and end_pose and start_pose[2] is not None and end_pose[2] is not None:
        a = start_pose[2] / 1e6
        b = end_pose[2] / 1e6
        yaw_delta = round(math.degrees(math.atan2(math.sin(b - a), math.cos(b - a))), 2)
    row = {
        "name": label, "codes": codes, "seconds": seconds,
        "pose_before": start_pose, "pose_after": end_pose,
        "displacement_mm": dist(start_pose, end_pose),
        "last_sample_pose": valid[-1] if valid else None,
        "sample_displacement_mm": dist(start_pose, valid[-1]) if valid else None,
        "yaw_delta_deg": yaw_delta,
        "max_linear_mps": max([abs(s["v"]) for s in samples] or [0]),
        "max_angular_rps": max([abs(s["av"]) for s in samples] or [0]),
        "samples": samples[-6:],
        "release_velocity": round(velocity(after_release), 4),
        "release_angular": round((after_release.get("velocity") or {}).get("angular") or 0, 4),
        "release_pose": pose_mm(after_release),
        "gear_labels": sorted({s["gear"] for s in samples}),
    }
    demo.record("keyboard_hold", **row)
    return row


def tab_control(chrome: Chrome):
    base = f"http://127.0.0.1:{chrome.port}"
    pages = json.load(urllib.request.urlopen(base + "/json/list", timeout=5))
    original = next(p["id"] for p in pages if p.get("type") == "page"
                    and "127.0.0.1:8887" in (p.get("url") or ""))
    request = urllib.request.Request(base + "/json/new?about:blank", method="PUT")
    with urllib.request.urlopen(request, timeout=5) as response:
        other = json.load(response)["id"]
    return base, original, other


def activate(base, target):
    urllib.request.urlopen(base + "/json/activate/" + target, timeout=5).read()


def run(cdp, chrome, shots, evidence, run_id, do_patrol=True):
    demo = Demo(cdp, shots, evidence, evidence)
    demo.record("start", run_id=run_id, chrome=str(CHROME), headless=False)
    cdp.wait_for("document.querySelector('#connection') && "
                 "document.querySelector('#connection').textContent.includes('实时连接')",
                 timeout=120, label="live label")
    expected = "PATROL" if do_patrol else "TELEOP"
    demo.wait_status(lambda r: r.get("run") == run_id and r.get("mode") == expected, 60,
                     "live run status")
    demo.shot("live-ready")

    if do_patrol:
        # --- PATROL: one representative station via the page's own start endpoint.
        started = start_patrol_subset(demo, run_id, ["obs_A1"])
        demo.record("patrol_start", answer=started)
        running = demo.wait_status(lambda r: r.get("patrolState") == "RUNNING", 60, "patrol running")
        demo.shot("patrol-running")
        moving = demo.wait_status(lambda r: abs(velocity(r)) > 0.03, 90, "patrol moving")
        demo.record("patrol_moving", pose=pose_mm(moving), velocity=moving.get("velocity"))
        click(cdp, "#patrol-pause")
        paused = demo.wait_status(lambda r: r.get("patrolState") == "PAUSED", 90, "patrol paused")
        demo.record("patrol_paused", pose=pose_mm(paused))
        demo.shot("patrol-paused")
        click(cdp, "#patrol-resume")
        resumed = demo.wait_status(lambda r: r.get("patrolState") == "RUNNING", 60, "patrol resumed")
        demo.record("patrol_resumed", pose=pose_mm(resumed))
        finished = demo.wait_status(lambda r: r.get("patrolState") in
                                    ("COMPLETED", "INCOMPLETE", "FAILED", "STOPPED"), 300,
                                    "patrol finished", interval=1.0)
        demo.record("patrol_finished", state=finished.get("patrolState"),
                    completed=finished.get("patrolCompleted"), pose=pose_mm(finished))
        demo.shot("patrol-finished")
        demo.switch_to("TELEOP", "manual-patrol-to-teleop")
    else:
        mode = demo.wait_status(lambda r: r.get("mode") == "TELEOP", 30, "already TELEOP")
        demo.record("resume_keyboard_stage", mode=mode.get("mode"))

    # --- TELEOP keyboard.
    cdp.send("Page.bringToFront")
    time.sleep(0.6)
    demo.claim_keyboard()
    demo.shot("keyboard-claimed")
    h1 = hold(demo, ["KeyW"], 2.0, "medium-forward-W")
    h2 = hold(demo, ["KeyS"], 1.5, "medium-back-S")
    h3 = hold(demo, ["KeyA"], 1.5, "medium-left-A")
    h4 = hold(demo, ["KeyD"], 1.5, "medium-right-D")
    # ShiftLeft is the physical key code a real keyboard sends.
    h5 = hold(demo, ["ShiftLeft", "KeyW"], 1.5, "shift-high-W")
    # A held key released without another frame must brake immediately.
    before_release = demo.status()
    key(cdp, "KeyW", True)
    time.sleep(0.8)
    key(cdp, "KeyW", False)
    zero = wait_zero(demo)
    demo.record("release_keys_zero", velocity=round(velocity(zero), 4),
                pose_before=pose_mm(before_release), pose_zero=pose_mm(zero))
    demo.shot("keyboard-zero")
    demo.release_teleop()

    # --- Real browser tab switch: the page is both blurred and hidden.
    cdp.send("Page.bringToFront")
    time.sleep(0.6)
    demo.claim_keyboard()
    key(cdp, "KeyW", True)
    time.sleep(0.7)
    base, original, other = tab_control(chrome)
    activate(base, other)
    time.sleep(1.5)
    hidden = demo.status()
    hidden_dom = cdp.evaluate("({hidden:document.hidden, focus:document.hasFocus()})")
    demo.record("page_blur_hidden", status_teleop=hidden.get("teleop"),
                velocity=hidden.get("velocity"), dom=hidden_dom)
    zero = wait_zero(demo, 3.0)
    demo.record("page_blur_zero", velocity=round(velocity(zero), 4), pose=pose_mm(zero))
    demo.shot("page-hidden")
    activate(base, original)
    time.sleep(1.0)
    demo.shot("page-restored")

    # --- Network loss while a keyboard lease is held.
    cdp.send("Page.bringToFront")
    time.sleep(0.6)
    demo.claim_keyboard()
    key(cdp, "KeyW", True)
    time.sleep(0.8)
    cdp.send("Network.enable")
    cdp.send("Network.emulateNetworkConditions", {
        "offline": True, "latency": 0, "downloadThroughput": 0, "uploadThroughput": 0})
    time.sleep(2.0)
    offline_dom = cdp.evaluate("({online:navigator.onLine, hidden:document.hidden})")
    zero = direct_status()
    demo.record("network_loss_keyboard", dom=offline_dom,
                velocity=round(velocity(zero), 4),
                teleop=(zero.get("teleop") or {}).get("sessions"),
                pose=pose_mm(zero))
    demo.shot("network-loss-keyboard")
    cdp.send("Network.emulateNetworkConditions", {
        "offline": False, "latency": 0, "downloadThroughput": -1, "uploadThroughput": -1})
    key(cdp, "KeyW", False)
    demo.wait_status(lambda r: r.get("run") == run_id, 60, "network recovered")
    demo.shot("network-recovered")
    demo.record("keyboard_summary", medium_forward=h1, medium_back=h2,
                left=h3, right=h4, shift=h5)
    return demo.rows


def main():
    parser = __import__("argparse").ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8887/")
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--stage", choices=("full", "keyboard"), default="full")
    args = parser.parse_args()
    evidence = Path(to_windows(args.evidence))
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    chrome = None
    cdp = None
    result = {"url": args.url, "run_id": None, "rows": [], "error": None, "ok": False}
    try:
        chrome = Chrome(CHROME, window_size=(1500, 1100))
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.send("Page.bringToFront")
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, evidence, evidence)
        status = demo.wait_status(lambda r: bool(r.get("run")), 90, "run")
        run_id = status["run"]
        result["run_id"] = run_id
        result["rows"] = run(cdp, chrome, shots, evidence, run_id,
                             do_patrol=(args.stage == "full"))
        result["ok"] = True
    except Exception as error:
        result["error"] = f"{type(error).__name__}: {error}"
        try:
            cdp.screenshot(shots / "failure.png")
        except Exception:
            pass
    finally:
        if cdp is not None:
            try:
                cdp.close()
            except Exception:
                pass
        if chrome is not None:
            chrome.close()
    (evidence / "keyboard_result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "run_id": result["run_id"]}, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
