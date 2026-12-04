#!/usr/bin/env python3
"""C6 manual acceptance: keyboard focus/network checks, then hand the live
page to the operator for the physical browser Gamepad API.

The script never injects a gamepad.  It records exactly what the page sees
through ``navigator.getGamepads()`` and the host-side Motion Arbiter/pose
status while the operator presses the physical device.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

from cdp_client import CDP, Chrome
from page_c5 import CHROME, Demo, to_windows

os.environ["C6_CHROME_HEADLESS"] = "0"

GAMEPAD_JS = r"""
(() => {
  const pads = Array.from(navigator.getGamepads ? navigator.getGamepads() : [])
    .filter(p => p && p.connected);
  return pads.map(p => ({
    index:p.index, id:p.id, mapping:p.mapping, connected:p.connected,
    axes:Array.from(p.axes||[]), timestamp:p.timestamp,
    buttons:Array.from(p.buttons||[]).map((b,i)=>({i,pressed:!!b.pressed,value:b.value,touched:!!b.touched})),
  }));
})()
"""


def direct_status():
    with urllib.request.urlopen("http://127.0.0.1:8887/api/w2/status", timeout=5) as response:
        raw = json.load(response)
    return {
        "run": raw.get("run_id"), "mode": (raw.get("mode") or {}).get("current"),
        "pose": (raw.get("robot") or {}).get("pose"),
        "velocity": (raw.get("robot") or {}).get("velocity"),
        "teleop": raw.get("teleop") or {},
        "system": raw.get("system") or {},
    }


def pose_mm(status):
    pose = status.get("pose") or {}
    return [pose.get("x_mm"), pose.get("y_mm"), pose.get("yaw_urad")]


def dist(a, b):
    if not a or not b or a[0] is None or b[0] is None:
        return None
    return round(math.hypot(a[0] - b[0], a[1] - b[1]), 1)


def activate_chrome():
    script = ("$p = Get-Process chrome -ErrorAction SilentlyContinue | Where-Object "
              "{ $_.MainWindowTitle -like '*C6*' } | Select-Object -First 1; "
              "if ($p) { $w = New-Object -ComObject WScript.Shell; "
              "[void]$w.AppActivate($p.Id); Write-Output $p.Id } else { exit 1 }")
    result = subprocess.run(["powershell.exe", "-NoProfile", "-Command", script],
                            capture_output=True, text=True, timeout=15)
    return result.returncode == 0, (result.stdout or "").strip()


def tab_control(chrome):
    base = f"http://127.0.0.1:{chrome.port}"
    pages = json.load(urllib.request.urlopen(base + "/json/list", timeout=5))
    original = next(p["id"] for p in pages if p.get("type") == "page"
                    and "127.0.0.1:8887" in (p.get("url") or ""))
    request = urllib.request.Request(base + "/json/new?about:blank", method="PUT")
    with urllib.request.urlopen(request, timeout=5) as response:
        other = json.load(response)["id"]
    return base, original, other


def activate_tab(base, target):
    urllib.request.urlopen(base + "/json/activate/" + target, timeout=5).read()


def key(cdp, code, key_name, vk, down):
    cdp.send("Input.dispatchKeyEvent", {
        "type": "keyDown" if down else "keyUp", "code": code, "key": key_name,
        "windowsVirtualKeyCode": vk, "nativeVirtualKeyCode": vk,
    })


def claim(demo, cdp):
    cdp.send("Page.bringToFront")
    activate_chrome()
    time.sleep(0.7)
    demo.claim_keyboard()


def write_state(path, row):
    with open(path, "a", encoding="utf-8") as stream:
        stream.write(json.dumps(row, ensure_ascii=False) + "\n")


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8887/")
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--manual-seconds", type=float, default=900.0)
    args = parser.parse_args()
    evidence = Path(to_windows(args.evidence))
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    state_path = evidence / "manual_gamepad_stream.jsonl"
    result = {"run_id": None, "error": None, "ok": False, "focus": {},
              "network": {}, "gamepad": {}, "chrome_pid": None}
    chrome = None
    cdp = None
    try:
        chrome = Chrome(CHROME, window_size=(1500, 1100))
        result["chrome_pid"] = chrome.proc.pid
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, evidence, evidence)
        status = demo.wait_status(lambda r: r.get("run") and r.get("mode") == "TELEOP", 90,
                                  "live TELEOP")
        run_id = status["run"]
        result["run_id"] = run_id
        activate_chrome()
        time.sleep(0.8)

        # --- page blur + hidden: a real tab switch, not a DOM event.
        try:
            claim(demo, cdp)
            key(cdp, "KeyW", "w", 87, True)
            time.sleep(0.8)
            before = direct_status()
            base, original, other = tab_control(chrome)
            activate_tab(base, other)
            time.sleep(1.4)
            hidden_dom = cdp.evaluate(
                "({hidden:document.hidden, focus:document.hasFocus(), online:navigator.onLine})")
            after = direct_status()
            result["focus"] = {
                "dom": hidden_dom,
                "before": {"pose": pose_mm(before), "teleop": before["teleop"].get("sessions")},
                "after": {"pose": pose_mm(after), "teleop": after["teleop"].get("sessions"),
                          "velocity": after["velocity"]},
                "zero": abs((after["velocity"] or {}).get("linear") or 0) < 0.005,
                "released": not (after["teleop"].get("sessions") or {}),
            }
            demo.record("page_blur_hidden", **result["focus"])
            demo.shot("manual-page-hidden")
            activate_tab(base, original)
            activate_chrome()
            time.sleep(1.0)
            key(cdp, "KeyW", "w", 87, False)
        except Exception as error:
            result["focus"] = {"error": f"{type(error).__name__}: {error}"}
            demo.record("page_blur_error", error=result["focus"]["error"])
            try:
                key(cdp, "KeyW", "w", 87, False)
            except Exception:
                pass

        # --- network loss while a lease is held; host status is read outside
        # the page because the page's own fetch is offline.
        try:
            claim(demo, cdp)
            key(cdp, "KeyW", "w", 87, True)
            time.sleep(0.7)
            cdp.send("Network.enable")
            cdp.send("Network.emulateNetworkConditions", {
                "offline": True, "latency": 0, "downloadThroughput": 0, "uploadThroughput": 0})
            time.sleep(1.8)
            offline = direct_status()
            result["network"] = {
                "dom": cdp.evaluate("({online:navigator.onLine, hidden:document.hidden})"),
                "pose": pose_mm(offline), "velocity": offline["velocity"],
                "teleop": offline["teleop"].get("sessions"),
                "zero": abs((offline["velocity"] or {}).get("linear") or 0) < 0.005,
                "released": not (offline["teleop"].get("sessions") or {}),
            }
            demo.record("network_loss_keyboard", **result["network"])
            demo.shot("manual-network-loss")
            cdp.send("Network.emulateNetworkConditions", {
                "offline": False, "latency": 0, "downloadThroughput": -1, "uploadThroughput": -1})
            key(cdp, "KeyW", "w", 87, False)
            time.sleep(1.2)
            demo.shot("manual-network-recovered")
        except Exception as error:
            result["network"] = {"error": f"{type(error).__name__}: {error}"}
            demo.record("network_loss_error", error=result["network"]["error"])
            try:
                cdp.send("Network.emulateNetworkConditions", {
                    "offline": False, "latency": 0, "downloadThroughput": -1,
                    "uploadThroughput": -1})
                key(cdp, "KeyW", "w", 87, False)
            except Exception:
                pass

        # --- hand the live page to the operator for the physical gamepad.
        try:
            demo.release_teleop()
        except Exception:
            pass
        activate_chrome()
        cdp.send("Page.bringToFront")
        time.sleep(0.6)
        demo.record("manual_gamepad_window", run_id=run_id,
                    instructions="hold LB, press A to claim, move left stick, release LB/B to stop")
        start = time.monotonic()
        deadline = start + args.manual_seconds
        done_flag = evidence / "manual_done.flag"
        last_pad = None
        last_lease = None
        start_pose = pose_mm(direct_status())
        max_disp = 0.0
        shots_done = set()
        while time.monotonic() < deadline and not done_flag.exists():
            loop_at = time.monotonic()
            try:
                pads = cdp.evaluate(GAMEPAD_JS)
                snap = direct_status()
                dom = cdp.evaluate("""({
                  gear:document.getElementById('teleop-gear')?.textContent||'',
                  deadman:document.getElementById('teleop-deadman')?.textContent||'',
                  owner:document.getElementById('teleop-owner')?.textContent||'',
                  note:document.getElementById('teleop-note')?.textContent||'',
                  badge:document.getElementById('teleop-badge')?.textContent||'',
                  connection:document.getElementById('connection')?.textContent||''
                })""")
                row = {"t": round(time.monotonic() - start, 2), "pads": pads,
                       "mode": snap["mode"], "pose": pose_mm(snap), "velocity": snap["velocity"],
                       "teleop": snap["teleop"], "dom": dom}
                write_state(state_path, row)
                disp = dist(start_pose, pose_mm(snap))
                if disp is not None:
                    max_disp = max(max_disp, disp)
                lease = (snap["teleop"].get("sessions") or {})
                lease_key = json.dumps(lease, sort_keys=True)
                if lease_key != last_lease:
                    last_lease = lease_key
                    cdp.screenshot(shots / f"gamepad-lease-{len(shots_done):02d}.png")
                    shots_done.add("lease")
                if pads and json.dumps(pads, sort_keys=True) != last_pad:
                    last_pad = json.dumps(pads, sort_keys=True)
                    if "axes" not in shots_done:
                        cdp.screenshot(shots / "gamepad-detected.png")
                        shots_done.add("axes")
                if abs((snap["velocity"] or {}).get("linear") or 0) > 0.02 and "moving" not in shots_done:
                    cdp.screenshot(shots / "gamepad-moving.png")
                    shots_done.add("moving")
                result["gamepad"] = {
                    "last_pads": pads, "last_teleop": lease, "last_pose": pose_mm(snap),
                    "last_velocity": snap["velocity"], "max_displacement_mm": max_disp,
                    "frames": int((time.monotonic() - start) / 0.15),
                }
            except Exception as error:
                write_state(state_path, {"t": round(time.monotonic() - start, 2),
                                         "error": f"{type(error).__name__}: {error}"})
            time.sleep(max(0.0, 0.15 - (time.monotonic() - loop_at)))
        cdp.screenshot(shots / "gamepad-manual-final.png")
        result["ok"] = True
    except Exception as error:
        result["error"] = f"{type(error).__name__}: {error}"
        try:
            cdp.screenshot(shots / "failure.png")
        except Exception:
            pass
    finally:
        # Leave the Chrome window open for the operator; the caller owns the
        # process and will stop it during teardown.
        if cdp is not None:
            try:
                cdp.close()
            except Exception:
                pass
    (evidence / "browser_gamepad_result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "run_id": result["run_id"], "chrome_pid": result["chrome_pid"],
                      "focus": result["focus"], "network": result["network"]},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
