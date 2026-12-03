#!/usr/bin/env python3
"""Short C5 core acceptance: B->A with a real patrol checkpoint.

Runs in the same Chrome/CDP harness as page_c5.py but only exercises the
core-owned path:
  PATROL moving -> first station DONE -> switch TELEOP (A->B)
  -> keyboard claim/drive/release -> switch PATROL (B->A)
  -> checkpoint preserved, waits for resume -> resume -> next station DONE
  -> no completed station repeated, no station skipped.
Every effect is a real page click or key event; nothing talks to ROS.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time

from page_c5 import Demo, click, CHROME, to_windows
from cdp_client import CDP, Chrome

SNAPSHOT = r"""
(() => {
  const g = (id) => document.getElementById(id);
  return {
    connection: g('connection') ? g('connection').textContent.trim() : null,
    mode: g('mode-chip') ? g('mode-chip').dataset.mode : null,
    patrolBadge: g('patrol-badge') ? g('patrol-badge').textContent.trim() : null,
    patrolProgress: g('patrol-progress-text') ? g('patrol-progress-text').textContent.trim() : null,
    mapCanvas: g('map-canvas') ? {width: g('map-canvas').width, height: g('map-canvas').height} : null,
    camera: g('camera-image') ? {hidden: g('camera-image').hidden,
                                 width: g('camera-image').naturalWidth} : null,
    stationMarkers: document.querySelectorAll('#map-overlay [data-station-id]').length,
    slotMarkers: document.querySelectorAll('#map-overlay [data-slot-id]').length,
    robot: document.querySelectorAll('#map-overlay .robot-marker').length,
    switchPhase: g('switch-banner') ? g('switch-banner').dataset.phase : null,
    switchHidden: g('switch-banner') ? g('switch-banner').hidden : null,
  };
})()
"""


def resolve_live(live: Path, dest: Path) -> Path:
    """Find the live run from the Windows side.

    A `\\\\wsl.localhost\\...` argument can lose a backslash through PowerShell
    quoting, so the authoritative pointer is the launcher's `dest/live.path`.
    Map its WSL path onto the WSL UNC share instead of trusting the argument.
    """
    if (live / "control").is_dir():
        return live
    pointer = dest / "live.path"
    if pointer.is_file():
        raw = pointer.read_text(encoding="utf-8", errors="replace").strip()
        if raw.startswith("/mnt/") and len(raw) > 6:
            drive = raw[5].upper()
            candidate = Path(f"{drive}:/{raw[7:]}")
        elif raw.startswith("/"):
            distro = os.environ.get("WSL_DISTRO_NAME") or "Ubuntu-24.04"
            candidate = Path(f"//wsl.localhost/{distro}") / raw.lstrip("/")
        else:
            candidate = Path(raw)
        if (candidate / "control").is_dir():
            return candidate
    return live


def switch_events(live: Path, origin: str, target: str):
    path = live / "control" / "switch-events.jsonl"
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        event = str(row.get("event") or "")
        if event.startswith("coordinator:"):
            event = event.split(":", 1)[1]
        row["event"] = event
        if event == "requested" and row.get("origin") == origin \
                and row.get("target") == target:
            rows = [row]
        elif rows:
            rows.append(row)
            if event in ("ready", "failed"):
                break
    return rows


def run(demo: Demo, live: Path):
    cdp = demo.cdp
    cdp.wait_for("document.querySelector('#connection') && "
                 "document.querySelector('#connection').textContent.includes('实时连接')",
                 timeout=45, label="live label")
    demo.wait_status(lambda r: r.get("run") and r.get("mode") and r.get("patrolState") is not None,
                     45, "live status")
    demo.shot("boot")
    snap = cdp.evaluate(SNAPSHOT)
    demo.checks["map_rendered"] = bool(snap.get("mapCanvas") and snap["mapCanvas"]["width"] > 0)
    demo.checks["stations_on_map"] = (snap.get("stationMarkers") or 0) >= 4
    demo.checks["camera_live"] = bool(snap.get("camera") and snap["camera"]["width"] > 0)
    demo.checks["robot_on_map"] = (snap.get("robot") or 0) >= 1
    demo.checks["mode_patrol"] = snap.get("mode") == "PATROL"

    # Real patrol: wait for one completed station, then switch while the next
    # leg is moving, so "checkpoint" is a completed station, not just leg 1.
    click(cdp, "#patrol-start")
    demo.record("patrol_start")
    demo.wait_moving(240)
    demo.shot("patrol-moving")
    first = demo.wait_status(lambda r: len(r.get("patrolCompleted") or []) >= 1, 900,
                             "first patrol station", interval=2.0)
    completed_before = list(first.get("patrolCompleted") or [])
    demo.record("first_station_done", completed=completed_before,
                stations=first.get("patrolStations"), state=first.get("patrolState"))
    demo.checks["patrol_first_station"] = len(completed_before) >= 1
    demo.shot("first-station-done")

    # A -> B while patrol is moving toward the next station.
    after_b = demo.switch_to("TELEOP", "patrol-to-teleop")
    demo.checks["switch_a_to_b"] = after_b.get("mode") == "TELEOP"
    demo.checks["patrol_paused_on_b"] = after_b.get("patrolState") == "PAUSED"
    demo.checks["completed_kept_on_b"] = completed_before == list(
        after_b.get("patrolCompleted") or [])
    demo.record("after_a_to_b", patrol=after_b.get("patrolState"),
                completed=after_b.get("patrolCompleted"))
    events_ab = switch_events(live, "PATROL", "TELEOP")
    demo.record("events_a_to_b", events=[row.get("event") for row in events_ab])
    demo.checks["a_to_b_protocol"] = [row.get("event") for row in events_ab][-5:] == [
        "requested", "quiescing", "patrol_paused", "settling", "settled",
    ] or "ready" in [row.get("event") for row in events_ab]

    demo.claim_keyboard()
    pose0 = demo.status().get("pose")
    demo.hold_keys("KeyW", 2.5)
    pose1 = demo.status().get("pose")
    if pose0 and pose1:
        moved = ((pose1["x_mm"] - pose0["x_mm"]) ** 2
                 + (pose1["y_mm"] - pose0["y_mm"]) ** 2) ** 0.5
        demo.checks["teleop_real_motion"] = moved >= 40
        demo.record("teleop_motion", moved_mm=round(moved, 1))
    demo.release_teleop()

    # B -> A: release, zero speed, physical settle, PATROL authority back,
    # checkpoint preserved, wait for an explicit resume.
    after_a = demo.switch_to("PATROL", "teleop-to-patrol")
    demo.checks["switch_b_to_a"] = after_a.get("mode") == "PATROL"
    demo.checks["b_to_a_waits_resume"] = (
        after_a.get("patrolState") == "PAUSED" and bool(after_a.get("pauseRequested")))
    demo.checks["b_to_a_keeps_checkpoint"] = completed_before == list(
        after_a.get("patrolCompleted") or [])
    demo.record("after_b_to_a", patrol=after_a.get("patrolState"),
                pause=after_a.get("pauseRequested"),
                completed=after_a.get("patrolCompleted"), mode=after_a.get("mode"))
    events_ba = switch_events(live, "TELEOP", "PATROL")
    demo.record("events_b_to_a", events=[row.get("event") for row in events_ba])
    names = [row.get("event") for row in events_ba]
    demo.checks["b_to_a_protocol"] = all(name in names for name in (
        "requested", "quiescing", "teleop_released", "settling", "settled",
        "authority_transferred", "ready"))
    demo.shot("after-b-to-a")

    # Explicit resume; the already completed station must not be repeated.
    if not demo.checks["b_to_a_waits_resume"]:
        demo.wait_status(lambda r: r.get("patrolState") == "PAUSED"
                         and r.get("pauseRequested"), 30, "patrol pause settled")
    click(cdp, "#patrol-resume")
    demo.record("patrol_resume")
    grown = demo.wait_status(
        lambda r: len(r.get("patrolCompleted") or []) > len(completed_before)
        or r.get("patrolState") in ("COMPLETED", "INCOMPLETE", "FAILED", "STOPPED"),
        900, "patrol resumed progress", interval=2.0)
    completed_after = list(grown.get("patrolCompleted") or [])
    demo.record("patrol_after_resume", state=grown.get("patrolState"),
                completed=completed_after, stations=grown.get("patrolStations"))
    demo.checks["resume_progressed"] = (len(completed_after) > len(completed_before)
                                        or grown.get("patrolState") == "COMPLETED")
    demo.checks["completed_no_duplicates"] = len(completed_after) == len(set(completed_after))
    demo.checks["completed_kept_after_resume"] = all(
        name in completed_after for name in completed_before)
    demo.shot("after-resume")
    return demo.checks, {"events_a_to_b": events_ab, "events_b_to_a": events_ba}


def main() -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8885/")
    parser.add_argument("--dest", required=True)
    parser.add_argument("--live", required=True)
    parser.add_argument("--evidence", required=True)
    args = parser.parse_args()
    dest = to_windows(args.dest)
    live = resolve_live(to_windows(args.live), dest)
    evidence = to_windows(args.evidence)
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    result = {"url": args.url, "live": str(live), "checks": {}, "rows": [],
              "switches": [], "screenshots": [], "error": None}
    chrome = None
    cdp = None
    try:
        chrome = Chrome(CHROME)
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, dest, evidence)
        checks, extra = run(demo, live)
        result["checks"] = checks
        result["rows"] = demo.rows
        result["switches"] = demo.switch_samples
        result["screenshots"] = sorted(path.name for path in shots.glob("*.png"))
        result["switch_events"] = extra
        result["ok"] = bool(checks) and all(checks.values())
    except Exception as error:  # evidence keeps the failure
        result["error"] = f"{type(error).__name__}: {error}"
        result["ok"] = False
    finally:
        if cdp is not None:
            try:
                cdp.close()
            except Exception:
                pass
        if chrome is not None:
            chrome.close()
    for folder in (dest, live):
        try:
            (folder / "control").mkdir(parents=True, exist_ok=True)
            (folder / "driver").mkdir(parents=True, exist_ok=True)
            (folder / "driver" / "browser_done.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            (folder / "control" / "finalize").touch()
        except OSError:
            pass
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "checks": result["checks"]}, ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
