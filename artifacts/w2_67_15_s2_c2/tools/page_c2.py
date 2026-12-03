#!/usr/bin/env python3
"""Drive the frozen Phase A UI in headless Chrome during the C2 real route.

Runs on Windows against the loopback forwarder, records screenshots at phase
changes and a JSON verdict.  It never writes into the frozen stack: it only
reads /api/state and takes screenshots.
"""
from __future__ import annotations

import argparse
import json
import re
import time
from pathlib import Path

from cdp_client import CDP, Chrome

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

SNAPSHOT_JS = r"""
(async () => {
  const g = (id) => document.getElementById(id);
  let state = null;
  try {
    const response = await fetch('/api/state', {cache: 'no-store'});
    state = await response.json();
  } catch (error) { state = null; }
  const camera = g('camera');
  return {
    ready: document.readyState,
    connection: g('connection') ? g('connection').textContent : null,
    status: g('robot-status') ? g('robot-status').textContent : null,
    position: g('position') ? g('position').textContent : null,
    goal: g('goal') ? g('goal').textContent : null,
    distance: g('distance') ? g('distance').textContent : null,
    validity: g('validity') ? g('validity').textContent : null,
    map_title: g('map-title') ? g('map-title').textContent : null,
    canvas: !!g('map'),
    camera: camera ? {hidden: camera.hidden, src: camera.getAttribute('src'),
                      width: camera.naturalWidth, height: camera.naturalHeight} : null,
    phase: state ? state.phase : null,
    owner: state ? state.owner : null,
    restful: state ? state.restful : null,
    map_version: state ? state.map_version : null,
    plan_length: state && state.plan ? state.plan.length_m : null,
    plan_points: state && state.plan ? (state.plan.path || []).length : 0,
    trajectory_points: state ? (state.trajectory || []).length : 0,
    executed_points: state ? (state.actual_path || []).length : 0,
    settle: state ? state.settle : null,
    stop: state ? state.stop : null
  };
})()
"""


def to_windows(path: str) -> Path:
    match = re.match(r"^/mnt/([a-zA-Z])/(.*)$", path)
    if match:
        return Path(f"{match.group(1).upper()}:/{match.group(2)}")
    return Path(path)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8874/")
    parser.add_argument("--dest", required=True)
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--map-version", default="sha256:a260b3827beefb83")
    parser.add_argument("--timeout", type=float, default=480.0)
    args = parser.parse_args()
    dest = to_windows(args.dest)
    evidence = to_windows(args.evidence)
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    (dest / "driver").mkdir(parents=True, exist_ok=True)
    (dest / "driver" / "browser_ready.txt").write_text(
        time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()) + "\n", encoding="utf-8")

    chrome = None
    cdp = None
    samples = []
    screenshots = []
    phases = []
    arrived_count = 0
    navigated = 0
    last_shot = 0.0
    result = {"url": args.url, "dest": str(dest), "checks": {}, "screenshots": screenshots,
              "phases": phases, "error": None}
    try:
        chrome = Chrome(CHROME)
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.navigate(args.url, timeout=30)
        cdp.wait_for("document.readyState === 'complete'", timeout=25, label="load")
        cdp.wait_for("document.querySelector('#connection') && "
                     "document.querySelector('#connection').textContent.includes('已连接')",
                     timeout=30, label="live label")
        started = time.monotonic()
        deadline = started + args.timeout
        saw_camera = False
        saw_plan = False
        saw_trajectory = False
        stopped_hits = 0
        ready_shot = False
        while time.monotonic() < deadline:
            sample = cdp.evaluate(SNAPSHOT_JS, await_promise=True, timeout=15)
            sample["monotonic"] = time.monotonic()
            samples.append(sample)
            phase = sample.get("phase")
            if phase not in (None, "offline") and (not phases or phases[-1] != phase):
                phases.append(phase)
            if sample.get("camera") and (sample["camera"].get("width") or 0) > 0:
                saw_camera = True
            if (sample.get("plan_points") or 0) >= 2:
                saw_plan = True
            if (sample.get("trajectory_points") or 0) >= 10:
                saw_trajectory = True
            if sample.get("map_version") and not sample["map_version"].startswith(args.map_version):
                result["checks"]["map_version"] = {
                    "ok": False, "detail": f"{sample['map_version']} != {args.map_version}"}
            now = time.monotonic()
            if not ready_shot and phase in {"ready", "arrived"}:
                cdp.screenshot(shots / "01-ready.png")
                screenshots.append("01-ready.png")
                ready_shot = True
            elif phase == "navigating" and now - last_shot > 4.0 and navigated < 3:
                navigated += 1
                name = f"0{navigated + 1}-navigating-{navigated}.png"
                cdp.screenshot(shots / name)
                screenshots.append(name)
                last_shot = now
            elif phase == "arrived" and now - last_shot > 1.5 and arrived_count < 6:
                arrived_count += 1
                name = f"0{arrived_count + 2}-arrived-{arrived_count}.png"
                cdp.screenshot(shots / name)
                screenshots.append(name)
                last_shot = now
            if phase == "stopped":
                stopped_hits += 1
                if stopped_hits == 1:
                    cdp.screenshot(shots / "09-stopped.png")
                    screenshots.append("09-stopped.png")
            done_file = dest / "driver" / "summary.json"
            finished = False
            if done_file.is_file():
                try:
                    summary = json.loads(done_file.read_text(encoding="utf-8"))
                    finished = summary.get("finished_monotonic") is not None
                except (OSError, ValueError):
                    finished = False
            if (stopped_hits >= 2 and finished) or (finished and time.monotonic() - started > 30):
                break
            time.sleep(0.35)
    except Exception as error:  # noqa: BLE001 - recorded, not hidden
        result["error"] = f"{type(error).__name__}: {error}"
    finally:
        if cdp is not None:
            try:
                cdp.ws.close()
            except Exception:  # noqa: BLE001
                pass
        if chrome is not None:
            chrome.close()

    required = {
        "page_loaded": bool(samples),
        "live_label": any((s.get("connection") or "").find("已连接") >= 0 for s in samples),
        "map_canvas": any(s.get("canvas") for s in samples),
        "camera_frame": any(((s.get("camera") or {}).get("width") or 0) > 0 for s in samples),
        "map_version": result["checks"].get("map_version", {"ok": True}),
        "plan_visible": any((s.get("plan_points") or 0) >= 2 for s in samples),
        "trajectory_visible": any((s.get("trajectory_points") or 0) >= 10 for s in samples),
        "saw_navigating": "navigating" in phases,
        "saw_arrived": "arrived" in phases,
        "saw_stopped": "stopped" in phases,
    }
    checks = {}
    for name, value in required.items():
        if isinstance(value, dict):
            checks[name] = value
        else:
            checks[name] = {"ok": bool(value), "detail": ""}
    result["checks"] = checks
    result["required_ok"] = all(item.get("ok") for item in checks.values())
    result["phase_sequence"] = phases
    result["arrived_count"] = arrived_count
    result["sample_count"] = len(samples)
    result["samples_tail"] = samples[-8:]
    result["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    (evidence / "p2c.json").write_text(json.dumps(result, ensure_ascii=False, indent=1) + "\n",
                                       encoding="utf-8")
    (dest / "driver" / "browser_done.json").write_text(
        json.dumps({k: result[k] for k in ("required_ok", "phase_sequence", "error", "screenshots")},
                   ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({"required_ok": result["required_ok"], "phases": phases,
                      "screenshots": screenshots, "error": result["error"]}, ensure_ascii=False))
    return 0 if result["required_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
