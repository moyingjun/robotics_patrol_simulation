#!/usr/bin/env python3
"""Headless-Chrome verification of the C1 live page.

Drives the real page served by the C1 adapter (which is wired to the isolated
Phase A Gazebo/ROS standby stack) and records screenshots plus a JSON verdict.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import time
from pathlib import Path

from cdp_client import CDP, Chrome

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"
EXPECTED_DIGEST = "sha256:a260b3827beefb8313dd034edd611283849c31ecce062c2ef2f83a13bfdd807d"
SLOT_IDS = [
    "A1-L1-C1", "A1-L1-C2", "A1-L2-C1", "A1-L2-C2",
    "A2-L1-C1", "A2-L1-C2", "A2-L2-C1", "A2-L2-C2",
    "B1-L1-C1", "B1-L1-C2", "B1-L2-C1", "B1-L2-C2",
    "B2-L1-C1", "B2-L1-C2", "B2-L2-C1", "B2-L2-C2",
]
BUTTONS = ["preview-button", "confirm-button", "pause-button",
           "resume-button", "stop-button", "archive-button"]


class Checks:
    def __init__(self):
        self.items = []

    def add(self, name, ok, detail=""):
        self.items.append({"name": name, "ok": bool(ok), "detail": detail})
        return bool(ok)

    @property
    def failed(self):
        return [item for item in self.items if not item["ok"]]

    def summary(self):
        return {"total": len(self.items),
                "passed": len(self.items) - len(self.failed),
                "failed": len(self.failed)}


SNAPSHOT_JS = r"""
(() => {
  const q = (s) => document.querySelector(s);
  const all = (s) => [...document.querySelectorAll(s)];
  const canvas = q('#map-canvas');
  const grid = q('#preflight-grid');
  const buttons = {};
  for (const id of ['preview-button','confirm-button','pause-button',
                    'resume-button','stop-button','archive-button']) {
    const el = document.getElementById(id);
    buttons[id] = el ? el.disabled : null;
  }
  const rows = all('#station-list [data-station-id]');
  const cards = all('#inventory-racks [data-slot-id]');
  const mapSlots = all('#map-overlay [data-slot-id]');
  const mapStations = all('#map-overlay [data-station-id]');
  const robot = q('#map-overlay .robot-marker');
  const home = q('#map-overlay .home-marker');
  return {
    badge: q('#evidence-badge')?.textContent.trim() ?? '',
    level: q('#evidence-badge')?.dataset.level ?? '',
    connection: q('#connection')?.textContent.trim() ?? '',
    online: document.body.dataset.online ?? '',
    runId: document.body.dataset.runId ?? '',
    liveAt: document.body.dataset.liveAt ?? '',
    readonly: document.body.dataset.readonly ?? '',
    liveStamp: q('#live-stamp')?.textContent.trim() ?? '',
    liveStampState: q('#live-stamp')?.dataset.state ?? '',
    readonlyBannerHidden: q('#readonly-banner')?.hidden ?? null,
    taskState: q('#task-state')?.textContent.trim() ?? '',
    taskPhase: q('#task-phase')?.textContent.trim() ?? '',
    currentStation: q('#current-station')?.textContent.trim() ?? '',
    progressStations: q('#progress-stations')?.textContent.trim() ?? '',
    progressSlots: q('#progress-slots')?.textContent.trim() ?? '',
    mapRevision: q('#map-revision')?.textContent.trim() ?? '',
    mapMeta: q('#map-meta')?.textContent.trim() ?? '',
    mapEmptyHidden: q('#map-empty')?.hidden ?? null,
    canvasHidden: canvas?.hidden ?? null,
    canvasWidth: canvas?.width ?? 0,
    canvasHeight: canvas?.height ?? 0,
    mapSlots: mapSlots.length,
    slotCards: cards.length,
    slotIds: [...new Set(cards.map((el) => el.dataset.slotId))].sort(),
    slotStates: [...new Set(cards.map((el) => el.dataset.state))].sort(),
    slotChecked: [...new Set(cards.map((el) => el.dataset.checked))].sort(),
    mapStations: mapStations.length,
    stationRows: rows.length,
    stationLabels: rows.map((el) => el.querySelector('.station-badge')?.textContent.trim() ?? ''),
    stationNames: rows.map((el) => el.querySelector('.station-title strong')?.textContent.trim() ?? ''),
    homeMarkers: all('#map-overlay .home-marker').length,
    robotMarkers: all('#map-overlay .robot-marker').length,
    homeTransform: home?.getAttribute('transform') ?? '',
    robotTransform: robot?.getAttribute('transform') ?? '',
    inventoryCounts: q('#inventory-counts')?.innerText.replace(/\s+/g, ' ').trim() ?? '',
    inventoryEmptyHidden: q('#inventory-empty')?.hidden ?? null,
    cameraVisible: q('#camera-image') ? !q('#camera-image').hidden : false,
    cameraSrc: q('#camera-image')?.getAttribute('src') ?? '',
    cameraCaption: q('#camera-caption')?.textContent.trim() ?? '',
    preflight: grid ? {...grid.dataset} : null,
    preflightBadge: q('#preflight-badge')?.textContent.trim() ?? '',
    preflightNote: q('#preflight-note')?.textContent.trim() ?? '',
    preflightText: grid?.innerText.replace(/\s+/g, ' ').trim() ?? '',
    buttons,
    bodyText: document.body.innerText,
    bodyLength: document.body.innerText.length,
  };
})()
"""


def translate_pair(transform: str) -> tuple[float, float]:
    match = re.search(r"translate\(\s*(-?[\d.]+)[ ,]+(-?[\d.]+)\s*\)", transform or "")
    if not match:
        return (float("nan"), float("nan"))
    return (float(match.group(1)), float(match.group(2)))


def element_clip(cdp: CDP, selector: str) -> dict | None:
    expression = f"""
    (() => {{
      const el = document.querySelector({json.dumps(selector)});
      if (!el) return null;
      el.scrollIntoView({{block: 'center', inline: 'nearest'}});
      const r = el.getBoundingClientRect();
      return {{x: r.left + window.scrollX, y: r.top + window.scrollY,
               width: Math.ceil(r.width), height: Math.ceil(r.height)}};
    }})()
    """
    return cdp.evaluate(expression)


def screenshot_element(cdp: CDP, selector: str, path: Path) -> bool:
    clip = element_clip(cdp, selector)
    if not clip or clip["width"] < 10 or clip["height"] < 10:
        return False
    time.sleep(0.25)
    import base64
    result = cdp.send("Page.captureScreenshot", {
        "format": "png",
        "fromSurface": True,
        "captureBeyondViewport": True,
        "clip": {**clip, "scale": 1},
    }, timeout=60)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(base64.b64decode(result["data"]))
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8890/")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--out", required=True, help="screenshots directory")
    parser.add_argument("--json", required=True, help="results json path")
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    checks = Checks()
    started = time.time()

    chrome = Chrome(CHROME, window_size=(1600, 1500))
    cdp = None
    snapshot = None
    recovered = None
    health = None
    try:
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.send("Network.enable")
        cdp.navigate(args.url, timeout=30)

        cdp.wait_for(
            "document.body.dataset.online === 'true' && "
            "document.querySelector('#preflight-grid')?.dataset.pass === 'true' && "
            "document.querySelectorAll('#inventory-racks [data-slot-id]').length === 16 && "
            "document.querySelector('#map-canvas')?.hidden === false && "
            "document.querySelectorAll('#map-overlay [data-slot-id]').length === 16 && "
            "document.querySelectorAll('#map-overlay .robot-marker').length === 1",
            timeout=35, label="live page ready")

        snapshot = cdp.evaluate(SNAPSHOT_JS)
        pre = snapshot.get("preflight") or {}

        checks.add("page_online", snapshot["online"] == "true", snapshot["online"])
        checks.add("connection_connected", snapshot["connection"] == "巡检服务已连接", snapshot["connection"])
        checks.add("badge_live", "LIVE" in snapshot["badge"], snapshot["badge"])
        checks.add("badge_level_live", snapshot["level"] == "LIVE", snapshot["level"])
        checks.add("run_id_current", snapshot["runId"] == args.run_id, snapshot["runId"])
        checks.add("readonly_marker", snapshot["readonly"] == "true", snapshot["readonly"])
        checks.add("readonly_banner_visible", snapshot["readonlyBannerHidden"] is False)
        checks.add("live_stamp_live", "LIVE" in snapshot["liveStamp"], snapshot["liveStamp"])
        checks.add("no_offline_fixture_text",
                   "离线 Mock" not in snapshot["bodyText"] and "OFFLINE_FIXTURE" not in snapshot["bodyText"])
        checks.add("map_meta_162x122", snapshot["mapMeta"] == "162 × 122 栅格 · 0.05 m/格 · map",
                   snapshot["mapMeta"])
        checks.add("canvas_rendered", snapshot["canvasHidden"] is False and snapshot["canvasWidth"] >= 162,
                   f"{snapshot['canvasWidth']}x{snapshot['canvasHeight']}")
        checks.add("map_empty_hidden", snapshot["mapEmptyHidden"] is True)
        checks.add("slot_cards_16", snapshot["slotCards"] == 16 and len(snapshot["slotIds"]) == 16,
                   f"cards={snapshot['slotCards']} unique={len(snapshot['slotIds'])}")
        checks.add("slot_ids_exact", snapshot["slotIds"] == sorted(SLOT_IDS), json.dumps(snapshot["slotIds"]))
        checks.add("map_slot_markers_16", snapshot["mapSlots"] == 16, str(snapshot["mapSlots"]))
        checks.add("station_rows_4", snapshot["stationRows"] == 4, str(snapshot["stationRows"]))
        checks.add("station_markers_4", snapshot["mapStations"] == 4, str(snapshot["mapStations"]))
        checks.add("station_labels_abcd", snapshot["stationLabels"] == ["A", "B", "C", "D"],
                   json.dumps(snapshot["stationLabels"], ensure_ascii=False))
        checks.add("home_marker", snapshot["homeMarkers"] == 1)
        checks.add("robot_marker", snapshot["robotMarkers"] == 1)
        robot_xy = translate_pair(snapshot["robotTransform"])
        home_xy = translate_pair(snapshot["homeTransform"])
        checks.add("robot_at_home",
                   math.isfinite(robot_xy[0]) and math.isfinite(home_xy[0]) and
                   abs(robot_xy[0] - home_xy[0]) < 0.3 and abs(robot_xy[1] - home_xy[1]) < 0.3,
                   f"robot={snapshot['robotTransform']} home={snapshot['homeTransform']}")
        checks.add("inventory_counts_unobserved",
                   "已检查 0" in snapshot["inventoryCounts"] and "占用 0" in snapshot["inventoryCounts"]
                   and "空置 0" in snapshot["inventoryCounts"], snapshot["inventoryCounts"])
        checks.add("inventory_states_unknown_only", snapshot["slotStates"] == ["UNKNOWN"],
                   json.dumps(snapshot["slotStates"]))
        checks.add("inventory_unchecked", snapshot["slotChecked"] == ["false"],
                   json.dumps(snapshot["slotChecked"]))
        checks.add("camera_live_frame", snapshot["cameraVisible"] and "camera.jpg" in snapshot["cameraSrc"],
                   snapshot["cameraSrc"])
        checks.add("task_idle", snapshot["taskState"] == "待命", snapshot["taskState"])
        checks.add("no_active_station", snapshot["currentStation"] == "—", snapshot["currentStation"])
        checks.add("progress_zero", snapshot["progressStations"] == "0/4" and snapshot["progressSlots"] == "0/16",
                   f"{snapshot['progressStations']} {snapshot['progressSlots']}")
        checks.add("all_six_buttons_disabled",
                   all(snapshot["buttons"].get(button) is True for button in BUTTONS),
                   json.dumps(snapshot["buttons"]))
        checks.add("preflight_pass", pre.get("pass") == "true", str(pre.get("pass")))
        checks.add("preflight_phase_a", pre.get("phaseA") == "STANDBY" and pre.get("phaseAReady") == "true",
                   f"{pre.get('phaseA')} ready={pre.get('phaseAReady')}")
        checks.add("preflight_w260", pre.get("w260") == "NOT_STARTED", str(pre.get("w260")))
        checks.add("preflight_arbiter", pre.get("arbiter") == "IDLE" and
                   pre.get("arbiterLease") == "false" and pre.get("arbiterArmed") == "false",
                   f"{pre.get('arbiter')} lease={pre.get('arbiterLease')} armed={pre.get('arbiterArmed')}")
        checks.add("preflight_r3", pre.get("r3Ready") == "true", str(pre.get("r3Ready")))
        checks.add("preflight_zero_goals", pre.get("goals") == "0", str(pre.get("goals")))
        checks.add("preflight_zero_velocity", float(pre.get("velocity") or 1) == 0.0, str(pre.get("velocity")))
        checks.add("preflight_map_digest", pre.get("mapDigest") == EXPECTED_DIGEST, str(pre.get("mapDigest")))
        checks.add("preflight_map_matches_reference", pre.get("mapMatches") == "true", str(pre.get("mapMatches")))
        checks.add("preflight_card_pass_badge", "PASS" in snapshot["preflightBadge"], snapshot["preflightBadge"])
        checks.add("preflight_text_phase_a", "STANDBY" in snapshot["preflightText"], snapshot["preflightText"][:200])

        # Screenshots of the real page.
        cdp.screenshot(out / "01-live-overview.png", full_page=True)
        checks.add("screenshot_overview", (out / "01-live-overview.png").is_file())
        checks.add("screenshot_map", screenshot_element(cdp, ".map-card", out / "02-live-map.png"))
        checks.add("screenshot_preflight", screenshot_element(cdp, ".preflight-card", out / "03-live-preflight.png"))

        # Live refresh: the status updated_at must advance while the page polls.
        first_live_at = cdp.evaluate("document.body.dataset.liveAt")
        time.sleep(2.6)
        second_live_at = cdp.evaluate("document.body.dataset.liveAt")
        checks.add("live_refresh", bool(first_live_at) and first_live_at != second_live_at,
                   f"{first_live_at} -> {second_live_at}")
        checks.add("live_refresh_keeps_run", cdp.evaluate("document.body.dataset.runId") == args.run_id)

        # API truth (same origin, separate from DOM).
        api_context = cdp.evaluate(
            "fetch('/api/s2/context', {cache:'no-store'}).then(r => r.json())",
            await_promise=True)
        api_status = cdp.evaluate(
            "fetch('/api/s2/status', {cache:'no-store'}).then(r => r.json())",
            await_promise=True)
        checks.add("api_context_live", api_context.get("evidence_level") == "LIVE" and
                   api_context.get("run_id") == args.run_id)
        checks.add("api_context_digest", api_context.get("map_digest") == EXPECTED_DIGEST)
        checks.add("api_context_no_fixture_fields",
                   "OFFLINE_FIXTURE" not in json.dumps(api_context, ensure_ascii=False))
        checks.add("api_status_live", api_status.get("evidence_level") == "LIVE" and
                   api_status.get("run_id") == args.run_id)
        checks.add("api_slots_unobserved",
                   len(api_status.get("inventory", {}).get("slots", [])) == 16 and
                   all(item.get("state") == "UNKNOWN" and not item.get("checked")
                       for item in api_status["inventory"]["slots"]))
        checks.add("api_robot_home",
                   abs(api_status["robot"]["pose"]["x_mm"]) <= 50 and
                   abs(api_status["robot"]["pose"]["y_mm"]) <= 50,
                   json.dumps(api_status["robot"]["pose"]))

        # Disconnect: no false success, no LIVE claim while offline.
        cdp.send("Network.emulateNetworkConditions", {
            "offline": True, "latency": 0, "downloadThroughput": 0, "uploadThroughput": 0,
        })
        cdp.wait_for("document.body.dataset.online === 'false'", timeout=10,
                     label="offline detected")
        offline = cdp.evaluate(SNAPSHOT_JS)
        checks.add("offline_connection_lost", offline["connection"] == "连接中断，正在重试",
                   offline["connection"])
        checks.add("offline_badge_not_live", "实时数据已中断" in offline["badge"], offline["badge"])
        checks.add("offline_buttons_disabled",
                   all(offline["buttons"].get(button) is True for button in BUTTONS),
                   json.dumps(offline["buttons"]))
        checks.add("offline_preflight_not_pass",
                   "PASS" not in offline["preflightBadge"] and
                   (offline["preflight"] or {}).get("pass") == "false" and
                   "断开前最后一次快照" in offline["preflightNote"],
                   f"{offline['preflightBadge']} | {(offline['preflightText'] or '')[-120:]}")
        checks.add("offline_no_false_success",
                   "已完成" not in offline["taskState"] and "已归档" not in offline["taskState"] and
                   offline["taskState"] == "待命", offline["taskState"])
        checks.add("offline_map_retained", offline["mapSlots"] == 16 and offline["slotCards"] == 16)
        cdp.screenshot(out / "04-live-disconnected.png", full_page=True)
        checks.add("screenshot_disconnected", (out / "04-live-disconnected.png").is_file())

        # Restore the network and verify recovery.
        cdp.send("Network.emulateNetworkConditions", {
            "offline": False, "latency": 0, "downloadThroughput": -1, "uploadThroughput": -1,
        })
        cdp.wait_for("document.body.dataset.online === 'true' && "
                     "document.querySelector('#evidence-badge')?.textContent.includes('LIVE')",
                     timeout=12, label="reconnect")
        recovered = cdp.evaluate(SNAPSHOT_JS)
        checks.add("reconnect_live", "LIVE" in recovered["badge"] and recovered["online"] == "true",
                   recovered["badge"])
        checks.add("reconnect_buttons_still_disabled",
                   all(recovered["buttons"].get(button) is True for button in BUTTONS))
        cdp.screenshot(out / "05-live-recovered.png", full_page=True)

        health = cdp.evaluate(
            "fetch('/api/s2/health', {cache:'no-store'}).then(r => r.json())",
            await_promise=True)
        post_paths = {
            path.split("POST ", 1)[1]
            for path in ((health.get("requests") or {}).get("by_path") or {})
            if path.startswith("POST ")
        }
        expected_probe_posts = {
            "/api/s2/preview", "/api/s2/confirm", "/api/s2/execute",
            "/api/s2/pause", "/api/s2/resume", "/api/s2/stop", "/api/s2/finish",
            "/api/s2/context",
        }
        checks.add("server_posts_only_probe_paths", post_paths <= expected_probe_posts,
                   json.dumps(sorted(post_paths)))

        # CDP network audit: no write method may have been sent by the page.
        methods = {}
        api_paths = {}
        for event in cdp.events:
            if event.get("method") != "Network.requestWillBeSent":
                continue
            request = event.get("params", {}).get("request", {})
            method = request.get("method", "?")
            url = request.get("url", "")
            methods[method] = methods.get(method, 0) + 1
            if "/api/s2/" in url:
                path = url.split("/api/s2/")[1].split("?")[0]
                api_paths[path] = api_paths.get(path, 0) + 1
        checks.add("network_no_posts", not any(key in methods for key in ("POST", "PUT", "PATCH", "DELETE")),
                   json.dumps(methods))
        checks.add("network_api_only_context_status", set(api_paths) <= {"context", "status", "health"},
                   json.dumps(api_paths))
    finally:
        if cdp is not None:
            cdp.close()
        chrome.close()

    document = {
        "schema": "w26715.s2.c1.chrome.1",
        "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "url": args.url,
        "run_id": args.run_id,
        "duration_s": round(time.time() - started, 2),
        "summary": checks.summary(),
        "checks": checks.items,
        "snapshot": snapshot,
        "recovered": recovered,
        "health_at_end": health,
        "screenshots": sorted(path.name for path in out.glob("*.png")),
        "declarations": {
            "gazebo_started_by_test": False,
            "ros2_started_by_test": False,
            "motion_commands_sent": False,
            "write_requests_sent": 0,
            "browser": "system Chrome headless via CDP",
        },
    }
    Path(args.json).parent.mkdir(parents=True, exist_ok=True)
    Path(args.json).write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"summary": document["summary"], "failed": checks.failed},
                     ensure_ascii=False, indent=2))
    return 0 if not checks.failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
