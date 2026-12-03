#!/usr/bin/env python3
"""Drive the C4 unified workbench in headless Chrome for the three-mode demo.

Runs on Windows Python (needs websocket-client) against the loopback
forwarder.  It performs the operator actions a human would in the page --
mode switches, teleop claims/keys/releases, AI goal selection and confirmation
-- while recording screenshots and a JSON verdict.  It never talks to ROS
or the backend directly; every effect goes through the page's own buttons.

Sequence (the documented integrated demo):
  1  wait for LIVE status        (PATROL)
  2  start patrol; wait moving   (obs_A1 -> obs_A2 leg)
  3  switch TELEOP mid-motion    (QUIESCING -> ... -> READY)
  4  keyboard claim + drive      (real velocity, then release)
  5  switch AI                   (authority transfer)
  6  pick observation stations, preview, start; wait arrival at obs_A1
  7  switch back PATROL          (AI leg canceled)
  8  resume patrol from the checkpoint; wait for obs_A1..obs_B2 and HOME
  9  optional: switch TELEOP again, drive briefly, release, back to PATROL
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

from cdp_client import CDP, Chrome

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

SNAPSHOT = r"""
(() => {
  const g = (id) => document.getElementById(id);
  const text = (id) => g(id) ? g(id).textContent.trim() : null;
  return {
    ready: document.readyState,
    connection: text("connection"),
    mode: text("mode-chip"),
    modeChip: g("mode-chip") ? g("mode-chip").dataset.mode : null,
    task: text("task-state"),
    authority: text("authority-chip"),
    run: text("run-id"),
    switchPhase: g("switch-banner") ? g("switch-banner").dataset.phase : null,
    switchHidden: g("switch-banner") ? g("switch-banner").hidden : null,
    patrolBadge: g("patrol-badge") ? g("patrol-badge").textContent.trim() : null,
    patrolProgress: text("patrol-progress-text"),
    teleopOwner: text("teleop-owner"),
    teleopVelocity: text("teleop-velocity"),
    aiBadge: g("ai-badge") ? g("ai-badge").textContent.trim() : null,
    goalRows: document.querySelectorAll("#ai-goals .goal-row").length,
    camera: g("camera-image") ? {hidden: g("camera-image").hidden,
                                 width: g("camera-image").naturalWidth} : null,
    mapCanvas: g("map-canvas") ? {width: g("map-canvas").width,
                                  height: g("map-canvas").height} : null,
    stationMarkers: document.querySelectorAll("#map-overlay [data-station-id]").length,
    slotMarkers: document.querySelectorAll("#map-overlay [data-slot-id]").length,
    robot: document.querySelectorAll("#map-overlay .robot-marker").length,
    logRows: document.querySelectorAll("#log-list li").length,
    stopText: g("stop-button") ? g("stop-button").textContent.trim() : null,
  };
})()
"""

FETCH_STATUS = r"""
(async () => {
  const response = await fetch('/api/w2/status', {cache: 'no-store'});
  const status = await response.json();
  return {
    run: status.run_id,
    mode: status.mode && status.mode.current,
    switchPhase: status.mode && status.mode.switch ? status.mode.switch.phase : null,
    switchBusy: status.mode && status.mode.switch ? status.mode.switch.busy : null,
    switchError: status.mode && status.mode.switch ? status.mode.switch.error : null,
    stopLatched: status.system && status.system.stop_latched,
    owner: status.robot && status.robot.owner,
    pose: status.robot && status.robot.pose,
    velocity: status.robot && status.robot.velocity,
    patrolState: status.patrol && status.patrol.state,
    patrolCompleted: status.patrol ? (status.patrol.completed || []) : [],
    patrolStations: status.patrol ? (status.patrol.stations || {}) : {},
    pauseRequested: status.patrol && status.patrol.pause_requested,
    aiPhase: status.ai && status.ai.phase,
    aiLegs: status.ai ? (status.ai.legs || []) : [],
    aiError: status.ai && status.ai.error,
    teleop: status.teleop,
    source: status.source,
    inventoryCounts: status.inventory && status.inventory.counts,
    inventorySlots: status.inventory ? (status.inventory.slots || []).length : 0,
  };
})()
"""


def to_windows(path: str) -> Path:
    match = re.match(r"^/mnt/([a-zA-Z])/(.*)$", path)
    if match:
        return Path(f"{match.group(1).upper()}:/{match.group(2)}")
    return Path(path)


def click(cdp: CDP, selector: str, timeout: float = 15.0) -> None:
    # The page re-renders from a 700 ms status poll, so a control can still be
    # disabled because the DOM has not caught up with the live state; and a
    # screenshot can leave the document scrolled, so the viewport rectangle
    # read now may be stale by the time the mouse event lands.  Re-read the
    # rectangle for every attempt and confirm the click actually hit the node
    # (a mis-aimed click on the map removes the teleop lease instead).
    deadline = time.monotonic() + timeout
    box = None
    while time.monotonic() < deadline:
        box = cdp.evaluate(r"""
        (() => {
          const node = document.querySelector(%r);
          if (!node) return null;
          node.scrollIntoView({block: 'center', inline: 'nearest'});
          const rect = node.getBoundingClientRect();
          return {x: rect.left + rect.width / 2, y: rect.top + rect.height / 2,
                  top: rect.top, left: rect.left, width: rect.width, height: rect.height,
                  vw: window.innerWidth, vh: window.innerHeight,
                  disabled: Boolean(node.disabled), hidden: Boolean(node.hidden)};
        })()
        """ % selector)
        if not box:
            time.sleep(0.25)
            continue
        if box.get("disabled") or box.get("hidden") or box.get("width", 0) <= 0:
            time.sleep(0.25)
            continue
        if not (0 <= box["x"] <= box.get("vw", 1e9) and 0 <= box["y"] <= box.get("vh", 1e9)):
            time.sleep(0.25)
            continue
        # A successfully clicked control may close its dialog (the mode-switch
        # and STOP confirms both do), after which the node has no layout box.
        # So remember which element sat under the point just *before* clicking;
        # that is the hit test, and it cannot be invalidated by the click.
        hit = cdp.evaluate(r"""
        (() => {
          const node = document.querySelector(%r);
          if (!node) return false;
          const el = document.elementFromPoint(%r, %r);
          return Boolean(el && (el === node || node.contains(el)));
        })()
        """ % (selector, box["x"], box["y"]))
        if not hit:
            time.sleep(0.25)
            continue
        cdp.mouse_click(box["x"], box["y"])
        return
    raise RuntimeError(f"cannot click {selector}: {box}")


class Demo:
    def __init__(self, cdp, shots, dest, evidence):
        self.cdp = cdp
        self.shots = shots
        self.dest = dest
        self.evidence = evidence
        self.rows = []
        self.shot_index = 0
        self.checks = {}
        self.switch_samples = []

    def record(self, label, **fields):
        row = {"label": label, "monotonic": time.monotonic(), **fields}
        self.rows.append(row)
        print(json.dumps({"step": label, **fields}, ensure_ascii=False), flush=True)

    def shot(self, name):
        self.shot_index += 1
        file = f"{self.shot_index:02d}-{name}.png"
        self.cdp.screenshot(self.shots / file)
        self.record("screenshot", file=file)
        return file

    def status(self):
        return self.cdp.evaluate(FETCH_STATUS, await_promise=True, timeout=15)

    def snapshot(self):
        return self.cdp.evaluate(SNAPSHOT)

    def wait_status(self, predicate, timeout, label, interval=0.6):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.status()
            if predicate(last):
                return last
            time.sleep(interval)
        raise TimeoutError(f"{label}: last={json.dumps(last, ensure_ascii=False)[:600]}")

    # ------------------------------------------------------------- actions --
    def switch_to(self, target, label):
        before = self.status()
        self.record("switch_request", target=target, from_mode=before.get("mode"),
                    patrol=before.get("patrolState"), owner=before.get("owner"))
        self.switch_samples.append({"label": label, "from": before.get("mode"), "to": target,
                                    "origin_patrol": before.get("patrolState"),
                                    "origin_owner": before.get("owner"),
                                    "requested_at": time.monotonic()})
        self.cdp.evaluate("""
        (() => {
          const tab = document.querySelector(`.mode-tab[data-mode=%r]`);
          if (!tab) throw new Error('mode tab missing');
          tab.click();
          return true;
        })()
        """ % target)
        self.cdp.wait_for("document.getElementById('switch-dialog').open === true",
                          timeout=6, label="switch dialog")
        self.shot(f"switch-dialog-{target.lower()}")
        click(self.cdp, "#switch-confirm")
        after = self.wait_status(lambda row: row.get("switchBusy") is False
                                 and row.get("mode") == target, 70,
                                 f"switch to {target}")
        # The page renders from its own 700 ms poll; wait until the visible
        # mode chip agrees before interacting with that mode's panel.
        self.cdp.wait_for(
            "document.getElementById('mode-chip') "
            f"&& document.getElementById('mode-chip').dataset.mode === {target!r}",
            timeout=10, label=f"mode chip {target}")
        self.record("switch_done", target=target, phase=after.get("switchPhase"),
                    mode=after.get("mode"))
        self.shot(f"after-switch-{target.lower()}")
        return after

    def wait_moving(self, timeout=150):
        return self.wait_status(
            lambda row: (row.get("velocity") or {}).get("linear") is not None
            and abs((row.get("velocity") or {}).get("linear") or 0) > 0.03, timeout,
            "robot moving")

    def claim_keyboard(self):
        click(self.cdp, "#teleop-claim-kb")
        row = self.wait_status(lambda r: bool((r.get("teleop") or {}).get("sessions")), 12,
                               "keyboard claim")
        self.record("teleop_claim", sessions=row["teleop"]["sessions"])
        self.shot("teleop-claimed")
        return row

    def hold_keys(self, code, seconds):
        self.cdp.send("Input.dispatchKeyEvent", {"type": "keyDown", "code": code, "key": "w",
                                                  "windowsVirtualKeyCode": 87})
        started = time.monotonic()
        samples = []
        moved = 0.0
        while time.monotonic() - started < seconds:
            status = self.status()
            velocity = status.get("velocity") or (status.get("robot") or {}).get("velocity") or {}
            samples.append({"t": round(time.monotonic() - started, 2),
                            "linear": (velocity or {}).get("linear")})
            time.sleep(0.25)
        self.cdp.send("Input.dispatchKeyEvent", {"type": "keyUp", "code": code, "key": "w",
                                                  "windowsVirtualKeyCode": 87})
        self.record("keyboard_hold", code=code, seconds=seconds,
                    max_linear=max([abs(row["linear"] or 0) for row in samples] or [0]))
        return samples

    def release_teleop(self):
        click(self.cdp, "#teleop-release")
        self.wait_status(lambda r: not ((r.get("teleop") or {}).get("sessions") or {}), 14,
                         "teleop release")
        self.shot("teleop-released")

    def wait_ui(self, predicate, timeout, label, interval=0.4):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.snapshot()
            if predicate(last):
                return last
            time.sleep(interval)
        raise TimeoutError(f"{label}: last={json.dumps(last, ensure_ascii=False)[:400]}")

    def request_switch(self, target):
        """Open and confirm a mode switch without waiting for it to finish.

        Used only to race STOP against a switch already in flight; switch_to()
        is the normal path that waits for the coordinator's READY."""
        self.cdp.evaluate("""
        (() => {
          const tab = document.querySelector(`.mode-tab[data-mode=%r]`);
          if (!tab) throw new Error('mode tab missing');
          tab.click();
          return true;
        })()
        """ % target)
        self.cdp.wait_for("document.getElementById('switch-dialog').open === true",
                          timeout=6, label="switch dialog")
        click(self.cdp, "#switch-confirm")
        time.sleep(0.25)

    def press_stop(self):
        # STOP is its own dialog with its own confirmation; it must be reachable
        # while a switch is in flight (never gated on the mode bar).
        click(self.cdp, "#stop-button")
        self.cdp.wait_for("document.getElementById('stop-dialog').open === true",
                          timeout=6, label="stop dialog")
        click(self.cdp, "#stop-confirm")

    def no_motion_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            status = self.status()
            velocity = (status.get("robot") or {}).get("velocity") or {}
            if abs(velocity.get("linear") or 0) > 0.005 or abs(velocity.get("angular") or 0) > 0.005:
                return False
            time.sleep(0.2)
        return True

    def ai_clear(self):
        if not self.snapshot().get("goalRows"):
            return
        click(self.cdp, "#ai-clear")

    def ai_note_text(self):
        return self.cdp.evaluate(
            "(() => { const n = document.getElementById('ai-note');"
            " return n && !n.hidden ? n.textContent : ''; })()")

    def goal_rows_text(self):
        return self.cdp.evaluate(
            "[...document.querySelectorAll('#ai-goals .goal-row span')].map(n => n.textContent)")

    def click_rack_button(self, rack_id):
        # The inventory panel's rack heading carries a 巡检此货架 button; match the
        # rack by its heading text rather than by DOM order.
        found = self.cdp.evaluate(r"""
        (() => {
          for (const card of document.querySelectorAll('.rack-group')) {
            const h = card.querySelector('h3');
            if (h && h.textContent.startsWith(%r)) {
              const button = card.querySelector('button');
              if (!button) return false;
              button.scrollIntoView({block: 'center'});
              button.click();
              return true;
            }
          }
          return false;
        })()
        """ % rack_id)
        if not found:
            raise RuntimeError(f"rack card {rack_id} not found")
        time.sleep(0.5)

    def click_slot_marker(self, slot_id):
        # %r of a str is Python-style ('A1-L1-C1'), which is invalid inside a JS
        # attribute selector; json.dumps gives the double-quoted literal JS wants.
        found = self.cdp.evaluate("""
        (() => {
          const node = document.querySelector('[data-slot-id=' + %s + ']');
          if (!node) return false;
          node.dispatchEvent(new MouseEvent('click', {bubbles: true, cancelable: true}));
          return true;
        })()
        """ % json.dumps(slot_id))
        if not found:
            raise RuntimeError(f"slot marker {slot_id} not found")
        time.sleep(0.5)

    def region_notice(self):
        # Drawing mode is visual-only; the page must say so rather than imply a
        # region task exists.  Check the click shows that notice.
        self.cdp.evaluate("document.getElementById('region-draw').click()")
        time.sleep(0.4)
        text = self.cdp.evaluate(
            "(() => { const t = document.getElementById('toast');"
            " return t && !t.hidden ? t.textContent : ''; })()")
        self.cdp.evaluate("document.getElementById('region-draw').click()")
        self.record("region_notice", text=text)
        return bool(text and "区域" in text)

    def ai_add_all_stations(self):
        click(self.cdp, "#ai-add-station")
        time.sleep(0.4)
        snap = self.snapshot()
        self.record("ai_goals", rows=snap.get("goalRows"))
        self.shot("ai-goals")

    def ai_preview(self):
        click(self.cdp, "#ai-preview")
        # The preview answer renders into #ai-note; wait until it reports a plan
        # or an error instead of the always-true phase check.
        self.cdp.wait_for(
            "(() => { const n = document.getElementById('ai-note');"
            " return n && !n.hidden && /预览|失败/.test(n.textContent); })()",
            timeout=90, label="ai preview note")
        row = self.status()
        self.shot("ai-preview")
        return row

    def ai_start(self):
        click(self.cdp, "#ai-start")
        self.wait_status(lambda r: r.get("aiPhase") in ("RUNNING", "COMPLETED", "FAILED"), 60,
                         "ai run started")
        self.shot("ai-running")


def run(demo, args):
    cdp = demo.cdp
    cdp.wait_for("document.querySelector('#connection') && "
                 "document.querySelector('#connection').textContent.includes('实时连接')",
                 timeout=45, label="live label")
    # Wait for a *complete* first snapshot: the page's very first fetch can land
    # before the backend has its mode/patrol fields, and a switch record taken
    # from that snapshot would say "from PATROL (unknown state)".
    demo.wait_status(lambda r: r.get("run") and r.get("mode") and r.get("patrolState") is not None,
                     45, "live status")
    demo.shot("boot")
    snap = demo.snapshot()
    demo.checks["map_rendered"] = bool(snap.get("mapCanvas") and snap["mapCanvas"]["width"] > 0)
    demo.checks["stations_on_map"] = (snap.get("stationMarkers") or 0) >= 4
    demo.checks["camera_live"] = bool(snap.get("camera") and snap["camera"]["width"] > 0)
    demo.checks["mode_patrol"] = snap.get("modeChip") == "PATROL"

    # A -> moving ----------------------------------------------------------
    click(cdp, "#patrol-start")
    demo.record("patrol_start")
    moving = demo.wait_moving(240)
    demo.checks["patrol_moving"] = True
    demo.shot("patrol-moving")

    # A -> B mid-motion ----------------------------------------------------
    after = demo.switch_to("TELEOP", "auto-to-teleop")
    demo.checks["switch_patrol_teleop"] = after.get("mode") == "TELEOP"
    demo.checks["stop_cleared_after_switch"] = not after.get("stopLatched")
    demo.claim_keyboard()
    pose0 = demo.status().get("pose")
    demo.hold_keys("KeyW", 3.0)
    pose1 = demo.status().get("pose")
    if pose0 and pose1:
        moved = ((pose1["x_mm"] - pose0["x_mm"]) ** 2 + (pose1["y_mm"] - pose0["y_mm"]) ** 2) ** 0.5
        demo.checks["teleop_real_motion"] = moved >= 40
        demo.record("teleop_motion", moved_mm=round(moved, 1))
    demo.release_teleop()

    # B -> C ---------------------------------------------------------------
    after = demo.switch_to("AI", "teleop-to-ai")
    demo.checks["switch_teleop_ai"] = after.get("mode") == "AI"
    demo.ai_add_all_stations()
    demo.ai_preview()
    demo.ai_start()
    # Wait for a *completed* leg (or the whole task), never for the merely
    # present `legs` list: the task starts with `legs: []` and the first entry
    # appears while the robot is still moving.
    arrived = demo.wait_status(
        lambda r: r.get("aiPhase") in ("COMPLETED", "FAILED", "CANCELED", "IDLE")
        or any(leg.get("ok") for leg in (r.get("aiLegs") or [])), 420, "ai first leg")
    demo.record("ai_result", phase=arrived.get("aiPhase"), legs=arrived.get("aiLegs"))
    demo.checks["ai_leg_executed"] = any(leg.get("ok") for leg in (arrived.get("aiLegs") or [])) \
        or arrived.get("aiPhase") == "COMPLETED"
    demo.shot("ai-arrived")

    # C -> A ---------------------------------------------------------------
    after = demo.switch_to("PATROL", "ai-to-patrol")
    demo.checks["switch_ai_patrol"] = after.get("mode") == "PATROL"
    demo.checks["ai_canceled_on_switch"] = (after.get("aiPhase") in
                                            ("CANCELED", "COMPLETED", "IDLE", "FAILED"))
    demo.record("patrol_after_switch", state=after.get("patrolState"),
                pause=after.get("pauseRequested"))

    # resume remaining stations ---------------------------------------------
    ready = demo.wait_status(
        lambda r: r.get("patrolState") == "PAUSED" and r.get("pauseRequested"), 30,
        "patrol pause settled")
    click(cdp, "#patrol-resume")
    demo.record("patrol_resume")
    done = demo.wait_status(
        lambda r: r.get("patrolState") in ("COMPLETED", "INCOMPLETE", "FAILED", "STOPPED")
        and (r.get("patrolCompleted") or []), 1500, "patrol finished", interval=2.0)
    demo.record("patrol_result", state=done.get("patrolState"),
                completed=done.get("patrolCompleted"), stations=done.get("patrolStations"))
    demo.checks["patrol_resumed_after_switch"] = len(done.get("patrolCompleted") or []) >= 1
    demo.checks["patrol_all_stations"] = len(done.get("patrolCompleted") or []) >= 4
    demo.checks["patrol_home_reached"] = done.get("patrolState") in ("COMPLETED",)
    demo.checks["inventory_archived"] = (done.get("inventorySlots") or 0) >= 16 \
        and bool(done.get("inventoryCounts"))
    demo.record("inventory", counts=done.get("inventoryCounts"),
                slots=done.get("inventorySlots"))
    demo.shot("patrol-finished")

    # PATROL -> AI -> TELEOP -> AI -> PATROL, stationary ---------------------
    # The first half covered A->B, B->C, C->A.  This half covers the remaining
    # combinations A->C and C->B (plus B->C and C->A again) so all six are real.
    after = demo.switch_to("AI", "patrol-to-ai-2")
    demo.checks["switch_patrol_ai"] = after.get("mode") == "AI"
    demo.checks["switch_patrol_ai_keeps_checkpoint"] = (
        after.get("patrolState") in ("COMPLETED", "PAUSED")
        and len(after.get("patrolCompleted") or []) >= 4)

    # Mode C rack/slot selection: click a rack's "巡检此货架" button, which queues
    # one inspection goal per slot; a slot-typed row must appear in the list.
    demo.ai_clear()
    demo.click_rack_button("A1")
    rows = demo.goal_rows_text()
    demo.record("rack_goals", rows=rows)
    demo.checks["ai_rack_selection"] = any("货位 A1-" in row for row in rows)
    demo.ai_clear()
    demo.click_slot_marker("A1-L1-C1")
    rows = demo.goal_rows_text()
    demo.record("slot_goals", rows=rows)
    demo.checks["ai_slot_selection"] = any("A1-L1-C1" in row for row in rows)
    demo.checks["ai_region_honest"] = demo.region_notice()

    # Execute the slot goal for real: preview must show a plan, then the first
    # leg must reach a terminal SUCCEEDED status through the operator.
    preview = demo.ai_preview()
    note = demo.ai_note_text()
    demo.record("slot_preview", note=note)
    demo.checks["ai_slot_preview"] = "预览" in (note or "")
    if demo.checks["ai_slot_preview"]:
        demo.ai_start()
        done = demo.wait_status(
            lambda r: any(leg.get("ok") for leg in (r.get("aiLegs") or []))
            or r.get("aiPhase") in ("COMPLETED", "FAILED"), 420, "slot ai leg")
        demo.record("slot_result", phase=done.get("aiPhase"), legs=done.get("aiLegs"))
        demo.checks["ai_slot_executed"] = any(leg.get("ok") for leg in (done.get("aiLegs") or []))
    after = demo.switch_to("TELEOP", "ai-to-teleop")
    demo.checks["switch_ai_teleop"] = after.get("mode") == "TELEOP"

    # second teleop round, stationary ----------------------------------------
    demo.claim_keyboard()
    pose0 = demo.status().get("pose")
    demo.hold_keys("KeyS", 2.0)
    pose1 = demo.status().get("pose")
    if pose0 and pose1:
        moved = ((pose1["x_mm"] - pose0["x_mm"]) ** 2 + (pose1["y_mm"] - pose0["y_mm"]) ** 2) ** 0.5
        demo.checks["teleop_second_round_motion"] = moved >= 20
    demo.release_teleop()
    after = demo.switch_to("AI", "teleop-to-ai-2")
    demo.checks["switch_teleop_ai_2"] = after.get("mode") == "AI"

    # Network loss: the page must degrade to 断线 and recover to 实时连接 on its
    # own.  CDP offline emulation is a real browser network condition, not a
    # mocked fetch.
    demo.cdp.send("Network.enable")
    demo.cdp.send("Network.emulateNetworkConditions", {"offline": True, "latency": 0,
                                                       "downloadThroughput": 0,
                                                       "uploadThroughput": 0})
    degraded = demo.wait_ui(lambda snap: "中断" in (snap.get("connection") or ""), 20,
                            "connection degraded")
    demo.record("network_lost", connection=degraded.get("connection"))
    demo.shot("network-lost")
    demo.cdp.send("Network.emulateNetworkConditions", {"offline": False, "latency": 0,
                                                       "downloadThroughput": -1,
                                                       "uploadThroughput": -1})
    recovered = demo.wait_ui(lambda snap: "实时连接" in (snap.get("connection") or ""), 30,
                             "connection recovered")
    demo.record("network_recovered", connection=recovered.get("connection"))
    demo.checks["network_loss_recovery"] = True

    # Back to PATROL: the ordinary path, still without STOP latched.
    demo.switch_to("PATROL", "back-to-patrol")
    final = demo.snapshot()
    demo.shot("final")
    demo.checks["mode_bar_always_visible"] = final.get("modeChip") == "PATROL"

    # STOP vs switch, LAST because STOP latches for the rest of the run: request
    # a switch, press STOP while the coordinator is still in flight, and require
    # that STOP wins and no switch reports READY afterwards.
    demo.request_switch("TELEOP")
    demo.press_stop()
    race = demo.wait_status(lambda r: r.get("stopLatched") is True, 15, "stop latched in race")
    demo.record("stop_race", stop=race.get("stopLatched"), mode=race.get("mode"),
                phase=race.get("switchPhase"), error=race.get("switchError"))
    demo.checks["stop_beats_switch"] = bool(race.get("stopLatched"))
    demo.checks["stop_race_no_fake_ready"] = race.get("mode") != "TELEOP"
    demo.shot("stop-race")
    # Give a late coordinator step the chance to violate this, then look again.
    time.sleep(3.0)
    after_race = demo.status()
    demo.record("stop_race_after", stop=after_race.get("stopLatched"),
                mode=after_race.get("mode"), phase=after_race.get("switchPhase"))
    demo.checks["stop_stays_latched"] = bool(after_race.get("stopLatched"))
    demo.checks["stop_race_never_ready"] = after_race.get("mode") != "TELEOP"
    demo.checks["stop_blocks_motion"] = demo.no_motion_for(2.0)
    return demo.checks


def main() -> int:
    # Windows Python defaults stdout to cp936 (gbk); every print() below carries
    # Chinese station and status text.  Emit UTF-8 so the redirected page.log
    # stays readable instead of turning into mojibake.
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8885/")
    parser.add_argument("--dest", required=True)
    parser.add_argument("--live", required=True,
                        help="live run directory (where control/finalize ends the stack)")
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--timeout", type=float, default=2400.0)
    args = parser.parse_args()
    dest = to_windows(args.dest)
    live = to_windows(args.live)
    evidence = to_windows(args.evidence)
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    chrome = None
    cdp = None
    result = {"url": args.url, "checks": {}, "rows": [], "screenshots": [], "error": None}
    try:
        chrome = Chrome(CHROME)
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, dest, evidence)
        result["checks"] = run(demo, args)
        result["rows"] = demo.rows
        result["switches"] = demo.switch_samples
        result["screenshots"] = sorted(path.name for path in shots.glob("*.png"))
        result["ok"] = bool(result["checks"]) and all(result["checks"].values())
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
            # Only the live directory's marker actually ends the stack; the
            # copy is for the archived evidence trail.
            (folder / "control" / "finalize").touch()
        except OSError:
            pass
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "checks": result["checks"]}, ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
