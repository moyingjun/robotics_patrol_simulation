#!/usr/bin/env python3
"""W2.67-15-S2-C5 comprehensive live acceptance.

One real Gazebo stack, one real Chrome page, all three modes and the delivered
Gamepad / AI modules:

  PATROL running -> first station DONE -> second station after resume
  A->B keyboard claim/drive/release, B->A checkpoint + resume (replanned)
  A->C while patrol is moving -> AI NL / region / random / cost order
  C->B and B->C -> confirmed goals retained across modes
  token-bound confirm -> preview -> AI execution (5 slots + HOME)
  C->A -> PATROL authority, checkpoint kept, AI stopped
  A->B -> browser Gamepad injection claim/deadman/drive/release
  network loss/recovery in TELEOP
  STOP during keyboard motion, latch stays, normal switch refused
  final pose near HOME (HOME reached by the AI task before the STOP test)

Every UI effect is a real page click/key/mouse/gamepad event; the driver never
talks to ROS.  Direct POST probes are labelled as such and are only the token
tamper and post-STOP switch refusals (they must not move the robot).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from page_c5 import Demo, click, CHROME, to_windows
from page_c5_core import resolve_live, switch_events
from cdp_client import CDP, Chrome

GAMEPAD_STUB = r"""
(() => {
  window.__c5Errors = [];
  window.__c5Posts = [];
  window.addEventListener('error', (event) => {
    window.__c5Errors.push(String(event.message || event.error || 'error'));
  });
  window.addEventListener('unhandledrejection', (event) => {
    window.__c5Errors.push('unhandled: ' + String(event.reason));
  });
  const originalFetch = window.fetch.bind(window);
  window.fetch = (input, init = {}) => {
    try {
      if (String(input).includes('/api/w2/ai') && init && init.body) {
        window.__c5Posts.push(JSON.parse(init.body));
      }
    } catch (error) { /* recorder must never break the page */ }
    return originalFetch(input, init);
  };
  const buttons = Array.from({ length: 7 }, () => ({ pressed: false, value: 0 }));
  const pad = {
    connected: false,
    axes: [0, 0, 0, 0],
    buttons,
    connect() {
      this.connected = true;
      window.dispatchEvent(new Event('gamepadconnected'));
    },
    disconnect() {
      this.connected = false;
      window.dispatchEvent(new Event('gamepaddisconnected'));
    },
    press(index, value = 1) {
      buttons[index].pressed = true;
      buttons[index].value = value;
    },
    release(index) {
      buttons[index].pressed = false;
      buttons[index].value = 0;
    },
    allUp() {
      for (const button of buttons) {
        button.pressed = false;
        button.value = 0;
      }
      this.axes.fill(0);
    },
  };
  window.__c5Gamepad = pad;
  navigator.getGamepads = () => (pad.connected ? [{
    id: 'C5 Virtual Standard Gamepad',
    index: 0,
    mapping: 'standard',
    connected: true,
    axes: pad.axes,
    buttons: pad.buttons,
  }] : []);
})()
"""

SNAPSHOT = r"""
(() => {
  const g = (id) => document.getElementById(id);
  const txt = (node) => node ? node.textContent.trim() : null;
  const ai = document.querySelector('#ai-task-host .c5-ai');
  const plan = ai ? ai.querySelector('.c5-plan') : null;
  const picked = ai ? ai.querySelector('.c5-picked') : null;
  const gate = ai ? [...ai.querySelectorAll('.c5-gate input[type=checkbox]')] : [];
  const gp = document.querySelector('#gamepad-panel .c5-gamepad');
  const gpRows = gp ? [...gp.querySelectorAll('.c5-gamepad__device')] : [];
  const region = document.querySelector('[data-c5-layer="region-selection"]');
  const outline = region ? region.querySelector('.c5-region-outline') : null;
  return {
    ready: document.readyState,
    connection: txt(g('connection')),
    focused: document.hasFocus(),
    mode: g('mode-chip') ? g('mode-chip').dataset.mode : null,
    modeText: txt(g('mode-chip')),
    patrolBadge: txt(g('patrol-badge')),
    patrolProgress: txt(g('patrol-progress-text')),
    aiBadge: txt(g('ai-badge')),
    goalRows: document.querySelectorAll('#ai-goals .goal-row').length,
    aiPanel: !!ai,
    aiPlanVisible: !!(plan && !plan.hidden),
    aiPlanRows: ai ? [...ai.querySelectorAll('.c5-goals li')].map(n => n.textContent.trim()) : [],
    aiOrderBadge: plan ? txt(plan.querySelector('.c5-plan-head .c5-badge')) : null,
    aiPickedRows: picked && !picked.hidden
      ? Math.max(0, picked.querySelectorAll('tr').length - 1) : 0,
    aiPanelText: ai ? ai.innerText.slice(0, 6000) : '',
    aiStatus: ai ? txt(ai.querySelector('.c5-status')) : null,
    regionMeta: ai ? txt(ai.querySelector('.c5-meta')) : null,
    regionLayerConnected: !!(region && region.isConnected),
    regionOutlinePoints: outline ? (outline.getAttribute('points') || '').length : 0,
    homeChecked: gate.length > 1 ? gate[1].checked : null,
    ackChecked: gate.length > 0 ? gate[0].checked : null,
    confirmDisabled: ai ? ai.querySelector('.c5-gate .c5-btn-primary')?.disabled : null,
    gpPanel: !!gp,
    gpSummary: gp ? txt(gp.querySelector('.c5-gamepad__summary')) : null,
    gpBrowserConnected: gpRows.length > 0 ? gpRows[0].dataset.connected : null,
    gpNotice: gp ? txt(gp.querySelector('.c5-gamepad__message')) : null,
    mapCanvas: g('map-canvas') ? {width: g('map-canvas').width, height: g('map-canvas').height} : null,
    camera: g('camera-image') ? {hidden: g('camera-image').hidden,
                                 width: g('camera-image').naturalWidth} : null,
    stationMarkers: document.querySelectorAll('#map-overlay [data-station-id]').length,
    slotMarkers: document.querySelectorAll('#map-overlay [data-slot-id]').length,
    robot: document.querySelectorAll('#map-overlay .robot-marker').length,
    modeTabs: document.querySelectorAll('.mode-tab').length,
    switchPhase: g('switch-banner') ? g('switch-banner').dataset.phase : null,
    errors: (window.__c5Errors || []).slice(-20),
  };
})()
"""

MAP_POINTS = r"""
(async () => {
  const response = await fetch('/api/w2/context', {cache: 'no-store'});
  const context = await response.json();
  const svg = document.getElementById('map-overlay');
  const rect = svg.getBoundingClientRect();
  const map = context.map;
  const res = map.resolution_mm;
  const x0 = map.origin_x_mm + 0.20 * map.width * res;
  const x1 = map.origin_x_mm + 0.52 * map.width * res;
  const y0 = map.origin_y_mm + 0.22 * map.height * res;
  const y1 = map.origin_y_mm + 0.55 * map.height * res;
  const point = (x, y) => ({
    x: rect.left + ((x - map.origin_x_mm) / (map.width * res)) * rect.width,
    y: rect.top + (1 - (y - map.origin_y_mm) / (map.height * res)) * rect.height,
  });
  return {a: point(x0, y0), b: point(x1, y1),
          mm: {x0, y0, x1, y1},
          rect: {left: rect.left, top: rect.top, width: rect.width, height: rect.height}};
})()
"""

HOME_CONTEXT = r"""
(async () => {
  const response = await fetch('/api/w2/context', {cache: 'no-store'});
  const context = await response.json();
  return context.home;
})()
"""


def wait_snap(demo: Demo, predicate, timeout, label):
    return demo.wait_ui(predicate, timeout, label)


def box_of(demo: Demo, selector: str):
    return demo.cdp.evaluate("""
    (() => {
      const node = document.querySelector(%s);
      if (!node) return null;
      node.scrollIntoView({block: 'center', inline: 'nearest'});
      const rect = node.getBoundingClientRect();
      return {x: rect.left + rect.width / 2, y: rect.top + rect.height / 2,
              disabled: Boolean(node.disabled), hidden: Boolean(node.hidden),
              width: rect.width, height: rect.height};
    })()
    """ % json.dumps(selector))


def click_text(demo: Demo, selector: str, text: str, timeout: float = 20.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = demo.cdp.evaluate("""
        (() => {
          const rows = [...document.querySelectorAll(%s)];
          const node = rows.find(row => row.textContent.trim().includes(%s));
          if (!node) return null;
          node.scrollIntoView({block: 'center', inline: 'nearest'});
          const rect = node.getBoundingClientRect();
          return {x: rect.left + rect.width / 2, y: rect.top + rect.height / 2,
                  disabled: Boolean(node.disabled), hidden: Boolean(node.hidden),
                  width: rect.width, height: rect.height};
        })()
        """ % (json.dumps(selector), json.dumps(text)))
        if last and not last.get("disabled") and not last.get("hidden") and last.get("width", 0) > 0:
            demo.cdp.mouse_click(last["x"], last["y"])
            return last
        time.sleep(0.25)
    raise TimeoutError(f"text button not found/enabled: {selector} / {text}; last={last}")


def fill_box(demo: Demo, box, text: str):
    demo.cdp.mouse_click(box["x"], box["y"])
    cdp = demo.cdp
    cdp.send("Input.dispatchKeyEvent", {"type": "keyDown", "modifiers": 2,
                                        "code": "KeyA", "key": "a", "windowsVirtualKeyCode": 65})
    cdp.send("Input.dispatchKeyEvent", {"type": "keyUp", "modifiers": 2,
                                        "code": "KeyA", "key": "a", "windowsVirtualKeyCode": 65})
    cdp.send("Input.dispatchKeyEvent", {"type": "keyDown", "code": "Backspace",
                                        "key": "Backspace", "windowsVirtualKeyCode": 8})
    cdp.send("Input.dispatchKeyEvent", {"type": "keyUp", "code": "Backspace",
                                        "key": "Backspace", "windowsVirtualKeyCode": 8})
    cdp.send("Input.insertText", {"text": text})
    time.sleep(0.25)


def fill_selector(demo: Demo, selector: str, text: str):
    deadline = time.monotonic() + 10
    box = None
    while time.monotonic() < deadline:
        box = box_of(demo, selector)
        if box and box.get("width", 0) > 0:
            break
        time.sleep(0.2)
    if not box:
        raise TimeoutError(f"input missing: {selector}")
    fill_box(demo, box, text)


def fill_by_aria(demo: Demo, label: str, text: str):
    box = demo.cdp.evaluate("""
    (() => {
      const node = [...document.querySelectorAll('.c5-input-num')].find(
        row => (row.getAttribute('aria-label') || '').includes(%s));
      if (!node) return null;
      node.scrollIntoView({block: 'center'});
      const rect = node.getBoundingClientRect();
      return {x: rect.left + rect.width / 2, y: rect.top + rect.height / 2, width: rect.width};
    })()
    """ % json.dumps(label))
    if not box:
        raise TimeoutError(f"aria input missing: {label}")
    fill_box(demo, box, text)


def click_checkbox(demo: Demo, index: int, checked: bool):
    box = demo.cdp.evaluate("""
    (() => {
      const rows = [...document.querySelectorAll('.c5-gate input[type=checkbox]')];
      const node = rows[%d];
      if (!node) return null;
      node.scrollIntoView({block: 'center'});
      const rect = node.getBoundingClientRect();
      return {x: rect.left + rect.width / 2, y: rect.top + rect.height / 2,
              checked: node.checked};
    })()
    """ % index)
    if not box:
        raise TimeoutError(f"checkbox {index} missing")
    if bool(box["checked"]) != checked:
        demo.cdp.mouse_click(box["x"], box["y"])
        time.sleep(0.2)


def latest_preview(live: Path):
    files = sorted(live.glob("preview-*.json"), key=lambda path: path.stat().st_mtime)
    if not files:
        return None
    try:
        return json.loads(files[-1].read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def read_w2_state(live: Path):
    try:
        return json.loads((live / "control" / "w2_state.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def run(demo: Demo, live: Path):
    cdp = demo.cdp
    demo.snapshot = lambda: cdp.evaluate(SNAPSHOT)
    cdp.wait_for("document.querySelector('#connection') && "
                 "document.querySelector('#connection').textContent.includes('实时连接')",
                 timeout=90, label="live label")
    demo.wait_status(lambda r: r.get("run") and r.get("mode")
                     and r.get("patrolState") is not None, 90, "live status")
    boot = demo.snapshot()
    demo.checks["page_live"] = "实时连接" in (boot.get("connection") or "")
    demo.checks["map_rendered"] = bool(boot.get("mapCanvas") and boot["mapCanvas"]["width"] > 0)
    demo.checks["stations_on_map"] = (boot.get("stationMarkers") or 0) >= 4
    demo.checks["slots_on_map"] = (boot.get("slotMarkers") or 0) >= 8
    demo.checks["camera_live"] = bool(boot.get("camera") and boot["camera"]["width"] > 0)
    demo.checks["robot_on_map"] = (boot.get("robot") or 0) >= 1
    demo.checks["ai_panel_mounted"] = bool(boot.get("aiPanel"))
    demo.checks["gamepad_panel_mounted"] = bool(boot.get("gpPanel"))
    demo.checks["three_mode_tabs"] = boot.get("modeTabs") == 3
    demo.checks["page_focused"] = bool(boot.get("focused"))
    demo.checks["no_page_errors_boot"] = not boot.get("errors")
    demo.record("boot", connection=boot.get("connection"), mode=boot.get("mode"),
                aiPanel=boot.get("aiPanel"), gamepad=boot.get("gpPanel"),
                focused=boot.get("focused"))
    demo.record("live_dir", path=str(live), is_dir=live.is_dir(),
                events_file=(live / "control" / "switch-events.jsonl").is_file(),
                previews=len(list(live.glob("preview-*.json"))))
    demo.shot("boot-three-mode")

    # ---------------------------------------------------------- PATROL run --
    click(cdp, "#patrol-start")
    demo.record("patrol_start")
    demo.wait_moving(300)
    demo.shot("patrol-moving")
    first = demo.wait_status(lambda r: len(r.get("patrolCompleted") or []) >= 1, 1200,
                             "first patrol station", interval=2.0)
    completed_before = list(first.get("patrolCompleted") or [])
    demo.record("patrol_first_station", completed=completed_before,
                stations=first.get("patrolStations"), state=first.get("patrolState"))
    demo.checks["patrol_first_station"] = len(completed_before) >= 1
    demo.shot("patrol-first-station")

    # ------------------------------------------- A->B keyboard -> B->A ------
    after_b = demo.switch_to("TELEOP", "patrol-to-teleop")
    demo.checks["switch_a_to_b"] = after_b.get("mode") == "TELEOP"
    demo.checks["a_to_b_pauses_patrol"] = after_b.get("patrolState") == "PAUSED"
    demo.checks["a_to_b_keeps_checkpoint"] = completed_before == list(
        after_b.get("patrolCompleted") or [])
    events_ab = switch_events(live, "PATROL", "TELEOP")
    names_ab = [row.get("event") for row in events_ab]
    demo.record("events_a_to_b", events=names_ab)
    demo.checks["a_to_b_protocol"] = all(name in names_ab for name in (
        "requested", "quiescing", "patrol_paused", "settling", "settled",
        "authority_transferred", "ready"))

    demo.claim_keyboard()
    pose0 = demo.status().get("pose")
    samples = demo.hold_keys("KeyW", 2.5)
    pose1 = demo.status().get("pose")
    moved = 0.0
    if pose0 and pose1:
        moved = ((pose1["x_mm"] - pose0["x_mm"]) ** 2
                 + (pose1["y_mm"] - pose0["y_mm"]) ** 2) ** 0.5
    max_linear = max([abs((row.get("linear") or 0)) for row in samples] or [0])
    demo.record("keyboard_motion", moved_mm=round(moved, 1), max_linear=max_linear)
    demo.checks["keyboard_motion_real"] = moved >= 40 and max_linear > 0.05
    demo.release_teleop()
    after_a = demo.switch_to("PATROL", "teleop-to-patrol")
    demo.checks["switch_b_to_a"] = after_a.get("mode") == "PATROL"
    demo.checks["b_to_a_waits_resume"] = (
        after_a.get("patrolState") == "PAUSED" and bool(after_a.get("pauseRequested")))
    demo.checks["b_to_a_keeps_checkpoint"] = set(completed_before) <= set(
        after_a.get("patrolCompleted") or [])
    events_ba = switch_events(live, "TELEOP", "PATROL")
    names_ba = [row.get("event") for row in events_ba]
    demo.record("events_b_to_a", events=names_ba)
    demo.checks["b_to_a_protocol"] = all(name in names_ba for name in (
        "requested", "quiescing", "teleop_released", "settling", "settled",
        "authority_transferred", "ready"))
    demo.shot("after-b-to-a")

    # Resume: the moved pose must start a fresh preview, not the stale route.
    pose_at_resume = demo.status().get("pose")
    previews_before = {path.name for path in live.glob("preview-*.json")}
    click(cdp, "#patrol-resume")
    demo.record("patrol_resume", pose=pose_at_resume)
    demo.wait_status(lambda r: r.get("patrolState") == "RUNNING", 60, "patrol resumed")
    second = demo.wait_status(
        lambda r: len(r.get("patrolCompleted") or []) > len(completed_before)
        or r.get("patrolState") in ("COMPLETED", "INCOMPLETE", "FAILED", "STOPPED"),
        1200, "patrol resumed progress", interval=2.0)
    completed_after = list(second.get("patrolCompleted") or [])
    demo.record("patrol_after_resume", state=second.get("patrolState"),
                completed=completed_after, stations=second.get("patrolStations"))
    demo.checks["resume_progressed"] = (len(completed_after) > len(completed_before)
                                        or second.get("patrolState") == "COMPLETED")
    demo.checks["completed_no_duplicates"] = len(completed_after) == len(set(completed_after))
    demo.checks["completed_kept_after_resume"] = all(
        name in completed_after for name in completed_before)
    preview = None
    for _ in range(80):
        fresh = [path for path in live.glob("preview-*.json")
                 if path.name not in previews_before]
        if fresh:
            try:
                # The patrol can already be planning its next route leg while
                # this loop runs; the resume replan is the first preview written
                # after the click, not whichever file the directory lists first.
                first = min(fresh, key=lambda path: path.stat().st_mtime)
                preview = json.loads(first.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                preview = None
            if preview and preview.get("start_pose"):
                break
        time.sleep(0.5)
    if preview and pose_at_resume:
        start = preview.get("start_pose") or {}
        distance = ((start.get("x", 0) * 1000 - pose_at_resume["x_mm"]) ** 2
                    + (start.get("y", 0) * 1000 - pose_at_resume["y_mm"]) ** 2) ** 0.5
        demo.record("resume_replan", plan_id=preview.get("plan_id"),
                    start_pose=start, pose=pose_at_resume, distance_mm=round(distance, 1))
        demo.checks["resume_replanned_from_current_pose"] = distance <= 150
    else:
        demo.checks["resume_replanned_from_current_pose"] = False
    demo.shot("patrol-resumed")

    # ------------------------------------------------------- A->C AI -------
    checkpoint_before_c = set(demo.status().get("patrolCompleted") or [])
    after_c = demo.switch_to("AI", "patrol-to-ai")
    demo.checks["switch_a_to_c"] = after_c.get("mode") == "AI"
    demo.checks["a_to_c_keeps_checkpoint"] = checkpoint_before_c <= set(
        after_c.get("patrolCompleted") or [])
    ai0 = demo.snapshot()
    demo.checks["ai_panel_live_after_switch"] = bool(ai0.get("aiPanel"))
    demo.checks["ai_panel_initially_no_plan"] = ai0.get("aiPlanVisible") is False
    demo.shot("ai-mode")

    # Natural-language plan (exact Chinese sentence, home parsed too).
    fill_selector(demo, "#c5-nl", "巡检 A1、B1 观察站，完成后返回 HOME")
    click_text(demo, ".c5-btn", "解析")
    nl = wait_snap(demo, lambda s: s.get("aiPlanVisible")
                   and len(s.get("aiPlanRows") or []) == 2, 180, "AI NL plan")
    demo.record("ai_nl_plan", rows=nl.get("aiPlanRows"), order=nl.get("aiOrderBadge"),
                home=nl.get("homeChecked"), text=(nl.get("aiPanelText") or "")[:400])
    demo.checks["ai_nl_parse_plan"] = len(nl.get("aiPlanRows") or []) == 2
    demo.checks["ai_nl_home_parsed"] = nl.get("homeChecked") is True
    demo.checks["ai_nl_cost_measured"] = "实测" in (nl.get("aiOrderBadge") or "")
    nl_text = nl.get("aiPanelText") or ""
    demo.checks["ai_nl_map_evidence"] = (
        ("路径证据" in nl_text or "路径与证据" in nl_text)
        and "ComputePathToPose" in nl_text)
    demo.shot("ai-nl-plan")

    # Rectangle region on the real map; the layer must be visible (regression:
    # MapView.setContext used to detach it) and compiled by P3.
    click_text(demo, ".c5-btn", "矩形选区")
    points = cdp.evaluate(MAP_POINTS, await_promise=True, timeout=20)
    cdp.mouse_drag(points["a"]["x"], points["a"]["y"], points["b"]["x"], points["b"]["y"],
                   steps=10)
    drawn = wait_snap(demo, lambda s: s.get("regionLayerConnected")
                      and (s.get("regionOutlinePoints") or 0) > 0
                      and "顶点" in (s.get("regionMeta") or ""), 30, "region drawn")
    demo.record("ai_region_drawn", meta=drawn.get("regionMeta"),
                points=drawn.get("regionOutlinePoints"), mm=points.get("mm"))
    demo.checks["ai_region_layer_visible"] = bool(drawn.get("regionLayerConnected"))
    demo.checks["ai_region_outline_drawn"] = (drawn.get("regionOutlinePoints") or 0) > 0
    demo.checks["ai_region_rect_vertices"] = "4 顶点" in (drawn.get("regionMeta") or "")
    demo.shot("ai-region-drawn")
    click_text(demo, ".c5-btn", "生成区域任务")
    region = wait_snap(demo, lambda s: s.get("aiPlanVisible")
                       and len(s.get("aiPlanRows") or []) >= 1, 300, "AI region plan")
    demo.record("ai_region_plan", rows=region.get("aiPlanRows"),
                order=region.get("aiOrderBadge"), meta=region.get("regionMeta"))
    demo.checks["ai_region_plan_goals"] = len(region.get("aiPlanRows") or []) >= 1
    demo.checks["ai_region_cost_measured"] = "实测" in (region.get("aiOrderBadge") or "")
    demo.shot("ai-region-plan")

    # Random sampling with a fixed seed; HOME on before planning so the token
    # binds return_home=true.
    click_checkbox(demo, 1, True)
    fill_by_aria(demo, "抽检数量", "5")
    fill_by_aria(demo, "随机种子", "1234")
    click_text(demo, ".c5-btn", "开始抽检")
    random = wait_snap(demo, lambda s: s.get("aiPickedRows") == 5
                       and len(s.get("aiPlanRows") or []) >= 5, 180, "AI random plan")
    demo.record("ai_random_plan", picked=random.get("aiPickedRows"),
                rows=random.get("aiPlanRows"), order=random.get("aiOrderBadge"),
                home=random.get("homeChecked"), text=(random.get("aiPanelText") or "")[:600])
    demo.checks["ai_random_five_picked"] = random.get("aiPickedRows") == 5
    demo.checks["ai_random_seed_echo"] = "1234" in (random.get("aiPanelText") or "")
    demo.checks["ai_random_cost_measured"] = "实测" in (random.get("aiOrderBadge") or "")
    demo.checks["ai_random_home_on"] = random.get("homeChecked") is True
    demo.shot("ai-random-plan")

    # Human gate -> core goal list.
    click_checkbox(demo, 0, True)
    click_text(demo, ".c5-btn", "确认目标")
    confirmed = wait_snap(demo, lambda s: s.get("goalRows") == 5, 60, "AI confirm to core")
    demo.record("ai_confirmed", goals=confirmed.get("goalRows"),
                status=confirmed.get("aiStatus"))
    demo.checks["ai_confirm_token_to_core"] = confirmed.get("goalRows") == 5
    demo.shot("ai-confirmed")

    # Preview first leg: the recorded request must carry the token and source.
    click(cdp, "#ai-preview")
    cdp.wait_for(
        "(() => { const n = document.getElementById('ai-note');"
        " return n && !n.hidden && /预览|失败/.test(n.textContent); })()",
        timeout=180, label="ai preview note")
    demo.record("ai_preview_note", note=demo.ai_note_text())
    preview_posts = cdp.evaluate(
        "[...window.__c5Posts].filter(p => p && p.op === 'preview')")
    last_preview = (preview_posts or [{}])[-1]
    demo.checks["ai_preview_has_token"] = bool(last_preview.get("confirm_token"))
    demo.checks["ai_preview_has_source"] = bool(last_preview.get("source"))
    demo.record("ai_preview_post", goals=len(last_preview.get("goals") or []),
                source=last_preview.get("source"),
                token=bool(last_preview.get("confirm_token")))
    tamper = cdp.evaluate("""
    (async () => {
      const posts = (window.__c5Posts || []).filter(
        p => p && p.op === 'preview' && p.confirm_token);
      const last = posts[posts.length - 1];
      if (!last) return {error: 'no token-bearing preview post'};
      const body = {...last, op: 'start',
                    goals: [...(last.goals || []),
                            {kind: 'station', id: 'view:obs_A1'}]};
      const response = await fetch('/api/w2/ai', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body)});
      let payload = null;
      try { payload = await response.json(); } catch (error) {}
      return {status: response.status, body: payload, goals: body.goals.length};
    })()
    """, await_promise=True, timeout=30)
    demo.record("ai_token_tamper", status=tamper.get("status"),
                error=(tamper.get("body") or {}).get("error"), goals=tamper.get("goals"))
    demo.checks["ai_token_tamper_rejected"] = (
        tamper.get("status") == 409 and (tamper.get("body") or {}).get("ok") is False
        and "令牌" in str((tamper.get("body") or {}).get("error") or ""))
    demo.shot("ai-preview")

    # Goal list retained across C->B->C (mode switch must not clear the plan).
    after_cb = demo.switch_to("TELEOP", "ai-to-teleop")
    retained_b = demo.snapshot()
    demo.checks["switch_c_to_b"] = after_cb.get("mode") == "TELEOP"
    demo.checks["c_to_b_retains_goals"] = retained_b.get("goalRows") == 5
    demo.record("c_to_b_retain", goals=retained_b.get("goalRows"))
    after_bc = demo.switch_to("AI", "teleop-to-ai")
    retained_c = demo.snapshot()
    demo.checks["switch_b_to_c"] = after_bc.get("mode") == "AI"
    demo.checks["b_to_c_retains_goals"] = retained_c.get("goalRows") == 5
    demo.record("b_to_c_retain", goals=retained_c.get("goalRows"))
    demo.shot("ai-goals-retained")

    # Contract 6.4: leaving AI invalidates the old confirmation and preview.
    # The retained list must not execute until the operator acknowledges and
    # confirms again, and a fresh preview is taken in the new AI session.
    click(cdp, "#ai-start")
    cdp.wait_for(
        "(() => { const n = document.getElementById('ai-note');"
        " return n && !n.hidden && /启动失败/.test(n.textContent); })()",
        timeout=30, label="AI start refused after switch")
    refused_note = demo.ai_note_text()
    demo.record("ai_stale_confirm_refused", note=refused_note)
    demo.checks["ai_stale_confirm_refused"] = (
        "令牌" in refused_note or "预览" in refused_note)
    demo.shot("ai-stale-confirm-refused")
    click_checkbox(demo, 0, True)
    click_text(demo, ".c5-btn", "确认目标")
    reconfirmed = wait_snap(demo, lambda s: "已确认" in (s.get("aiStatus") or ""),
                            60, "AI reconfirm after switch")
    demo.record("ai_reconfirmed", status=reconfirmed.get("aiStatus"))
    demo.checks["ai_reconfirm_after_switch"] = (
        "已确认" in (reconfirmed.get("aiStatus") or ""))
    click(cdp, "#ai-preview")
    cdp.wait_for(
        "(() => { const n = document.getElementById('ai-note');"
        " return n && !n.hidden && /预览|失败/.test(n.textContent); })()",
        timeout=180, label="ai re-preview note")
    repreview_note = demo.ai_note_text()
    demo.record("ai_repreview_after_switch", note=repreview_note)
    demo.checks["ai_repreview_after_switch"] = "预览" in repreview_note
    demo.shot("ai-reconfirmed-repreviewed")

    # Execute the freshly confirmed 5-slot task (+ HOME).
    click(cdp, "#ai-start")
    running = demo.wait_status(lambda r: r.get("aiPhase") in
                               ("RUNNING", "COMPLETED", "FAILED", "STOPPED"), 120,
                               "AI started")
    start_posts = cdp.evaluate(
        "[...window.__c5Posts].filter(p => p && p.op === 'start')")
    last_start = (start_posts or [{}])[-1]
    demo.checks["ai_start_has_token"] = bool(last_start.get("confirm_token"))
    demo.checks["ai_start_has_source"] = bool(last_start.get("source"))
    demo.record("ai_start", phase=running.get("aiPhase"),
                goals=len(last_start.get("goals") or []),
                source=last_start.get("source"),
                token=bool(last_start.get("confirm_token")))
    demo.shot("ai-running")
    result = demo.wait_status(
        lambda r: r.get("aiPhase") in ("COMPLETED", "FAILED", "STOPPED", "CANCELED"),
        1800, "AI task result", interval=2.0)
    legs = result.get("aiLegs") or []
    home = cdp.evaluate(HOME_CONTEXT, await_promise=True, timeout=20) or {}
    last_goal = (legs[-1] or {}).get("goal") if legs else {}
    home_leg_mm = None
    if last_goal.get("kind") == "point":
        home_leg_mm = ((last_goal.get("x_mm", 0) - home.get("x_mm", 0)) ** 2
                       + (last_goal.get("y_mm", 0) - home.get("y_mm", 0)) ** 2) ** 0.5
    ai_pose = result.get("pose") or {}
    ai_home_mm = ((ai_pose.get("x_mm", 0) - home.get("x_mm", 0)) ** 2
                  + (ai_pose.get("y_mm", 0) - home.get("y_mm", 0)) ** 2) ** 0.5
    demo.record("ai_result", phase=result.get("aiPhase"), legs=legs,
                home_leg_mm=None if home_leg_mm is None else round(home_leg_mm, 1),
                pose_home_mm=round(ai_home_mm, 1), error=result.get("aiError"))
    nav_legs = [leg for leg in legs if not leg.get("subsumed")]
    subsumed = [leg for leg in legs if leg.get("subsumed")]
    demo.checks["ai_nav2_leg_succeeded"] = any(leg.get("ok") for leg in nav_legs)
    demo.checks["ai_task_completed_with_home"] = result.get("aiPhase") == "COMPLETED"
    demo.checks["ai_all_goals_accounted"] = len(legs) >= 6 and all(
        leg.get("ok") for leg in legs)
    demo.checks["ai_nav_legs_real"] = len(nav_legs) >= 4 and all(
        leg.get("ok") for leg in nav_legs)
    demo.checks["ai_same_station_subsumed"] = bool(subsumed) and all(
        leg.get("reason") == "planned_view_already_occupied" for leg in subsumed)
    demo.checks["ai_home_leg_last"] = bool(home_leg_mm is not None and home_leg_mm <= 150)
    demo.checks["ai_stopped_at_home"] = ai_home_mm <= 300
    demo.shot("ai-task-result")

    # ---------------------------------------------------------- C->A -------
    checkpoint_before_a = set(demo.status().get("patrolCompleted") or [])
    after_ca = demo.switch_to("PATROL", "ai-to-patrol")
    demo.checks["switch_c_to_a"] = after_ca.get("mode") == "PATROL"
    demo.checks["c_to_a_patrol_checkpoint"] = checkpoint_before_a <= set(
        after_ca.get("patrolCompleted") or [])
    demo.checks["c_to_a_ai_not_running"] = after_ca.get("aiPhase") in (
        "IDLE", "COMPLETED", "CANCELED", "STOPPED", "FAILED")
    demo.record("after_c_to_a", patrol=after_ca.get("patrolState"),
                ai=after_ca.get("aiPhase"), completed=after_ca.get("patrolCompleted"))
    demo.shot("after-c-to-a")

    # ----------------------------------------- A->B browser gamepad --------
    after_b2 = demo.switch_to("TELEOP", "patrol-to-teleop-gamepad")
    demo.checks["switch_a_to_b_second"] = after_b2.get("mode") == "TELEOP"
    cdp.evaluate("window.__c5Gamepad.allUp(); window.__c5Gamepad.connect();")
    gp = wait_snap(demo, lambda s: s.get("gpBrowserConnected") == "true"
                   and s.get("focused") is True, 30, "gamepad connected")
    demo.record("gamepad_connected", summary=gp.get("gpSummary"),
                focused=gp.get("focused"))
    demo.checks["gamepad_browser_connected"] = gp.get("gpBrowserConnected") == "true"
    demo.shot("gamepad-connected")

    # A edge = claim; the summary must name the browser source.  A single
    # status-poll hiccup makes the page's gamepad module inactive for one
    # frame, which consumes the A edge without claiming; a human would simply
    # press again, so the driver does the same (max five real presses).
    claimed = None
    attempts = 0
    for attempts in range(1, 6):
        cdp.evaluate("window.__c5Gamepad.press(0);")
        time.sleep(0.35)
        cdp.evaluate("window.__c5Gamepad.release(0);")
        try:
            claimed = demo.wait_status(
                lambda r: bool((r.get("teleop") or {}).get("sessions")), 5,
                f"gamepad claim attempt {attempts}")
            break
        except TimeoutError:
            time.sleep(0.4)
    if claimed is None:
        raise TimeoutError(f"gamepad claim: no lease after {attempts} presses")
    claimed_snap = demo.snapshot()
    demo.record("gamepad_claim", teleop=claimed.get("teleop"), attempts=attempts,
                summary=claimed_snap.get("gpSummary"),
                notice=claimed_snap.get("gpNotice"))
    demo.checks["gamepad_claim_accepted"] = bool(
        (claimed.get("teleop") or {}).get("sessions"))
    demo.checks["gamepad_lease_visible"] = "浏览器手柄" in (
        claimed_snap.get("gpSummary") or "")
    demo.shot("gamepad-claimed")

    # LB deadman + forward axis; real velocity from the operator.
    cdp.evaluate("window.__c5Gamepad.press(4); window.__c5Gamepad.axes[1] = -0.5;")
    gp_pose0 = demo.status().get("pose")
    gp_samples = []
    start = time.monotonic()
    while time.monotonic() - start < 2.5:
        status = demo.status()
        velocity = status.get("velocity") or {}
        gp_samples.append(abs(velocity.get("linear") or 0))
        time.sleep(0.2)
    cdp.evaluate("window.__c5Gamepad.release(4); window.__c5Gamepad.axes[1] = 0;")
    gp_pose1 = demo.status().get("pose")
    gp_moved = 0.0
    if gp_pose0 and gp_pose1:
        gp_moved = ((gp_pose1["x_mm"] - gp_pose0["x_mm"]) ** 2
                    + (gp_pose1["y_mm"] - gp_pose0["y_mm"]) ** 2) ** 0.5
    demo.record("gamepad_motion", moved_mm=round(gp_moved, 1),
                max_linear=max(gp_samples or [0]))
    demo.checks["gamepad_motion_real"] = gp_moved >= 40 and max(gp_samples or [0]) > 0.05
    demo.shot("gamepad-moving")

    # B edge = release; the backend log must credit browser_gamepad.
    cdp.evaluate("window.__c5Gamepad.press(1);")
    time.sleep(0.3)
    cdp.evaluate("window.__c5Gamepad.release(1);")
    demo.wait_status(lambda r: not ((r.get("teleop") or {}).get("sessions") or {}), 20,
                     "gamepad release")
    state = read_w2_state(live)
    claims = [row for row in state.get("log") or [] if row.get("event") == "teleop_claim"]
    demo.checks["gamepad_claim_source_recorded"] = any(
        row.get("source") == "browser_gamepad" for row in claims)
    demo.record("gamepad_claim_sources",
                sources=[row.get("source") for row in claims[-6:]])
    demo.shot("gamepad-released")
    cdp.evaluate("window.__c5Gamepad.disconnect();")
    time.sleep(0.5)

    # Network loss / recovery: real browser offline emulation, no fake LIVE.
    cdp.send("Network.enable")
    cdp.send("Network.emulateNetworkConditions", {"offline": True, "latency": 0,
                                                  "downloadThroughput": 0,
                                                  "uploadThroughput": 0})
    degraded = wait_snap(demo, lambda s: "中断" in (s.get("connection") or ""), 25,
                         "connection degraded")
    demo.record("network_lost", connection=degraded.get("connection"))
    demo.checks["network_loss_shows_disconnect"] = "中断" in (degraded.get("connection") or "")
    demo.shot("network-lost")
    cdp.send("Network.emulateNetworkConditions", {"offline": False, "latency": 0,
                                                  "downloadThroughput": -1,
                                                  "uploadThroughput": -1})
    recovered = wait_snap(demo, lambda s: "实时连接" in (s.get("connection") or ""), 40,
                          "connection recovered")
    demo.record("network_recovered", connection=recovered.get("connection"))
    demo.checks["network_recovers_live"] = "实时连接" in (
        recovered.get("connection") or "")

    # ----------------------- STOP during keyboard motion (terminal step) ----
    demo.claim_keyboard()
    cdp.send("Input.dispatchKeyEvent", {"type": "keyDown", "code": "KeyW", "key": "w",
                                        "windowsVirtualKeyCode": 87})
    moving = demo.wait_status(lambda r: abs(((r.get("velocity") or {}).get("linear")) or 0)
                              > 0.05, 20, "manual motion before STOP")
    demo.record("stop_motion_before", velocity=moving.get("velocity"))
    demo.press_stop()
    stopped = demo.wait_status(lambda r: r.get("stopLatched") is True, 25, "stop latched")
    cdp.send("Input.dispatchKeyEvent", {"type": "keyUp", "code": "KeyW", "key": "w",
                                        "windowsVirtualKeyCode": 87})
    demo.record("stop_race", stop=stopped.get("stopLatched"), mode=stopped.get("mode"),
                velocity=stopped.get("velocity"), phase=stopped.get("switchPhase"))
    demo.checks["stop_latched"] = bool(stopped.get("stopLatched"))
    demo.checks["stop_while_moving"] = abs(
        (((moving.get("velocity") or {}).get("linear")) or 0)) > 0.05
    demo.checks["stop_no_motion_after"] = demo.no_motion_for(2.5)
    try:
        demo.wait_status(lambda r: not ((r.get("teleop") or {}).get("sessions") or {}), 15,
                         "teleop release after STOP")
        demo.checks["stop_released_teleop"] = True
    except TimeoutError:
        demo.checks["stop_released_teleop"] = False
    time.sleep(3.0)
    final = demo.status()
    demo.record("stop_after", stop=final.get("stopLatched"), mode=final.get("mode"),
                phase=final.get("switchPhase"), velocity=final.get("velocity"))
    demo.checks["stop_stays_latched"] = bool(final.get("stopLatched"))
    demo.checks["stop_never_fake_ready"] = final.get("mode") == "TELEOP"
    run_id = final.get("run")
    probe = cdp.evaluate("""
    (async () => {
      const response = await fetch('/api/w2/switch', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({run_id: %s, target: 'PATROL', reason: 'post_stop_probe'})});
      let payload = null;
      try { payload = await response.json(); } catch (error) {}
      return {status: response.status, body: payload};
    })()
    """ % json.dumps(run_id), await_promise=True, timeout=20)
    demo.record("post_stop_switch_probe", status=probe.get("status"),
                body=probe.get("body"))
    demo.checks["stop_blocks_normal_switch"] = (
        probe.get("status") == 409
        and "锁存" in str((probe.get("body") or {}).get("error") or ""))
    final_pose = final.get("pose") or {}
    final_home_mm = ((final_pose.get("x_mm", 0) - home.get("x_mm", 0)) ** 2
                     + (final_pose.get("y_mm", 0) - home.get("y_mm", 0)) ** 2) ** 0.5
    demo.record("final_pose", pose=final_pose, home=home,
                home_mm=round(final_home_mm, 1))
    demo.checks["final_near_home"] = final_home_mm <= 2000
    errors = cdp.evaluate("window.__c5Errors || []")
    demo.checks["no_page_errors_end"] = not errors
    demo.record("page_errors", errors=errors[-10:])
    demo.shot("final")
    return demo.checks


def main():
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
    parser.add_argument("--timeout", type=float, default=3000.0)
    args = parser.parse_args()
    dest = to_windows(args.dest)
    live = to_windows(args.live)
    evidence = to_windows(args.evidence)
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    chrome = None
    cdp = None
    result = {"url": args.url, "checks": {}, "rows": [], "screenshots": [],
              "error": None}
    try:
        chrome = Chrome(CHROME)
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        # Headless Chrome does not own the Windows foreground, so the page
        # would otherwise report hasFocus()=false and the Gamepad module would
        # refuse to claim; focus emulation makes it a real focused document.
        cdp.send("Emulation.setFocusEmulationEnabled", {"enabled": True})
        cdp.send("Page.addScriptToEvaluateOnNewDocument", {"source": GAMEPAD_STUB})
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, dest, evidence)
        result["checks"] = run(demo, live)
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
            # Only the live directory's marker ends the stack supervisor; the
            # copy in dest keeps the archived evidence trail intact.
            (folder / "control" / "finalize").touch()
        except OSError:
            pass
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "checks": result["checks"]}, ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

