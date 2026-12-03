#!/usr/bin/env python3
"""W2.67-15-S2-C6 live-visualization acceptance in real Chrome.

One real isolated Gazebo stack, one real Chrome page.  The driver only uses
what a human could use:

  * the page's own buttons (patrol start, layer toggles, diagnostics drawer,
    obstacle spawn/remove, mode tabs, keyboard teleop, STOP-free teardown);
  * the page's read-only telemetry API, fetched from inside the page, to keep
    the freshness fields and raw geometry as evidence;
  * DOM/canvas inspection for what the operator actually sees.

Hard checks (all must pass):
  map + STATIC/SLAM label, real LaserScan transformed to map, TF pose, actual
  trail, NavFn executed plan, MPPI optimal trajectory, local costmap with
  inflation, dynamic obstacle spawn/removal with a real costmap response,
  advanced diagnostics A-E, three-mode authority smoke, offline/recovery,
  no page errors.

Demand-driven/optional interfaces are recorded separately: MPPI candidate
markers and the global costmap can be NOT_AVAILABLE or PARTIAL without
falsifying the run.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from pathlib import Path

from page_c5 import Demo, click, CHROME, to_windows
from page_c5_core import resolve_live
from cdp_client import CDP, Chrome

ERROR_STUB = r"""
(() => {
  window.__c6Errors = [];
  window.addEventListener('error', (event) => {
    window.__c6Errors.push(String(event.message || event.error || 'error'));
  });
  window.addEventListener('unhandledrejection', (event) => {
    window.__c6Errors.push('unhandled: ' + String(event.reason));
  });
})()
"""

PROBE = r"""
(async () => {
  const get = async (path) => {
    try {
      const response = await fetch(path, {cache: 'no-store'});
      let body = null;
      try { body = await response.json(); } catch (error) { body = null; }
      return {status: response.status, body};
    } catch (error) {
      return {status: 0, error: String(error), body: null};
    }
  };
  const [st, latest, scan, plan, mppi, obstacle, map] = await Promise.all([
    get('/api/w2/status'),
    get('/api/w2/telemetry/latest'),
    get('/api/w2/telemetry/scan'),
    get('/api/w2/telemetry/plan'),
    get('/api/w2/telemetry/mppi'),
    get('/api/w2/telemetry/obstacle'),
    get('/api/w2/telemetry/map'),
  ]);
  const b = (x) => x.body || {};
  const L = b(latest), S = b(scan), P = b(plan), M = b(mppi);
  const O = b(obstacle), MP = b(map), ST = b(st);
  return {
    status: st.status === 200 ? {
      run_id: ST.run_id,
      mode: ST.mode && ST.mode.current,
      switch_phase: ST.mode && ST.mode.switch && ST.mode.switch.phase,
      patrol_state: ST.patrol && ST.patrol.state,
      patrol_route: (ST.patrol && (ST.patrol.station_order || ST.patrol.route)) || [],
      patrol_completed: (ST.patrol && ST.patrol.completed) || [],
      patrol_pause: ST.patrol && ST.patrol.pause_requested,
      pose: ST.robot && ST.robot.pose,
      velocity: ST.robot && ST.robot.velocity,
      owner: ST.robot && ST.robot.owner,
      stop_latched: ST.system && ST.system.stop_latched,
    } : {http: st.status, error: b(st).error || st.error || null},
    latest: {
      http: latest.status, run_id: L.run_id, source: L.source,
      sequence: L.sequence, produced_at: L.produced_at,
      served_file_age_ms: latest.body && latest.body.served_file_age_ms,
      map_mode: L.map_mode, map_publisher: L.map_publisher,
      pose: L.pose || null, odom: L.odom_twist || null, cmd: L.cmd_vel || null,
      scan: L.scan || null, plan: L.global_plan || null, mppi: L.mppi || null,
      local_costmap: L.local_costmap || null, global_costmap: L.global_costmap || null,
      map: L.map || null, amcl: L.amcl_pose || null, tf: L.tf || null,
      config: L.config || null,
    },
    scan: {
      http: scan.status, run_id: S.run_id, source: S.source,
      frame_id: S.frame_id, source_frame: S.source_frame,
      sequence: S.sequence, stamp_sim: S.stamp_sim,
      points_n: S.points_n, raw_points: S.raw_points, origin_mm: S.origin_mm,
      data_age_ms: S.data_age_ms, served_file_age_ms: S.served_file_age_ms,
      range_min_m: S.range_min_m, range_max_m: S.range_max_m,
      points_sample: (S.points || []).slice(0, 12),
    },
    plan: {
      http: plan.status, run_id: P.run_id, source: P.source,
      frame_id: P.frame_id, source_topic: P.source_topic,
      sequence: P.sequence, length_m: P.length_m, points_n: P.points_n,
      start_mm: P.start_mm, goal_mm: P.goal_mm, changed: P.changed,
      events: P.events || [], frame_original: P.frame_original,
      transformed: P.transformed, data_age_ms: P.data_age_ms,
      served_file_age_ms: P.served_file_age_ms, points: P.points || [],
    },
    mppi: {
      http: mppi.status, run_id: M.run_id, source: M.source,
      frame_id: M.frame_id, source_topic: M.source_topic,
      sequence: M.sequence, points_n: M.points_n,
      frame_original: M.frame_original, transformed: M.transformed,
      data_age_ms: M.data_age_ms, served_file_age_ms: M.served_file_age_ms,
      points: M.points || [],
    },
    obstacle: {http: obstacle.status, ...O},
    map: {
      http: map.status, run_id: MP.run_id, source: MP.source,
      mode: MP.mode, publishers: MP.publishers, version: MP.version,
      changed_count: MP.changed_count, changed_bbox_xywh: MP.changed_bbox_xywh,
      width: MP.width, height: MP.height, resolution_m: MP.resolution_m,
      sequence: MP.sequence, served_file_age_ms: MP.served_file_age_ms,
    },
  };
})()
"""

DOM_STATS = r"""
(() => {
  const d = (id) => document.getElementById(id);
  const q = (selector) => document.querySelector(selector);
  const qa = (selector) => [...document.querySelectorAll(selector)];
  const text = (selector) => q(selector) ? q(selector).textContent.trim() : null;
  const canvasStats = (id) => {
    const canvas = d(id);
    if (!canvas) return null;
    const ctx = canvas.getContext('2d');
    const pixels = ctx.getImageData(0, 0, canvas.width, canvas.height).data;
    let nonzero = 0;
    for (let index = 3; index < pixels.length; index += 32) {
      if (pixels[index]) nonzero += 1;
    }
    return {width: canvas.width, height: canvas.height, nonzero};
  };
  const layerButtons = {};
  for (const button of qa('#layer-bar button[data-layer]')) {
    layerButtons[button.dataset.layer] = button.dataset.active;
  }
  const groups = {};
  for (const group of qa('.diag-group')) {
    const content = group.querySelector('.diag-content');
    groups[group.dataset.group] = {
      enabled: group.dataset.enabled,
      display: content ? getComputedStyle(content).display : null,
      chars: content ? content.innerText.trim().length : 0,
      text: content ? content.innerText.slice(0, 500) : '',
    };
  }
  const chips = qa('#fresh-strip .fresh-chip').map((chip) => ({
    text: chip.textContent.trim(), state: chip.dataset.state || null,
  }));
  return {
    ready: document.readyState,
    focused: document.hasFocus(),
    connection: text('#connection'),
    connectionOnline: d('connection') ? d('connection').dataset.online : null,
    mode: d('mode-chip') ? d('mode-chip').dataset.mode : null,
    modeText: text('#mode-chip'),
    runId: text('#run-id'),
    evidence: text('#evidence-badge'),
    map: {
      canvas: d('map-canvas') ? {
        width: d('map-canvas').width, height: d('map-canvas').height,
        hidden: d('map-canvas').hidden,
      } : null,
      emptyHidden: d('map-empty') ? d('map-empty').hidden : null,
      scan: canvasStats('fx-scan'),
      cost: canvasStats('fx-cost'),
    },
    mapModeBadge: {
      text: text('#map-mode-badge'),
      mode: d('map-mode-badge') ? d('map-mode-badge').dataset.mode : null,
    },
    live: {
      quality: text('#live-quality'),
      qualityState: d('live-quality') ? d('live-quality').dataset.status : null,
      source: text('#live-source'),
      pose: text('#live-pose'), velocity: text('#live-velocity'),
      plan: text('#live-plan'), mppi: text('#live-mppi'),
      costmap: text('#live-costmap'), mapmode: text('#live-mapmode'),
      obstacle: text('#live-obstacle'), ages: text('#live-ages'),
    },
    chips,
    layerButtons,
    dom: {
      execPlan: qa('.exec-plan').length,
      execPlanTitle: text('.exec-plan title'),
      execPlanD: q('.exec-plan') ? (q('.exec-plan').getAttribute('d') || '').length : 0,
      execPlanStale: qa('.exec-plan.is-stale').length,
      mppi: qa('.mppi-trail').length,
      mppiTitle: text('.mppi-trail title'),
      candidates: qa('.candidate-dot').length,
      trail: qa('.actual-trail').length,
      trailTitle: text('.actual-trail title'),
      trailD: q('.actual-trail') ? (q('.actual-trail').getAttribute('d') || '').length : 0,
      preview: qa('.route-leg').length,
      previewTitle: text('.route-leg title'),
      robot: qa('.robot-marker').length,
      robotTransform: q('.robot-marker') ? q('.robot-marker').getAttribute('transform') : null,
      robotStale: qa('.robot-marker.is-stale').length,
      obstacle: qa('[data-layer-role="dynamic-obstacle"]').length,
      obstacleBody: qa('.obstacle-body').length,
      stations: qa('#map-overlay [data-station-id]').length,
      slots: qa('#map-overlay [data-slot-id]').length,
    },
    diag: {
      open: d('diagnostics') ? d('diagnostics').dataset.open : null,
      bodyHidden: d('diag-body') ? d('diag-body').hidden : null,
      summary: text('#diag-summary'),
      groups,
    },
    patrol: {
      badge: text('#patrol-badge'), progress: text('#patrol-progress-text'),
      startDisabled: d('patrol-start') ? d('patrol-start').disabled : null,
      resumeDisabled: d('patrol-resume') ? d('patrol-resume').disabled : null,
    },
    teleop: {
      badge: text('#teleop-badge'), owner: text('#teleop-owner'),
      velocity: text('#teleop-velocity'),
    },
    ai: {
      badge: text('#ai-badge'),
      mounted: Boolean(q('#ai-task-host .c5-ai')),
      goals: qa('#ai-goals .goal-row').length,
    },
    toast: text('#toast'),
    errors: (window.__c6Errors || []).slice(-20),
  };
})()
"""

MAP_ETAG = r"""
(async () => {
  const first = await fetch('/api/w2/telemetry/map', {cache: 'no-store'});
  const etag = first.headers.get('ETag');
  let body = null;
  try { body = await first.json(); } catch (error) { body = null; }
  const second = await fetch('/api/w2/telemetry/map', {
    cache: 'no-store', headers: etag ? {'If-None-Match': etag} : {},
  });
  return {
    first: first.status, second: second.status, etag,
    version: body ? body.version : null, mode: body ? body.mode : null,
    publishers: body ? body.publishers : null,
    changed_count: body ? body.changed_count : null,
  };
})()
"""

COSTMAP_STATS = r"""
(async () => {
  const response = await fetch('/api/w2/telemetry/costmap/%s', {cache: 'no-store'});
  let payload = null;
  try { payload = await response.json(); } catch (error) { payload = null; }
  if (!payload || !payload.cells_b64) {
    return {http: response.status, payload: payload};
  }
  const binary = atob(payload.cells_b64);
  const fp = payload.frame_pose || null;
  const yaw = fp ? Number(fp.yaw_urad || 0) / 1e6 : 0;
  const cos = Math.cos(yaw), sin = Math.sin(yaw);
  const near = %s;
  const [ox, oy, originYaw = 0] = payload.origin;
  const res = Number(payload.resolution_m);
  const co = Math.cos(originYaw), so = Math.sin(originYaw);
  const fx = fp ? fp.x_mm / 1000 : 0;
  const fy = fp ? fp.y_mm / 1000 : 0;
  let free = 0, inflated = 0, inscribed = 0, lethal = 0, unknown = 0;
  let nearLethal = 0, nearInflated = 0;
  for (let row = 0; row < payload.height; row += 1) {
    for (let col = 0; col < payload.width; col += 1) {
      const value = binary.charCodeAt(row * payload.width + col);
      if (value === 0) free += 1;
      else if (value >= 254) { if (value === 255) unknown += 1; else lethal += 1; }
      else if (value === 253) inscribed += 1;
      else inflated += 1;
      if (near) {
        const dx = (col + 0.5) * res;
        const dy = (row + 0.5) * res;
        const lx = ox + co * dx - so * dy;
        const ly = oy + so * dx + co * dy;
        const wx = fx + cos * lx - sin * ly;
        const wy = fy + sin * lx + cos * ly;
        if (Math.hypot(wx - near[0], wy - near[1]) <= 1.0) {
          if (value >= 253 && value < 255) nearLethal += 1;
          else if (value > 0 && value < 253) nearInflated += 1;
        }
      }
    }
  }
  return {
    http: response.status, run_id: payload.run_id, source: payload.source,
    frame_id: payload.frame_id, frame_pose: fp,
    frame_transformed: Boolean(payload.frame_transformed),
    width: payload.width, height: payload.height,
    resolution_m: payload.resolution_m, origin: payload.origin,
    free, inflated, inscribed, lethal, unknown, near_lethal: nearLethal,
    near_inflated: nearInflated, sequence: payload.sequence,
    hash: payload.hash, data_age_ms: payload.data_age_ms,
    served_file_age_ms: payload.served_file_age_ms,
  };
})()
"""

CANDIDATES_STATS = r"""
(async () => {
  const response = await fetch('/api/w2/telemetry/candidates', {cache: 'no-store'});
  let payload = null;
  try { payload = await response.json(); } catch (error) { payload = null; }
  return {
    http: response.status,
    run_id: payload ? payload.run_id : null,
    source: payload ? payload.source : null,
    source_topic: payload ? payload.source_topic : null,
    frame_original: payload ? payload.frame_original : null,
    points_n: payload ? payload.points_n : null,
    sequence: payload ? payload.sequence : null,
    note: payload ? (payload.note || payload.reason) : null,
    served_file_age_ms: payload ? payload.served_file_age_ms : null,
  };
})()
"""

DIAGNOSTICS_STATS = r"""
(async () => {
  const response = await fetch('/api/w2/telemetry/diagnostics', {cache: 'no-store'});
  let payload = null;
  try { payload = await response.json(); } catch (error) { payload = null; }
  return {
    http: response.status,
    run_id: payload ? payload.run_id : null,
    source: payload ? payload.source : null,
    node_count: payload ? payload.node_count : null,
    topics: payload ? Object.keys(payload.topics || {}).length : null,
    topic_keys: payload ? Object.keys(payload.topics || {}) : [],
    tf_keys: payload ? Object.keys(payload.tf || {}) : [],
    tf_age_ms: payload ? payload.tf_age_ms : null,
    map_mode: payload ? payload.map_mode : null,
    map_publisher: payload ? payload.map_publisher : null,
    bt_events: payload ? payload.bt_events : null,
    system: payload ? payload.system : null,
    served_file_age_ms: payload ? payload.served_file_age_ms : null,
  };
})()
"""


def plan_distance_mm(plan: dict, point_mm):
    points = plan.get("points") or []
    if len(points) < 2:
        return None
    px, py = float(point_mm[0]), float(point_mm[1])
    best = float("inf")
    for a, b in zip(points, points[1:]):
        ax, ay = float(a[0]), float(a[1])
        bx, by = float(b[0]), float(b[1])
        dx, dy = bx - ax, by - ay
        length = dx * dx + dy * dy
        if length <= 0:
            distance = math.hypot(px - ax, py - ay)
        else:
            t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length))
            distance = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
        best = min(best, distance)
    return round(best, 1)


def obstacle_point(latest: dict, plan: dict):
    """Same 1.2 m-ahead rule the page uses for the spawn request."""
    pose = latest.get("pose") or {}
    if not pose:
        return None
    points = plan.get("points") or []
    if len(points) >= 2:
        px, py = float(pose["x_mm"]), float(pose["y_mm"])
        best_index = min(range(len(points)),
                         key=lambda index: math.hypot(points[index][0] - px,
                                                      points[index][1] - py))
        travelled = 0.0
        for index in range(best_index, len(points) - 1):
            travelled += math.hypot(points[index + 1][0] - points[index][0],
                                    points[index + 1][1] - points[index][1]) / 1000.0
            if travelled >= 1.2:
                return [points[index + 1][0] / 1000.0, points[index + 1][1] / 1000.0]
    yaw = (pose.get("yaw_urad") or 0) / 1e6
    return [pose["x_mm"] / 1000.0 + 1.2 * math.cos(yaw),
            pose["y_mm"] / 1000.0 + 1.2 * math.sin(yaw)]


def pose_distance_mm(a: dict, b: dict):
    if not a or not b:
        return None
    return math.hypot(a["x_mm"] - b["x_mm"], a["y_mm"] - b["y_mm"])


def trail_count(snapshot: dict):
    title = (snapshot.get("dom") or {}).get("trailTitle") or ""
    match = re.search(r"(\d+)\s*个遥测位姿采样点", title)
    return int(match.group(1)) if match else 0


def wait_stats(demo: Demo, predicate, timeout, label, interval=0.6):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = demo.cdp.evaluate(DOM_STATS)
        if predicate(last):
            return last
        time.sleep(interval)
    raise TimeoutError(f"{label}: {json.dumps(last, ensure_ascii=False)[:700]}")


def wait_probe(demo: Demo, predicate, timeout, label, interval=0.8):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = demo.cdp.evaluate(PROBE, await_promise=True, timeout=30)
        if predicate(last):
            return last
        time.sleep(interval)
    raise TimeoutError(f"{label}: {json.dumps(last, ensure_ascii=False)[:900]}")


def costmap(demo: Demo, layer: str, near=None):
    return demo.cdp.evaluate(
        COSTMAP_STATS % (layer, json.dumps(near)), await_promise=True, timeout=30)


def candidates(demo: Demo):
    return demo.cdp.evaluate(CANDIDATES_STATS, await_promise=True, timeout=30)


def diagnostics(demo: Demo):
    return demo.cdp.evaluate(DIAGNOSTICS_STATS, await_promise=True, timeout=30)


def start_patrol_subset(demo: Demo, run_id: str, stations):
    """Start through the page's own POST route, selecting one real station.

    The page button starts the full W2.57 route; C6 acceptance is limited to a
    single HOME -> obs_A1 -> HOME leg by the task brief, so the same endpoint
    is called with an explicit station subset.
    """
    body = json.dumps({"run_id": run_id, "op": "start", "stations": list(stations),
                       "label": "C6 HOME-obs_A1-HOME"}, ensure_ascii=False)
    script = ("(async () => { const response = await fetch('/api/w2/patrol', {"
              "method: 'POST', headers: {'Content-Type': 'application/json'},"
              f"body: {json.dumps(body)}}});"
              "let payload = null; try { payload = await response.json(); } catch (error) {}"
              "return {status: response.status, body: payload}; })()")
    return demo.cdp.evaluate(script, await_promise=True, timeout=30)


def telemetry_fields(payload: dict):
    return {key: payload.get(key) for key in (
        "run_id", "source", "frame_id", "sequence", "stamp_sim",
        "receive_time", "data_age_ms", "served_file_age_ms")}


def run(demo: Demo, live: Path):
    cdp = demo.cdp
    demo.optional = {}
    cdp.wait_for("document.querySelector('#connection') && "
                 "document.querySelector('#connection').textContent.includes('实时连接')",
                 timeout=120, label="live label")
    demo.wait_status(lambda r: r.get("run") and r.get("mode")
                     and r.get("patrolState") is not None, 90, "live status")
    boot = cdp.evaluate(DOM_STATS)
    probed = wait_probe(demo, lambda p: p["latest"]["http"] == 200
                        and p["latest"]["pose"] and p["scan"]["http"] == 200
                        and p["map"]["http"] == 200, 60, "boot telemetry")
    run_id = (probed.get("status") or {}).get("run_id")
    demo.record("boot", connection=boot.get("connection"), mode=boot.get("mode"),
                run=run_id, map_canvas=boot["map"]["canvas"],
                map_mode=boot["mapModeBadge"], live=boot["live"],
                chips=boot["chips"], errors=boot.get("errors"))
    demo.record("boot_telemetry", latest=telemetry_fields(probed["latest"]),
                scan=telemetry_fields(probed["scan"]), map=telemetry_fields(probed["map"]),
                map_mode=probed["map"]["mode"],
                map_publishers=probed["map"]["publishers"],
                pose=probed["latest"]["pose"], tf=probed["latest"]["tf"])
    demo.checks["page_live"] = "实时连接" in (boot.get("connection") or "")
    demo.checks["map_rendered"] = bool(boot["map"]["canvas"]
                                       and boot["map"]["canvas"]["width"] > 0
                                       and not boot["map"]["canvas"]["hidden"])
    demo.checks["map_empty_cleared"] = bool(boot["map"]["emptyHidden"])
    demo.checks["stations_on_map"] = (boot["dom"]["stations"] or 0) >= 4
    demo.checks["slots_on_map"] = (boot["dom"]["slots"] or 0) >= 8
    demo.checks["robot_on_map"] = (boot["dom"]["robot"] or 0) >= 1
    demo.checks["fresh_strip"] = len(boot["chips"]) >= 4
    demo.checks["run_binding"] = bool(
        run_id and probed["latest"]["run_id"] == run_id
        and probed["scan"]["run_id"] == run_id
        and probed["map"]["run_id"] == run_id)
    demo.checks["telemetry_source_live"] = (
        probed["latest"]["source"] == "LIVE" and probed["scan"]["source"] == "LIVE")
    demo.checks["pose_is_tf_map"] = bool(
        probed["latest"]["pose"]
        and probed["latest"]["pose"].get("source", "").startswith("TF map->")
        and abs(probed["latest"]["pose"].get("yaw_urad") or 0) <= math.pi * 1e6 + 1)
    demo.checks["no_page_errors_boot"] = not boot.get("errors")
    demo.shot("boot")

    # ---------------------------------------------------------- map mode ----
    try:
        mapped = wait_probe(demo, lambda p: p["latest"]["map_mode"] in
                            ("STATIC_MAP", "SLAM_ONLINE"), 30, "map mode resolved")
        mode = mapped["latest"]["map_mode"]
    except TimeoutError:
        mode = probed["latest"]["map_mode"]
        mapped = probed
    mode_dom = cdp.evaluate(DOM_STATS)
    badge_text = mode_dom["mapModeBadge"]["text"] or ""
    demo.record("map_mode", mode=mode, publishers=mapped["latest"]["map_publisher"],
                map_telemetry=mapped["map"]["mode"],
                map_publishers_telemetry=mapped["map"]["publishers"],
                badge=badge_text)
    demo.checks["map_mode_labeled"] = mode in ("STATIC_MAP", "SLAM_ONLINE")
    demo.checks["map_mode_badge_agrees"] = (
        (mode == "STATIC_MAP" and "STATIC_MAP" in badge_text)
        or (mode == "SLAM_ONLINE" and "SLAM_ONLINE" in badge_text))
    demo.checks["no_fake_online_slam"] = not (
        mode == "STATIC_MAP" and "SLAM_ONLINE" in badge_text)
    etag = cdp.evaluate(MAP_ETAG, await_promise=True, timeout=30)
    demo.record("map_etag", **etag)
    demo.checks["map_etag_304"] = etag.get("second") == 304 and bool(etag.get("etag"))
    demo.checks["map_version_present"] = bool(etag.get("version"))

    # ------------------------------------------- demand-driven layers on ----
    for layer in ("costmapLocal", "costmapGlobal", "candidates"):
        click(cdp, f'#layer-bar button[data-layer="{layer}"]')
    layers = cdp.evaluate(DOM_STATS)["layerButtons"]
    demo.record("advanced_layers_on", layers=layers)
    demo.checks["advanced_layer_toggles"] = all(
        layers.get(name) == "true" for name in ("costmapLocal", "costmapGlobal", "candidates"))

    # ------------------------------------------------------- patrol start ---
    # One representative leg only: HOME -> obs_A1 -> HOME.
    started = start_patrol_subset(demo, run_id, ["obs_A1"])
    running = demo.wait_status(lambda r: r.get("patrolState") == "RUNNING", 90,
                               "patrol running")
    subset_probe = cdp.evaluate(PROBE, await_promise=True, timeout=30)
    subset_route = (subset_probe.get("status") or {}).get("patrol_route") or []
    demo.record("patrol_start", request=started, running=running,
                route=subset_route)
    demo.checks["patrol_start_subset"] = bool(
        (started.get("body") or {}).get("ok") is True
        and any("obs_A1" in str(name) for name in subset_route))
    demo.wait_moving(300)
    demo.wait_moving(300)
    moving = cdp.evaluate(DOM_STATS)
    demo.record("patrol_moving", patrol=moving["patrol"], live=moving["live"])
    demo.shot("patrol-moving")

    core = wait_probe(demo, lambda p: p["plan"]["http"] == 200
                      and p["plan"]["points_n"] >= 2
                      and p["mppi"]["http"] == 200
                      and p["mppi"]["points_n"] >= 2
                      and p["latest"]["plan"] and p["latest"]["mppi"],
                      180, "core telemetry live")
    core_dom = wait_stats(demo, lambda s: s["dom"]["execPlan"] >= 1
                          and s["dom"]["mppi"] >= 1
                          and s["dom"]["trail"] >= 1, 60, "core layers drawn")
    trail_ready = wait_stats(demo, lambda s: trail_count(s) >= 3, 90, "trail samples")
    core_live = wait_probe(demo, lambda p: p["scan"]["http"] == 200
                           and p["scan"]["points_n"] >= 50, 60, "scan live")
    demo.record("phase1_telemetry", scan=telemetry_fields(core_live["scan"]),
                plan=telemetry_fields(core_live["plan"]),
                mppi=telemetry_fields(core_live["mppi"]),
                latest=telemetry_fields(core_live["latest"]))
    demo.record("phase1_payloads", scan={
        "frame_id": core_live["scan"]["frame_id"],
        "source_frame": core_live["scan"]["source_frame"],
        "points_n": core_live["scan"]["points_n"],
        "raw_points": core_live["scan"]["raw_points"],
        "origin_mm": core_live["scan"]["origin_mm"],
        "range": [core_live["scan"]["range_min_m"], core_live["scan"]["range_max_m"]],
    }, plan={
        "source_topic": core_live["plan"]["source_topic"],
        "frame_id": core_live["plan"]["frame_id"],
        "frame_original": core_live["plan"]["frame_original"],
        "transformed": core_live["plan"]["transformed"],
        "points_n": core_live["plan"]["points_n"],
        "length_m": core_live["plan"]["length_m"],
        "sequence": core_live["plan"]["sequence"],
        "start_mm": core_live["plan"]["start_mm"],
        "goal_mm": core_live["plan"]["goal_mm"],
    }, mppi={
        "source_topic": core_live["mppi"]["source_topic"],
        "frame_id": core_live["mppi"]["frame_id"],
        "frame_original": core_live["mppi"]["frame_original"],
        "transformed": core_live["mppi"]["transformed"],
        "points_n": core_live["mppi"]["points_n"],
        "sequence": core_live["mppi"]["sequence"],
    })
    demo.record("phase1_dom", live=core_dom["live"], dom=core_dom["dom"],
                map=core_dom["map"], layers=core_dom["layerButtons"],
                trail_title=trail_ready["dom"]["trailTitle"])
    pose0 = (core_live["latest"]["pose"] or {})
    pose_now = (core_dom["live"].get("pose") or "")
    scan_origin = core_live["scan"]["origin_mm"]
    scan_origin_distance = None
    if pose0 and scan_origin:
        scan_origin_distance = round(math.hypot(scan_origin[0] - pose0["x_mm"],
                                                scan_origin[1] - pose0["y_mm"]), 1)
    demo.record("scan_origin_vs_pose", distance_mm=scan_origin_distance,
                pose=pose0, origin_mm=scan_origin)
    demo.checks["scan_transformed_to_map"] = (
        core_live["scan"]["frame_id"] == "map"
        and core_live["scan"]["source_frame"] not in (None, "map")
        and 50 <= (core_live["scan"]["points_n"] or 0) <= 420
        and (core_live["scan"]["raw_points"] or 0) > (core_live["scan"]["points_n"] or 0)
        and scan_origin_distance is not None and scan_origin_distance <= 300)
    demo.checks["scan_canvas_drawn"] = (core_dom["map"]["scan"] or {}).get("nonzero", 0) >= 40
    demo.checks["pose_live_on_map"] = bool(
        pose0 and core_live["latest"]["pose"].get("age_ms", 9999) <= 1200
        and core_dom["dom"]["robot"] >= 1 and core_dom["dom"]["robotStale"] == 0)
    demo.checks["trail_real_samples"] = (trail_count(trail_ready) >= 3
                                        and "非规划路径" in (trail_ready["dom"]["trailTitle"] or ""))
    demo.checks["trail_drawn"] = trail_ready["dom"]["trailD"] > 0
    demo.checks["plan_real_navfn"] = (
        core_live["plan"]["source_topic"] == "/w213a/executed_plan"
        and core_live["plan"]["frame_id"] == "map"
        and (core_live["plan"]["points_n"] or 0) >= 2
        and (core_live["plan"]["length_m"] or 0) > 0
        and (core_live["plan"]["sequence"] or 0) >= 1)
    demo.checks["plan_drawn_executed"] = (
        core_dom["dom"]["execPlan"] >= 1
        and "NavFn 实际全局路径" in (core_dom["dom"]["execPlanTitle"] or "")
        and core_dom["dom"]["execPlanStale"] == 0)
    mppi_frame_ok = (
        core_live["mppi"]["frame_original"] == "map"
        and not core_live["mppi"]["transformed"]) or (
        core_live["mppi"]["frame_original"] not in (None, "map")
        and bool(core_live["mppi"]["transformed"]))
    demo.checks["mppi_real_optimal"] = (
        core_live["mppi"]["source_topic"] == "/optimal_trajectory"
        and core_live["mppi"]["frame_id"] == "map"
        and (core_live["mppi"]["points_n"] or 0) >= 2
        and mppi_frame_ok)
    demo.checks["mppi_drawn"] = (core_dom["dom"]["mppi"] >= 1
                                 and "MPPI 最优局部轨迹" in (core_dom["dom"]["mppiTitle"] or ""))
    demo.checks["live_card_filled"] = (
        "—" not in (core_dom["live"]["pose"] or "—")
        and "m" in (core_dom["live"]["plan"] or "")
        and "点" in (core_dom["live"]["mppi"] or ""))
    robot_boot = (boot["dom"]["robotTransform"] or "")
    robot_now = (core_dom["dom"]["robotTransform"] or "")
    demo.checks["robot_marker_moved"] = bool(robot_now and robot_now != robot_boot)
    demo.shot("phase1-five-layers")

    # Pause the single HOME->obs_A1->HOME leg now that the five core layers
    # are captured.  Advanced-layer/obstacle/authority tests run from this
    # checkpoint; the same route is resumed near the end and must finish.
    click(cdp, "#patrol-pause")
    paused_early = demo.wait_status(lambda r: r.get("patrolState") in ("PAUSED", "COMPLETED"),
                                    90, "patrol paused after core layers", interval=1.0)
    demo.record("patrol_paused_for_advanced_layers", status=paused_early)
    demo.checks["patrol_paused_checkpoint"] = paused_early.get("patrolState") == "PAUSED"

    try:
        preview = wait_stats(demo, lambda s: s["dom"]["preview"] >= 1
                             and "非实际执行路径" in (s["dom"]["previewTitle"] or ""),
                             5, "mission preview route")
        demo.optional["route_preview_labeled"] = True
    except TimeoutError:
        preview = core_dom
        demo.optional["route_preview_labeled"] = False
    demo.record("phase1_preview", dom=preview["dom"])

    # -------------------------------------------------- MPPI candidates ----
    try:
        cand = None
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            cand = candidates(demo)
            if cand.get("http") == 200 and (cand.get("points_n") or 0) > 0:
                break
            time.sleep(0.6)
        dots = wait_stats(demo, lambda s: s["dom"]["candidates"] >= 1, 5,
                          "candidate dots") if cand and cand.get("http") == 200 else None
        demo.optional["mppi_candidates"] = bool(
            cand and cand.get("http") == 200 and (cand.get("points_n") or 0) > 0)
        demo.record("mppi_candidates", payload=cand,
                    dots=(dots["dom"]["candidates"] if dots else 0))
    except TimeoutError as error:
        demo.optional["mppi_candidates"] = False
        demo.record("mppi_candidates_unavailable", error=str(error))
    demo.shot("mppi-candidates")

    # ------------------------------------------------ local costmaps ------
    local = None
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        local = costmap(demo, "local")
        if local.get("http") == 200 and local.get("width"):
            break
        time.sleep(0.6)
    cost_dom = wait_stats(demo, lambda s: (s["map"]["cost"] or {}).get("nonzero", 0) > 20,
                          20, "costmap canvas")
    demo.record("costmap_local", payload={key: value for key, value in (local or {}).items()
                                          if key != "hash"},
                canvas=cost_dom["map"]["cost"])
    # A real local costmap of this run: run-bound LIVE grid with a decodable
    # cell array and real geometry.  The rolling 3x3 m window uses only the
    # voxel+inflation layers (no static layer), so an all-free window in open
    # floor is legitimate; obstacle cells are proven separately by
    # obstacle_enters_costmap (near_lethal >= 1 around the spawned obstacle).
    demo.checks["costmap_local_real"] = bool(
        local and local.get("http") == 200 and local.get("run_id") == run_id
        and local.get("source") == "LIVE"
        and (local.get("width") or 0) > 0 and (local.get("height") or 0) > 0
        and (local.get("sequence") or 0) > 0 and (local.get("resolution_m") or 0) > 0
        and len(local.get("origin") or []) == 3
        and sum(local.get(key) or 0 for key in
                ("free", "inflated", "inscribed", "lethal", "unknown"))
        == local["width"] * local["height"])
    demo.checks["costmap_local_frame_transformed"] = bool(
        local and local.get("frame_id") != "map" and local.get("frame_pose")
        and local.get("frame_transformed"))
    demo.checks["costmap_local_canvas"] = (cost_dom["map"]["cost"] or {}).get("nonzero", 0) > 20
    glob = None
    try:
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            glob = costmap(demo, "global")
            if glob.get("http") == 200 and glob.get("width"):
                break
            time.sleep(0.6)
    except Exception:
        glob = None
    demo.optional["global_costmap"] = bool(
        glob and glob.get("http") == 200 and (glob.get("inflated") or 0) > 0)
    demo.record("costmap_global", payload={key: value for key, value in (glob or {}).items()
                                           if key != "hash"})
    demo.shot("costmap-local")

    # ------------------------------------------------- dynamic obstacle -----
    before = cdp.evaluate(PROBE, await_promise=True, timeout=30)
    target = obstacle_point(before["latest"], before["plan"])
    demo.record("obstacle_before", pose=before["latest"]["pose"],
                plan_sequence=before["plan"]["sequence"],
                plan_length=before["plan"]["length_m"],
                plan_points=before["plan"]["points_n"],
                target=target,
                min_distance_mm=plan_distance_mm(before["plan"],
                                                 [target[0] * 1000, target[1] * 1000])
                if target else None)
    click(cdp, "#obstacle-spawn")
    spawned = wait_probe(demo, lambda p: p["obstacle"].get("status") == "ACTIVE"
                         and p["obstacle"].get("active") is True, 90, "obstacle active")
    obs_dom = wait_stats(demo, lambda s: s["dom"]["obstacle"] >= 1
                         and s["dom"]["obstacleBody"] >= 1, 30, "obstacle drawn")
    obstacle = spawned["obstacle"]
    obstacle_mm = [obstacle["pose_map"][0] * 1000, obstacle["pose_map"][1] * 1000]
    demo.record("obstacle_active", obstacle=obstacle,
                target_mm=[round(obstacle_mm[0], 1), round(obstacle_mm[1], 1)],
                dom=obs_dom["dom"], live=obs_dom["live"])
    demo.checks["obstacle_spawned_real"] = bool(
        obstacle.get("active") and obstacle.get("entity")
        and obstacle.get("source") == "LIVE"
        and obstacle.get("run_id") == run_id)
    demo.checks["obstacle_marker_drawn"] = (obs_dom["dom"]["obstacle"] >= 1
                                            and obs_dom["dom"]["obstacleBody"] >= 1)
    near = None
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            near = costmap(demo, "local", [round(obstacle_mm[0] / 1000.0, 3),
                                           round(obstacle_mm[1] / 1000.0, 3)])
            if (near.get("near_lethal") or 0) >= 1:
                break
            time.sleep(0.8)
    except Exception:
        near = None
    demo.record("obstacle_costmap_response", payload={key: value for key, value in (near or {}).items()
                                                      if key != "hash"})
    demo.checks["obstacle_enters_costmap"] = bool(
        near and (near.get("near_lethal") or 0) >= 1)

    after = before
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        after = cdp.evaluate(PROBE, await_promise=True, timeout=30)
        if (after["plan"]["sequence"] or 0) > (before["plan"]["sequence"] or 0):
            break
        time.sleep(1.0)
    after_min = plan_distance_mm(after["plan"], obstacle_mm) if after["plan"]["points"] else None
    before_min = plan_distance_mm(before["plan"], obstacle_mm) if target else None
    demo.record("obstacle_replan", before_sequence=before["plan"]["sequence"],
                after_sequence=after["plan"]["sequence"],
                before_length=before["plan"]["length_m"],
                after_length=after["plan"]["length_m"],
                before_min_distance_mm=before_min,
                after_min_distance_mm=after_min,
                changed=after["plan"].get("changed"),
                events=after["plan"].get("events"))
    demo.optional["obstacle_replanned"] = bool(
        (after["plan"]["sequence"] or 0) > (before["plan"]["sequence"] or 0)
        and after_min is not None and before_min is not None
        and (after_min > before_min + 200
             or abs((after["plan"]["length_m"] or 0)
                    - (before["plan"]["length_m"] or 0)) > 0.2))
    demo.shot("obstacle-active")

    click(cdp, "#obstacle-remove")
    removed = wait_probe(demo, lambda p: p["obstacle"].get("active") is not True,
                         60, "obstacle removed")
    gone = wait_stats(demo, lambda s: s["dom"]["obstacle"] == 0, 30, "obstacle marker cleared")
    demo.record("obstacle_removed", obstacle=removed["obstacle"], dom=gone["dom"])
    demo.checks["obstacle_removed_real"] = (
        removed["obstacle"].get("active") is not True
        and removed["obstacle"].get("status") in ("REMOVED", "REMOVE_FAILED"))
    demo.checks["obstacle_marker_cleared"] = gone["dom"]["obstacle"] == 0
    demo.shot("obstacle-removed")

    # ------------------------------------------------ diagnostics A-E ------
    click(cdp, "#diag-toggle")
    opened = wait_stats(demo, lambda s: s["diag"]["open"] == "true"
                        and s["diag"]["bodyHidden"] is False, 15, "diagnostics open")
    diag = None
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        diag = diagnostics(demo)
        if diag.get("http") == 200:
            break
        time.sleep(0.6)
    demo.record("diagnostics", payload=diag, dom=opened["diag"])
    group_chars = {key: (row.get("chars") or 0)
                   for key, row in (opened["diag"]["groups"] or {}).items()}
    demo.checks["diagnostics_drawer"] = bool(opened["diag"]["open"] == "true"
                                             and opened["diag"]["bodyHidden"] is False)
    demo.checks["diagnostics_groups_filled"] = all(group_chars.get(key, 0) >= 20
                                                   for key in ("A", "B", "C", "D", "E"))
    demo.checks["diagnostics_nav2_data"] = bool(
        diag and diag.get("http") == 200 and (diag.get("topics") or 0) >= 5
        and "/scan" in (diag.get("topic_keys") or []))
    demo.checks["diagnostics_map_mode_agree"] = bool(
        diag and diag.get("map_mode") == mode
        and (mode != "STATIC_MAP"
             or "STATIC_MAP" in (opened["diag"]["groups"].get("D", {}).get("text") or "")))
    # A-E are independent: switch A off -> its content hides, others stay.
    cdp.evaluate("document.querySelector('input[data-group-toggle=\"A\"]').click()")
    group_off = wait_stats(demo, lambda s: s["diag"]["groups"]["A"]["enabled"] == "false"
                           and s["diag"]["groups"]["A"]["display"] == "none", 10, "group A off")
    cdp.evaluate("document.querySelector('input[data-group-toggle=\"A\"]').click()")
    group_on = wait_stats(demo, lambda s: s["diag"]["groups"]["A"]["enabled"] == "true"
                          and s["diag"]["groups"]["A"]["display"] != "none", 10, "group A on")
    demo.record("diagnostics_group_toggle", off=group_off["diag"]["groups"],
                on=group_on["diag"]["groups"])
    demo.checks["diagnostics_group_independent"] = (
        group_off["diag"]["groups"]["A"]["display"] == "none"
        and (group_off["diag"]["groups"]["B"]["chars"] or 0) > 0
        and group_on["diag"]["groups"]["A"]["display"] != "none")
    demo.shot("diagnostics-open")

    # --------------------------------------------- three-mode smoke --------
    after_teleop = demo.switch_to("TELEOP", "c6-patrol-to-teleop")
    demo.checks["switch_patrol_teleop"] = after_teleop.get("mode") == "TELEOP"
    demo.checks["teleop_pauses_patrol"] = after_teleop.get("patrolState") == "PAUSED"
    demo.claim_keyboard()
    pose_t0 = demo.status().get("pose")
    demo.hold_keys("KeyW", 2.5)
    pose_t1 = demo.status().get("pose")
    moved = pose_distance_mm(pose_t0, pose_t1)
    demo.record("teleop_motion", from_pose=pose_t0, to_pose=pose_t1, moved_mm=moved)
    demo.checks["teleop_motion_real"] = bool(moved is not None and moved >= 30)
    demo.release_teleop()
    teleop_snap = cdp.evaluate(DOM_STATS)
    demo.shot("teleop")

    # ------------------------------------------- network loss/recovery -----
    cdp.send("Network.enable")
    cdp.send("Network.emulateNetworkConditions", {"offline": True, "latency": 0,
                                                  "downloadThroughput": 0,
                                                  "uploadThroughput": 0})
    lost = wait_stats(demo, lambda s: "中断" in (s["connection"] or "")
                      and (s["live"]["qualityState"] in ("DISCONNECTED", "STALE")
                           or any(chip.get("state") == "DISCONNECTED"
                                  for chip in s["chips"])), 30, "page offline")
    lost_pose = lost["live"]["pose"]
    lost_trail = lost["dom"]["trailD"]
    time.sleep(4.0)
    frozen = cdp.evaluate(DOM_STATS)
    demo.record("network_lost", connection=lost["connection"],
                quality=lost["live"]["quality"], chips=lost["chips"],
                pose=lost_pose, trail_d=lost_trail,
                frozen_pose=frozen["live"]["pose"], frozen_trail=frozen["dom"]["trailD"])
    demo.checks["network_loss_shows_disconnected"] = (
        "中断" in (lost["connection"] or "")
        and (lost["live"]["qualityState"] == "DISCONNECTED"
             or any(chip.get("state") == "DISCONNECTED" for chip in lost["chips"])))
    # The pose label ends with the live data age ("0.96, -0.42 m · -29° ·
    # 864 ms"); the age must keep growing while offline (it shows staleness),
    # so freezing compares position/heading and the trail, not that suffix.
    def frozen_pose_key(text):
        return " · ".join((text or "").split(" · ")[:2])
    demo.checks["network_loss_freezes_display"] = (
        frozen_pose_key(frozen["live"]["pose"]) == frozen_pose_key(lost_pose)
        and frozen["dom"]["trailD"] == lost_trail)
    demo.shot("network-lost")
    cdp.send("Network.emulateNetworkConditions", {"offline": False, "latency": 0,
                                                  "downloadThroughput": -1,
                                                  "uploadThroughput": -1})
    recovered = wait_stats(demo, lambda s: "实时连接" in (s["connection"] or "")
                           and s["live"]["qualityState"] == "LIVE", 60, "page recovered")
    demo.record("network_recovered", connection=recovered["connection"],
                quality=recovered["live"]["quality"], live=recovered["live"])
    demo.checks["network_recovery_live"] = (
        "实时连接" in (recovered["connection"] or "")
        and recovered["live"]["qualityState"] == "LIVE")
    demo.shot("network-recovered")

    # ------------------------------------------------ AI mode smoke --------
    after_ai = demo.switch_to("AI", "c6-teleop-to-ai")
    ai_snap = wait_stats(demo, lambda s: s["ai"]["mounted"], 20, "AI panel mounted")
    demo.record("ai_mode", status=after_ai, ai=ai_snap["ai"])
    demo.checks["switch_teleop_ai"] = after_ai.get("mode") == "AI"
    demo.checks["ai_panel_mounted"] = bool(ai_snap["ai"]["mounted"])
    after_patrol = demo.switch_to("PATROL", "c6-ai-to-patrol")
    demo.record("back_to_patrol", status=after_patrol, patrol=after_patrol.get("patrolState"))
    demo.checks["switch_ai_patrol"] = after_patrol.get("mode") == "PATROL"
    demo.checks["patrol_checkpoint_kept"] = after_patrol.get("patrolState") in ("PAUSED",)
    try:
        click(cdp, "#patrol-resume")
        resumed = demo.wait_status(lambda r: r.get("patrolState") == "RUNNING", 60,
                                   "patrol resumed")
        demo.checks["patrol_resume_works"] = resumed.get("patrolState") == "RUNNING"
        finished = demo.wait_status(lambda r: r.get("patrolState") in
                                    ("COMPLETED", "INCOMPLETE", "FAILED", "STOPPED"),
                                    300, "patrol HOME->obs_A1->HOME finished", interval=1.0)
        demo.record("patrol_finished", status=finished)
        demo.checks["patrol_completed_home"] = (
            finished.get("patrolState") == "COMPLETED"
            and any("obs_A1" in str(name) for name in (finished.get("patrolCompleted") or [])))
    except TimeoutError:
        demo.checks["patrol_resume_works"] = False
        demo.checks["patrol_completed_home"] = False
    demo.shot("patrol-resumed")
    final = cdp.evaluate(DOM_STATS)
    final_probe = cdp.evaluate(PROBE, await_promise=True, timeout=30)
    errors = final.get("errors") or []
    demo.record("final", live=final["live"], mapMode=final["mapModeBadge"],
                dom=final["dom"], layers=final["layerButtons"],
                errors=errors)
    demo.record("final_telemetry", latest=telemetry_fields(final_probe["latest"]),
                scan=telemetry_fields(final_probe["scan"]),
                plan=telemetry_fields(final_probe["plan"]),
                mppi=telemetry_fields(final_probe["mppi"]),
                obstacle=final_probe["obstacle"])
    demo.checks["no_page_errors_end"] = not errors
    demo.checks["still_bound_to_run"] = all(
        final_probe[name]["run_id"] == run_id
        for name in ("latest", "scan", "plan", "mppi", "map"))
    demo.checks["still_live_at_end"] = (
        final_probe["latest"]["source"] == "LIVE"
        and final_probe["latest"]["served_file_age_ms"] is not None
        and final_probe["latest"]["served_file_age_ms"] <= 1500)
    demo.checks["telemetry_fields_present"] = all(
        final_probe[name].get("sequence") is not None
        for name in ("latest", "scan", "plan", "mppi"))
    demo.shot("final")

    # ------------------------------------------------ pause + teardown -----
    try:
        click(cdp, "#patrol-pause")
        demo.wait_status(lambda r: r.get("patrolState") in ("PAUSED", "COMPLETED",
                                                            "INCOMPLETE", "FAILED",
                                                            "STOPPED"), 30,
                         "patrol paused before teardown")
        demo.record("teardown_pause", ok=True)
    except Exception as error:
        demo.record("teardown_pause", ok=False, error=str(error))
    return demo.checks


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8887/")
    parser.add_argument("--dest", required=True)
    parser.add_argument("--live", required=True)
    parser.add_argument("--evidence", required=True)
    parser.add_argument("--timeout", type=float, default=2400.0)
    args = parser.parse_args()
    dest = to_windows(args.dest)
    live = resolve_live(to_windows(args.live), dest)
    evidence = to_windows(args.evidence)
    shots = evidence / "chrome"
    shots.mkdir(parents=True, exist_ok=True)
    chrome = None
    cdp = None
    result = {"url": args.url, "live": str(live), "checks": {}, "optional": {},
              "rows": [], "screenshots": [], "error": None}
    try:
        chrome = Chrome(CHROME)
        cdp = CDP(chrome.page_ws())
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        cdp.send("Emulation.setFocusEmulationEnabled", {"enabled": True})
        cdp.send("Page.addScriptToEvaluateOnNewDocument", {"source": ERROR_STUB})
        cdp.navigate(args.url, timeout=45)
        demo = Demo(cdp, shots, dest, evidence)
        result["checks"] = run(demo, live)
        result["optional"] = getattr(demo, "optional", {})
        result["rows"] = demo.rows
        result["screenshots"] = sorted(path.name for path in shots.glob("*.png"))
        result["ok"] = bool(result["checks"]) and all(result["checks"].values())
    except Exception as error:                 # evidence keeps the failure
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
            # Only the live marker stops the stage; dest keeps the archived copy.
            (folder / "control" / "finalize").touch()
        except OSError:
            pass
    print(json.dumps({"ok": result["ok"], "error": result["error"],
                      "checks": result["checks"], "optional": result["optional"]},
                     ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
