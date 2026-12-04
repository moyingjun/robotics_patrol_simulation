"""Replay the small W2.67-19 adapters onto their read-only source baselines."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent / 'gateway_adapters/web/static'
BASE17 = ROOT.parents[1] / 'frontend/workbench/static'
WEB = ROOT / 'web/static'


def change(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'Baseline anchor mismatch: {old[:120]}')
    return text.replace(old, new, 1)


def outputs():
    app = (BASE / 'app.js').read_text(encoding='utf-8')
    start = app.index('let voiceEvents = null;')
    end = app.index('// ------------------------------------------------------------------ api ---', start)
    app = app[:start] + '''let voiceEvents = null;
let obstacleControls = null;
let renderBrief = null;
let pollBusy = false;

function setupSprint() {
  const voice = document.createElement("section");
  voice.id = "w26719-voice";
  document.querySelector(".task-overview").after(voice);
  voiceEvents = mountVoice(voice);
  const summary = document.createElement("section");
  summary.id = "patrol-brief";
  summary.hidden = true;
  $("rail-page-task").prepend(summary);
  renderBrief = mountPatrolSummary({host: summary, onSelect: selectSlot,
    photoOf: validSlotPhoto, stationLabel});
  obstacleControls = mountObstacleControls({host: $("rail-page-task"),
    post: (body) => apiPost("/api/w2/demo/obstacle", body),
    drawFootprint: (value) => view.setObstaclePreview(value),
    ready: () => state.online && !archiveReadOnly() && !state.status?.system?.stop_latched});
  window.addEventListener("pagehide", () => { voiceEvents.destroy(); obstacleControls.destroy(); });
}

function stationLabel(id) {
  if (!id) return "—";
  return (state.context?.stations || []).find((row) => row.internal_id === id || row.id === id)?.name
    || "巡检观察站";
}

''' + app[end:]
    revisions = [
        ('import { createAnnouncer } from "/static/announcer.js";\nimport { createVoiceEvents } from "/static/voice-events.js";',
         'import { mountVoice } from "/static/voice-panel.js";\nimport { mountPatrolSummary } from "/static/patrol-summary.js";\nimport { mountObstacleControls } from "/static/obstacle-controls.js";'),
        ('  setupVoice();', '  setupSprint();'),
        ('async function apiGet(path) {\n  const response = await fetch(path, { cache: "no-store" });',
         'async function apiGet(path, {signal} = {}) {\n  const response = await fetch(path, { cache: "no-store", signal });'),
        ('    snap = await apiGet("/api/w2/slot-observations");',
         '    snap = await apiGet("/api/w2/slot-observations", {signal: AbortSignal.timeout(1400)});'),
        ('    // One normalized slot snapshot feeds both the map and the ledger.  A\n    // failure clears it; the detail never falls back to another run.\n    await refreshSlotSnapshot();\n    voiceEvents?.update(status);',
         '    voiceEvents?.update(status);'),
        ('    if (!state.telemetry.latest) accumulateTrail(status?.robot?.pose);\n  } catch (error) {',
         '''    if (!state.telemetry.latest) accumulateTrail(status?.robot?.pose);
    // Evidence fetch must not delay the safety/lease handling above.
    if (previousRun !== status.run_id || previousTask !== status.task_id) {
      state.slotSnapshot = null;
      renderSlotDetail();
      renderBrief?.(status, null);
    }
    await refreshSlotSnapshot();
  } catch (error) {'''),
        ('  badge.textContent = online ? source : "OFFLINE";', '  badge.textContent = online ? (isMock ? "离线样例" : "实时") : "未连接";'),
        ('    ? `正式仓库离线预览：${stationCount || 0} 个观察站、${state.context.slots?.length || 0} 个货位。归档地图，合成演示路线；不会驱动机器人。`',
         '    ? `离线验收：照片来自已归档的真实巡检。地图障碍仅作交互演示，不会驱动机器人。`'),
        ('    $("map-meta").textContent = `${context.map.width}×${context.map.height} @ ${(context.map.resolutionMm / 1000).toFixed(2)} m · ${String(context.map.mapDigest || context.map.map_digest || "").slice(0, 22)}`;',
         '    $("map-meta").textContent = `每格 ${(context.map.resolutionMm / 10).toFixed(0)} 厘米`;'),
        ('W2.67-18 货位观测候选 · 地图坐标 map / m', '巡检候选 · 地图距离以米计'),
        ('      if (previous) notice(`遥测已绑定新 run：${runId}`);', '      if (previous) notice("已切换到新的运行会话");'),
        ('  const backend = currentMode() === "PATROL" ? status.patrol : status.ai;\n  const id = status.task_id ?? backend?.task_id;', '  const id = status.task_id;'),
        ('(currentTaskId() === null || snap.task_id === currentTaskId())', 'snap.task_id === currentTaskId()'),
        ('|| !Array.isArray(snap.slots) || snap.source !== state.status?.source))', '|| !Array.isArray(snap.slots) || snap.source !== state.status?.slot_source))'),
        ('if (snap && exposedTask !== null && snap.task_id !== exposedTask)', 'if (snap && snap.task_id !== exposedTask)'),
        ('  meta.append(slotMetaRow("观察站", observation?.station_id || "—"));', '  meta.append(slotMetaRow("观察站", stationLabel(observation?.station_id)));'),
        ('  technicalBody.append(slotMetaRow("运行", snap.run_id));', '  technicalBody.append(slotMetaRow("运行", snap.run_id), slotMetaRow("内部站点", observation?.station_id || "—"));'),
        ('    frame.append(img);', '''    const photoLabel = document.createElement("span");
    photoLabel.className = "slot-photo-identity";
    photoLabel.textContent = slotId;
    const target = document.createElement("span");
    target.className = "slot-photo-target";
    target.setAttribute("aria-hidden", "true");
    target.hidden = !roi;
    frame.append(img, target, photoLabel);'''),
        ('  img.classList.toggle("is-roi", useRoi);', '''  img.classList.toggle("is-roi", useRoi);
  const target = frame.querySelector(".slot-photo-target");
  if (target && roi) {
    target.hidden = useRoi;
    target.style.left = `${((roi.x1 - viewX) / viewW) * 100}%`;
    target.style.top = `${((roi.y1 - viewY) / viewH) * 100}%`;
    target.style.width = `${((roi.x2 - roi.x1) / viewW) * 100}%`;
    target.style.height = `${((roi.y2 - roi.y1) / viewH) * 100}%`;
  }'''),
        ('  renderSlotDetail();\n  renderCamera();', '  renderSlotDetail();\n  renderBrief?.(state.status, snapshotValid() ? state.slotSnapshot : null);\n  renderCamera();'),
        ('async function poll() {\n  try {', 'async function poll() {\n  if (pollBusy) return;\n  pollBusy = true;\n  try {'),
        ('    const previousRun = state.statusRunId;', '    const previousTask = state.status?.task_id;\n    const previousRun = state.statusRunId;'),
        ('    state.status = status;\n    state.runId = status.run_id;\n    state.online = true;', '''    if (previousTask !== status.task_id) {
      state.slotSelected = null;
      state.slotPhotoZoom = 1;
      state.slotPhotoRoi = true;
      view.setSelection({slotId: null});
    }
    if (previousRun !== status.run_id) {
      const camera = $("camera-image");
      camera.removeAttribute("src");
      camera.hidden = true;
      obstacleControls?.reset();
      voiceEvents?.reset();
    }
    state.status = status;
    state.runId = status.run_id;
    state.online = true;
    obstacleControls?.update(status);'''),
        ('    voiceEvents?.reset();\n    // A page', '    voiceEvents?.reset();\n    obstacleControls?.reset();\n    // A page'),
        ('    gamepadModule?.updateStatus(null);\n  }\n  renderAll();', '    gamepadModule?.updateStatus(null);\n  } finally {\n    pollBusy = false;\n  }\n  renderAll();'),
        ('    onMapContextMenu: (point) => { void mapRightClick(point); },', '    onMapContextMenu: (point) => { if (!obstacleControls?.selecting()) void mapRightClick(point); },\n    onObstaclePoint: (point) => obstacleControls?.selectPoint(point),'),
        ('  document.querySelector(".camera-pip-source").textContent = "仅显示当前连接的相机帧";', '  document.querySelector(".camera-pip-source").textContent = "当前相机原始画面 · 可在货位详情查看带货位标识的本次照片";'),
        ('  $("camera-stamp").textContent = camera.ok ? `帧龄 ${camera.age_s}s` : "无新帧";\n  if (camera.ok) {',
         '  $("camera-stamp").textContent = state.online && camera.ok ? `帧龄 ${camera.age_s}s` : "无新帧";\n  if (state.online && camera.ok) {'),
        ('  } else if (!img.naturalWidth) {', '  } else if (!state.online || !img.naturalWidth) {'),
        ('    img.hidden = true;\n    $("camera-empty").hidden = false;', '    if (!state.online) img.removeAttribute("src");\n    img.hidden = true;\n    $("camera-empty").hidden = false;'),
        ('  img.onload = () => { img.hidden = false; $("camera-empty").hidden = true; };', '  img.onload = () => { if (state.online) { img.hidden = false; $("camera-empty").hidden = true; } };'),
    ]
    for original, revision in revisions:
        app = change(app, original, revision)
    yield 'app.js', app

    maps = (BASE / 'mapview.js').read_text(encoding='utf-8')
    maps = change(maps, '  // ------------------------------------------------------------- obstacle ---', '''  setObstaclePreview(preview) {
    this.obstaclePreview = preview;
    this.renderObstacle();
  }

  // ------------------------------------------------------------- obstacle ---''')
    maps = change(maps, '''    const layer = this.layer.obstacle;
    layer.replaceChildren();''', '''    const layer = this.layer?.obstacle;
    if (!layer || !this.context) return;
    layer.replaceChildren();
    const preview = this.obstaclePreview;
    if (preview) {
      const point = this.worldToMap({x_mm: preview.pose_map[0] * 1000, y_mm: preview.pose_map[1] * 1000});
      const size = preview.size_m * 1000 / this.context.map.resolutionMm;
      layer.append(svgElement("rect", {x: point.x - size / 2, y: point.y - size / 2,
        width: size, height: size, class: "obstacle-preview-mark", "data-valid": preview.valid}));
    }''')
    maps = change(maps, '    const halfCells = (0.42 / (map.resolutionMm / 1000));       // 0.84 m pallet footprint', '    const halfCells = 400 / map.resolutionMm;       // 0.80 m pallet footprint')
    maps = change(maps, '''      if (this.clickBlocked()) return;
      const station''', '''      if (this.clickBlocked()) return;
      const obstaclePoint = this.eventToWorld(event);
      if (obstaclePoint && this.handlers.onObstaclePoint?.(obstaclePoint)) {
        event.stopImmediatePropagation();
        return;
      }
      const station''')
    maps = change(maps, '      group.append(svgElement("title", {}, detail));',
                  "      // data-tooltip already shows the map's hint; a title would add a native duplicate.")
    maps = change(maps, '      group.append(svgElement("title", {}, `${station.label} · ${station.name}`));',
                  '      // Like slots, stations have a custom hint and an accessible name already.')
    maps = change(maps, '''    this.tooltip.style.left = `${Math.max(8, Math.min(stageRect.width - 260, x))}px`;
    this.tooltip.style.top = `${Math.max(8, y)}px`;''',
                  '''    this.tooltip.style.left = `${Math.max(8, Math.min(stageRect.width - this.tooltip.offsetWidth - 8, x))}px`;
    this.tooltip.style.top = `${Math.max(8, Math.min(stageRect.height - this.tooltip.offsetHeight - 8, y))}px`;''')
    yield 'mapview.js', maps

    voice = (BASE17 / 'voice-events.js').read_text(encoding='utf-8')
    voice = change(voice, '      if (destroyed || !status?.run_id) return;', '      if (destroyed || status?.source !== "LIVE" || !status.run_id) return;')
    voice = change(voice, 'inventory: structuredClone(status.inventory || {}) };', 'inventory: structuredClone(status.inventory || {}), clock: status.now };')
    voice = change(voice, 'if (PAUSED(now) && !PAUSED(old)) emit("MISSION_PAUSED", next.run, now.task_id);', 'if (PAUSED(now) && !PAUSED(old) && !next.stop) emit("MISSION_PAUSED", next.run, now.task_id, undefined, {}, next.clock);')
    voice = change(voice, 'if (!PAUSED(now) && PAUSED(old) && ACTIVE.has(now.phase)) emit("MISSION_RESUMED", next.run, now.task_id);', 'if (!PAUSED(now) && PAUSED(old) && ACTIVE.has(now.phase) && !next.stop) emit("MISSION_RESUMED", next.run, now.task_id, undefined, {}, next.clock);')
    voice = change(voice, '          if (now.phase === "STOPPED" && !PAUSED(now)) emit("MISSION_STOPPED", next.run, now.task_id, undefined, {}, "stop");\n        }', '''        }
        if (now.phase === "STOPPED" && next.stop && (old.phase !== "STOPPED" || !previous.stop)) {
          emit("MISSION_STOPPED", next.run, now.task_id, undefined, {}, "stop");
        }''')
    voice = change(voice, 'if (now.phase === "COMPLETED")', 'if (now.phase === "COMPLETED" && !PAUSED(now))')
    voice = change(voice, 'if (now.phase === "RETURNING_HOME" && !PAUSED(now))',
                   'if (now.phase === "RETURNING_HOME" && !PAUSED(now) && !old.home_paused)')
    yield 'voice-events.js', voice

    obstacle = (ROOT / 'workers/obstacle/obstacle.mjs').read_text(encoding='utf-8')
    start = obstacle.index('    if (\n      canConfirm() &&')
    end = obstacle.index('    startPreview(parsed);', start)
    obstacle = obstacle[:start] + '    // Only the explicit confirm button sends a placement request.\n' + obstacle[end:]
    obstacle = change(obstacle, '   * First click on a spot previews it; clicking the same valid spot again\n   * confirms the placement (sending only the selected metres).  While a', '   * A click only previews a spot. Confirmation is a separate UI action. While a')
    yield 'obstacle.mjs', obstacle


if __name__ == '__main__':
    files = list(outputs())
    for name, text in files:
        with (WEB / name).open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(text)
        print(name)
