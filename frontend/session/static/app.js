// W2.67-16 driving workbench: WASD arcade driving and MOBA-style map point
// navigation on top of the accepted C6 three-mode page.
// The page only calls /api/w2/* ; every motion effect is decided by the
// backend (Phase A operator, Motion Arbiter, W2.60 MissionEngine).  The
// browser never publishes /cmd_vel and never computes a substitute path:
// the orange route is the nav_msgs/Path returned by Nav2 ComputePathToPose.

import { MapView, displayRack, displaySlot } from "/static/mapview.js";
import { createCameraView } from "/static/camera-view.mjs";
import { mountCameraPip } from "/static/camera-pip.js";
import { TaskResults } from "/static/task-results.js";
import { mountVoice } from "/static/voice-panel.js";
import { mountPatrolSummary } from "/static/patrol-summary.js";
import { mountLlmPatrol } from "/static/llm-patrol.js";
import { mountObstacleDrag } from "/static/obstacle-drag.mjs";
import { mountObstacleControls } from "/static/obstacle-controls.js";
// Gamepad support stays archived; no gamepad module is mounted or polled.
import { AITaskPanel } from "/static/ai-task.js";
import { RegionSelection } from "/static/region-selection.js";
import { TelemetryClient, formatAge, LAYER_LABELS } from "/static/telemetry.js";

const MODES = ["PATROL", "TELEOP", "AI"];
const MODE_LABEL = { PATROL: "自动巡检", TELEOP: "人工驾驶", AI: "AI 自主任务" };
const PHASE_TEXT = {
  READY: "就绪", SWITCH_REQUESTED: "请求切换", QUIESCING: "回收旧模式控制权",
  SETTLING: "物理停稳确认", AUTHORITY_TRANSFER: "授予新控制权",
  SWITCH_FAILED: "切换失败",
  // Coordinator step events use lowercase labels in the step list.
  requested: "请求切换", quiescing: "回收旧模式控制权", patrol_paused: "巡检已暂停",
  teleop_released: "驾驶租约已释放", ai_cancelled: "AI 任务已取消",
  settling: "等待物理停稳", settled: "物理停稳确认",
  authority_transferred: "控制权已授予", ready: "切换完成", failed: "切换失败",
  noop: "目标模式与当前一致",
};
const STATE_TEXT = {
  OCCUPIED: "占用", EMPTY: "空置", UNKNOWN: "未判定",
};
// Frozen normalization contract w26718.slot_observations.v1.  The map and the
// ledger both render this one snapshot; the old inventory is never used as a
// substitute when the contract is missing or stale.
const SLOT_STATUS_TEXT = {
  ANOMALY: "异常", REVIEW_REQUIRED: "待复核", OCCUPIED: "有货", EMPTY: "空置",
  PENDING: "待确认", UNOBSERVED: "未观察",
};
const SLOT_STATUS_CLASS = {
  ANOMALY: "is-status-anomaly", REVIEW_REQUIRED: "is-status-review-required", OCCUPIED: "is-status-occupied",
  EMPTY: "is-status-empty", PENDING: "is-status-pending",
  UNOBSERVED: "is-status-unobserved",
};
const SLOT_REASON_TEXT = {
  NOT_OBSERVED: "本次任务尚未观测该货位",
  NOT_DETECTED: "未解出货位标记",
  NO_MARKER: "未检出状态标记",
  LOW_QUALITY: "标记证据不足",
  OCCLUDED: "货位被遮挡，需要人工复核",
  OCCLUSION: "货位被遮挡，需要人工复核",
  CONTRADICTORY_MARKERS: "标记相互矛盾，需要人工复核",
  MULTIPLE_OBJECTS: "多个货箱归属同一货位，需要人工复核",
  WRONG_SLOT_PLACARD: "看到其他货位标牌",
  UNKNOWN_OBJECT: "货箱身份未登记",
  UNCONFIRMED: "本次证据不足以确认有货或空置",
  WRONG_LOCATION: "货箱位于其他货位",
  UNEXPECTED_ITEM: "发现清单外的货箱",
  OCCUPANCY_MISMATCH: "现场占用状态与清单不符",
  MISSING_ITEM: "本次观测未找到预期货箱",
  MISMATCHED_BIN_LABEL: "货箱标记与记录不符",
};
const SLOT_COLOR_NAMES = new Set(["red", "orange", "yellow", "green", "cyan", "blue",
  "purple", "pink", "white", "gray", "black", "brown"]);
const SLOT_COLOR_TEXT = {
  red: "红色", orange: "橙色", yellow: "黄色", green: "绿色", cyan: "青色", blue: "蓝色",
  purple: "紫色", pink: "粉色", white: "白色", gray: "灰色", black: "黑色", brown: "棕色",
};
const PATROL_TEXT = {
  IDLE: "待命", RUNNING: "运行中", PAUSING: "正在暂停", PAUSED: "已暂停并停稳", RETURNING_HOME: "返回 HOME",
  COMPLETED: "已完成", INCOMPLETE: "未完成", ABORTED_SAFE_HOME: "异常，已安全返航",
  STOPPED: "已停止", FAILED: "失败", STARTING: "启动中", REJECTED: "已拒绝",
};
const STATION_TEXT = {
  PENDING: "待执行", NAVIGATING: "前往中", NAV_RETRY: "重试导航", OBSERVING: "观察中",
  VISION_WAIT: "等待视觉", OBS_RETRY: "重试观察", DONE: "已完成",
  SKIPPED_DONE: "续跑已跳过", FAILED_NAV: "导航失败", OBS_DEGRADED: "观察不完整",
  CANCELED: "已取消", FAILED: "失败",
};

const $ = (id) => document.getElementById(id);
const esc = (value) => String(value ?? "").replace(/[&<>"']/g, (char) => (
  { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[char]
));

const state = {
  context: null,
  status: null,
  map: null,
  online: false,
  runId: "",
  aiGoals: [],
  drafts: {
    AI: { id: crypto.randomUUID(), revision: 0, preview: null, busy: false, note: "" },
    PATROL: { id: crypto.randomUUID(), revision: 0, preview: null, busy: false, note: "" },
  },
  patrolSelected: null,
  aiReturnHome: false,
  aiSource: null,
  aiNote: "",
  lastMode: null,
  // WASD driving: one lease per driving session, a zero frame is confirmed
  // before the lease is released, and no key is ever sent directly to Nav2.
  keyboard: { session: null, sessionAt: 0, keys: new Set(), timer: null, brake: false,
              claiming: false, releaseArmed: false, lastInput: 0, generation: 0 },
  // Manual map-point navigation (inside the TELEOP page, not a fourth mode).
  navPending: null,
  navBusy: false,
  navError: "",
  railPage: null,
  railManual: false,
  // The old inline gamepad polling stays dormant; Codex's module owns browser
  // and USB input, one frame in flight, and the same /api/w2/teleop lease.
  gamepad: { session: null, last: 0, raf: null, buttons: [], gear: "MEDIUM", deadman: false },
  gamepadUi: null,
  switchPending: null,
  stopSent: false,
  manipulatingCamera: false,
  trail: [],
  // C6 telemetry: per-layer entries from the read-only collector, the
  // overall freshness state, independent map-layer toggles, and the open
  // state of the A-E diagnostics groups.
  telemetry: {},
  telemetryOverall: { state: "NOT_AVAILABLE", ageMs: null },
  layers: {
    scan: true, trail: true, plan: true, mppi: true, mapUpdates: true,
    costmapLocal: false, costmapGlobal: false, candidates: false,
    obstacle: true, preview: true,
  },
  diag: { A: true, B: true, C: true, D: true, E: true },
  demoMode: false,
  statusRunId: "",
  mapMode: "UNKNOWN",
  mapPublishers: null,
  // Single normalized slot snapshot (w26718.slot_observations.v1), the
  // selection that opens the right-rail detail, and the last fetch error.
  slotSnapshot: null,
  slotError: "",
  slotSelected: null,
  slotPhotoZoom: 1,
  slotPhotoRoi: true,
};

let gamepadModule = null; // Deliberately never mounted in this candidate.
let cameraPip = null;
let aiRegion = null;
let aiPanel = null;
let taskResults = null;
let voiceEvents = null;
let obstacleControls = null;
let recheckPanel = null, recheckRoute = null;
let renderBrief = null;
let pollBusy = false;

function setupSprint() {
  const voice = document.createElement("section");
  const categories = document.createElement("p");
  const backup = document.createElement("p");
  backup.id = "w268-backup-status";
  const verification = document.createElement("p");
  verification.id = "w268-verification-status";
  document.querySelector(".task-overview").after(verification, backup);
  document.querySelector(".task-overview").after(categories);
  categories.after(backup);
  categories.after(verification);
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
    ready: () => state.online && evidenceOrigin(state.status) !== "ARCHIVE" && !archiveReadOnly() && !state.status?.system?.stop_latched});
  const drag = mountObstacleDrag({layer: $("map-overlay"), enabled: obstacleControls.canDrag,
    pointAt: (event) => view.eventToWorld(event), previewAt: obstacleControls.dragPoint,
    commitAt: obstacleControls.dropPoint, cancelPreview: obstacleControls.cancelDrag});
  obstacleControls.onResetDrag = drag.reset;
  recheckPanel = mountLlmPatrol({host: document.querySelector(".task-overview").parentElement,
    post: apiPost, stationLabel,
    route: (value) => { recheckRoute = value; renderMap(); }});
  window.addEventListener("pagehide", () => { voiceEvents.destroy(); drag.destroy(); obstacleControls.destroy(); });
}

function stationLabel(id) {
  if (!id) return "—";
  return (state.context?.stations || []).find((row) => row.internal_id === id || row.id === id)?.name
    || "巡检观察站";
}

// ------------------------------------------------------------------ api ---
async function apiGet(path, {signal} = {}) {
  const response = await fetch(path, { cache: "no-store", signal });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
  return payload;
}

async function apiPost(path, body) {
  if (archiveReadOnly()) throw new Error("只读观测页面");
  const response = await fetch(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ run_id: state.runId, ...body }),
  });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) {
    const error = new Error(payload.error || `HTTP ${response.status}`);
    error.payload = payload;
    throw error;
  }
  return payload;
}

// --------------------------------------------------------------- status ---
function currentMode() {
  return state.status?.mode?.current || "PATROL";
}

function setBadge(el, text, status) {
  el.textContent = text;
  el.dataset.status = status || "IDLE";
}

// ------------------------------------------------------------ rail tabs ---
function railPageFor() { return "task"; }

// Reuse all existing control IDs and renderers while arranging one workspace.
function setupWorkbench() {
  const top = document.querySelector(".topbar");
  top.insertBefore(document.querySelector(".mode-tabs"), document.querySelector(".topbar-meta"));
  document.body.append($("switch-banner"));
  document.querySelector(".brand h1").textContent = "仓储巡检 · 货位观测";
  $("evidence-badge").textContent = "未连接";
  $("evidence-badge").dataset.level = "OFFLINE";
  const diagnostics = $("diag-body");
  const technical = document.createElement("div");
  technical.className = "topbar-meta";
  for (const id of ["system-badges", "run-id", "mode-chip", "authority-chip"]) technical.append($(id));
  const overview = document.createElement("section");
  overview.className = "task-overview";
  overview.setAttribute("aria-label", "共享任务状态");
  overview.append(document.querySelector(".status-primary"));
  document.querySelector(".c6-rail").prepend(overview);
  document.querySelector(".map-underbar").prepend($("robot-pose").closest(".status-item"));
  diagnostics.prepend(technical, document.querySelector(".status-strip"), document.querySelector(".live-card"));
  const task = $("rail-page-task");
  task.prepend($("nav-dock"), document.querySelector('[data-panel="TELEOP"]'));
  diagnostics.append($("rail-drive-empty"));
  $("rail-drive-empty").textContent = "WASD 驾驶仅在人工驾驶模式下可用。";
  const results = $("rail-page-drive");
  results.setAttribute("aria-label", "结果");
  results.append(document.querySelector(".anomaly-card"));
  const tabs = document.querySelector(".rail-tabs");
  tabs.prepend(tabs.querySelector('[data-page="task"]'));
  tabs.querySelector('[data-page="drive"]').textContent = "结果";
  tabs.querySelector('[data-page="stock"]').textContent = "观测台账";
  $("inventory-title").textContent = "实际观测台账";
  document.querySelector(".inventory-card .subtext").textContent = "只读观测记录；未知表示尚未可靠识别。";
  $("teleop-joy").closest("div").hidden = true;
  const layers = document.createElement("details");
  layers.className = "map-layers";
  const summary = document.createElement("summary");
  summary.textContent = "图层";
  layers.append(summary, $("layer-bar"));
  $("map-stage").append(layers);
  const legend = document.createElement("details");
  legend.className = "map-legend";
  const legendSummary = document.createElement("summary");
  legendSummary.textContent = "图例";
  legend.append(legendSummary, document.querySelector(".c6-legend"));
  document.querySelector(".map-underbar").prepend(legend);
  const regionInfo = document.createElement("span");
  regionInfo.id = "region-info";
  document.querySelector(".map-stats").prepend(regionInfo);
  $("map-title").textContent = "仓库地图";
  document.querySelector(".c6-map-card").append($("map-help"));
  $("cursor-info").textContent = "悬停查看 map 坐标（m）";
  $("view-info").textContent = "全图 · 1.00×";
  $("map-follow").dataset.active = "false";
  $("camera-title").textContent = "机器人相机";
  document.querySelector(".camera-pip-source").textContent = "当前相机原始画面 · 可在货位详情查看带货位标识的本次照片";
  document.querySelector('[data-panel="TELEOP"] > .hint').textContent = "W 前进、S 后退、A 左转、D 右转，可组合转弯。松键停车并释放；右键地图预览导航。";
  document.querySelector('[data-panel="PATROL"] > .hint').textContent = "选择巡检范围，预览后开始。暂停后可从检查点继续。";
  document.querySelector('[data-panel="AI"] > .hint').textContent = "规则解析模式：输入任务或在地图上选择多个目标，再预览路线。";
  document.querySelector(".footer span").textContent = "巡检候选 · 地图距离以米计";
  if (archiveReadOnly()) {
    $("map-stage").after(slotMapLegend());
  }
}

// Two separate keys: slot status (five rules, unchanged) and goods appearance
// colour taken from this task's photos.  Colour never implies status.
function slotMapLegend() {
  const details = document.createElement("details");
  const summary = document.createElement("summary");
  summary.textContent = "货位图例";
  details.className = "slot-map-help";
  const key = document.createElement("div");
  key.className = "slot-map-legend";
  const status = document.createElement("section");
  status.className = "slot-map-key";
  status.setAttribute("aria-label", "货位状态图例");
  const statusTitle = document.createElement("b");
  statusTitle.textContent = "货位状态";
  status.append(statusTitle);
  for (const [value, label] of Object.entries({UNOBSERVED: "未观测", EMPTY: "确认空置", FAILED: "观察失败或受阻跳过", OCCUPIED: "正常有货", ANOMALY: "已确认异常", REVIEW_REQUIRED: "待复核"})) {
    const item = document.createElement("span");
    item.dataset.observationStatus = value;
    item.textContent = label;
    status.append(item);
  }
  const color = document.createElement("section");
  color.className = "slot-color-key";
  color.id = "slot-color-key";
  color.setAttribute("aria-label", "货物外观颜色图例");
  const colorTitle = document.createElement("b");
  colorTitle.textContent = "货物外观颜色 · 来自本次巡检照片";
  color.append(colorTitle);
  key.append(status, color);
  fillSlotColorKey(color);
  details.append(summary, key);
  const stage = document.createElement("span");
  stage.id = "slot-map-stage-status";
  stage.setAttribute("role", "status");
  const guide = document.createElement("div");
  guide.className = "slot-map-guide";
  guide.append(stage, details);
  return guide;
}

// Only colours that actually appear in this task's snapshot are keyed; the key
// is derived from the photo classification, never a preset palette.
function fillSlotColorKey(color) {
  for (const item of [...color.children].slice(1)) item.remove();
  const origin = evidenceOrigin(state.status);
  color.querySelector("b").textContent = "货物外观颜色" + ({
    ARCHIVE: " · 来自归档照片", LIVE: " · 来自本次巡检照片", MOCK: " · 演示样例",
  }[origin] || "");
  const seen = [];
  for (const row of state.slotSnapshot?.slots || []) {
    const name = slotColorName(row);
    if (name && !seen.includes(name)) seen.push(name);
  }
  for (const name of seen) {
    const item = document.createElement("span");
    item.dataset.color = name;
    item.textContent = SLOT_COLOR_TEXT[name];
    color.append(item);
  }
  if (!seen.length) {
    const item = document.createElement("span");
    item.className = "is-unknown";
    item.textContent = "颜色暂未识别";
    color.append(item);
  }
}

function refreshSlotColorKey() {
  const color = document.getElementById("slot-color-key");
  if (color) fillSlotColorKey(color);
}

function applyRailPage() {
  const page = archiveReadOnly() ? "stock" : state.railPage || railPageFor(currentMode());
  for (const tab of document.querySelectorAll(".rail-tab")) {
    const active = tab.dataset.page === page;
    tab.dataset.active = String(active);
    tab.setAttribute("aria-selected", String(active));
    tab.tabIndex = active ? 0 : -1;
  }
  for (const panel of document.querySelectorAll(".rail-page")) {
    panel.hidden = panel.dataset.page !== page;
  }
}

function evidenceOrigin(status) {
  if (status?.evidence_origin === "ARCHIVE" && ["ARCHIVE", "MOCK"].includes(status.source)) return "ARCHIVE";
  if (status?.evidence_origin === "LIVE" && status.source === "LIVE") return "LIVE";
  return status?.source === "MOCK" ? "MOCK" : null;
}

function renderTop() {
  const status = state.status;
  const online = Boolean(status) && state.online;
  const source = status?.source || "—";
  const isMock = source === "MOCK";
  $("connection").dataset.online = String(online);
  const origin = online ? evidenceOrigin(status) : null;
  $("connection").textContent = online ? ({LIVE: "实时连接", ARCHIVE: "归档连接", MOCK: "样例连接"}[origin]
    || "来源待核验") : "连接中断，正在重试";
  const cameraNote = document.querySelector(".camera-pip-source");
  if (cameraNote) cameraNote.textContent = ({ARCHIVE: "离线归档不提供实时相机，可在货位详情查看归档照片。",
    MOCK: "MOCK 样例不提供真实相机或照片。", LIVE: "实时原始画面；对应货位照片在货位详情中查看。"}[origin] || "相机未连接");
  const badge = $("evidence-badge");
  badge.textContent = online ? ({LIVE: "实时巡检", ARCHIVE: "历史巡检归档", MOCK: "离线样例"}[origin]
    || "来源待核验") : "未连接";
  badge.dataset.level = origin || "OFFLINE";
  const scopeNote = $("mock-scope-note");
  scopeNote.hidden = !isMock;
  const stationCount = state.context?.stations?.length;
  scopeNote.textContent = origin === 'ARCHIVE'
    ? '真实历史归档，只读回看。要测试补检与障碍交互，请打开 MOCK 工作台。'
    : `MOCK 交互样例${stationCount ? `：${stationCount} 个观察站` : ""}。无真实照片，不会驱动机器人。`;
  $("run-id").textContent = status?.run_id || "—";
  const system = status?.system || {};
  $("sys-ros").dataset.ok = String(Boolean(system.ros));
  $("sys-gazebo").dataset.ok = String(Boolean(system.gazebo));
  $("sys-nav2").dataset.ok = String(Boolean(system.nav2));
  const mode = currentMode();
  const chip = $("mode-chip");
  chip.dataset.mode = mode;
  chip.textContent = MODE_LABEL[mode] || mode;
  const owner = status?.robot?.owner;
  const authority = $("authority-chip");
  authority.textContent = system.stop_latched ? "STOP 锁存"
    : owner ? `控制权：${owner}` : "控制权：空闲";
  authority.dataset.danger = String(Boolean(system.stop_latched));
  for (const tab of document.querySelectorAll(".mode-tab")) {
    tab.dataset.active = String(tab.dataset.mode === mode);
    tab.setAttribute("aria-selected", String(tab.dataset.mode === mode));
  }
  for (const panel of document.querySelectorAll(".mode-panel")) {
    panel.hidden = panel.dataset.panel !== mode;
  }
  const previousMode = state.lastMode;
  state.lastMode = mode;
  if (!state.railPage || (previousMode && previousMode !== mode)) {
    // A mode change chooses its natural page; a manual tab choice survives
    // until the next mode change.
    state.railPage = railPageFor(mode);
    state.railManual = false;
  }
  applyRailPage();
  $("rail-drive-empty").hidden = mode === "TELEOP";
  $("rail-task-empty").hidden = mode !== "TELEOP";
  if (previousMode && previousMode !== mode) {
    editTask("AI");
    editTask("PATROL");
  }
  $("stop-button").disabled = Boolean(system.stop_latched) || state.stopSent;
  $("stop-button").textContent = system.stop_latched ? "STOP 锁存" : "STOP";
  const switching = status?.mode?.switch || {};
  const banner = $("switch-banner");
  const phase = switching.phase || "READY";
  const busy = Boolean(switching.busy);
  banner.hidden = !busy && phase === "READY" && !switching.error;
  banner.dataset.phase = phase;
  if (!banner.hidden) {
    $("switch-text").textContent = phase === "SWITCH_FAILED"
      ? `切换失败：${switching.error?.reason || "未知"}（${switching.error?.detail || ""}）`
      : `模式切换：${MODE_LABEL[switching.origin] || "?"} → ${MODE_LABEL[switching.target] || "?"} · ${PHASE_TEXT[phase] || phase}`;
    for (const node of document.querySelectorAll(".switch-track i")) {
      const order = ["SWITCH_REQUESTED", "QUIESCING", "SETTLING", "AUTHORITY_TRANSFER", "READY"];
      const target = order.indexOf(phase);
      const idx = order.indexOf(node.dataset.step);
      node.dataset.state = phase === "SWITCH_FAILED" ? "failed"
        : idx < target ? "done" : idx === target ? "active" : "pending";
    }
  }
  const steps = $("switch-steps");
  steps.replaceChildren();
  if (busy || phase === "SWITCH_FAILED") {
    for (const row of (switching.steps || []).slice(-8)) {
      const li = document.createElement("li");
      li.textContent = `${PHASE_TEXT[row.event] || row.event}${row.detail ? ` · ${row.detail}` : ""}`;
      steps.append(li);
    }
  }
}

function renderStatusStrip() {
  const status = state.status;
  const patrol = status?.patrol || {};
  const mode = currentMode();
  const taskState = $("task-state");
  if (mode === "TELEOP") {
    const nav = status?.manual_nav || {};
    taskState.textContent = nav.phase === "NAVIGATING" ? "地图导航中"
      : nav.phase === "PREVIEW" ? "路线预览（未执行）"
      : nav.phase === "CANCELING" ? "正在取消导航"
      : status?.teleop?.owner ? "人工驾驶中" : "WASD 直接接管";
    $("task-label").textContent = nav.phase === "NAVIGATING"
      ? `剩余直线 ${Number(nav.remaining_m ?? 0).toFixed(2)} m · Esc 取消`
      : nav.phase === "PREVIEW"
        ? `${nav.plan?.planner === "nav2_compute_path_to_pose" ? "Nav2 路线" : "MOCK 预览"} `
          + `${Number(nav.plan?.length_m ?? 0).toFixed(2)} m · 确认后前往`
        : status?.teleop?.owner ? `租约 ${status.teleop.lease_client || ""}`
        : "按 W/A/S/D 开始 · 右键地图点选导航";
  } else {
    const isPatrol = mode === "PATROL";
    const backend = isPatrol ? patrol : status?.ai || {};
    const phase = (isPatrol ? backend.state : backend.phase) || "IDLE";
    const active = isPatrol
      ? patrol.engine_alive || patrol.pending || patrol.home_paused || patrol.pause_requested
        || ["STARTING", "RUNNING", "PAUSING", "PAUSED", "RETURNING_HOME"].includes(phase)
      : ["RUNNING", "CANCELING"].includes(phase);
    const blocked = taskOverviewBlock();
    if (blocked) {
      taskState.textContent = blocked.label;
      $("task-label").textContent = blocked.detail;
    } else if (active || (phase !== "IDLE" && draftOwnsBackendResult(mode, backend))) {
      taskState.textContent = isPatrol ? (PATROL_TEXT[phase] || phase) : `AI：${phase}`;
      $("task-label").textContent = isPatrol
        ? patrol.label || `进度 ${(patrol.completed || []).length}/${(patrol.station_order || []).length || 4}`
        : `${(backend.goals || []).length} 个目标`;
      if (isPatrol) {
        const station = Object.entries(patrol.stations || {}).find(([, value]) =>
          ["NAVIGATING", "NAV_RETRY", "OBSERVING", "OBS_RETRY"].includes(value));
        if (station && !patrol.pause_requested && phase !== "RETURNING_HOME") {
          const [name, step] = station;
          $("task-label").textContent = `${stationLabel(name)} · ${STATION_TEXT[step] || step}`;
        }
        if (patrol.terminal_note || patrol.error) {
          $("task-label").textContent = patrol.terminal_note || patrol.error;
        }
      }
    } else {
      const draft = draftOverview(mode);
      taskState.textContent = draft ? `${isPatrol ? "巡检" : "AI"} · ${draft.label}` : (isPatrol ? "待命" : "AI 空闲");
      $("task-label").textContent = draft?.detail || (isPatrol ? "选择观察站后可预览" : "在地图上选点或选择观察站");
    }
  }
  // Prefer the TF-derived telemetry pose (5 Hz) when it is fresh; the C5
  // operator pose remains the fallback before the collector's first frame.
  const freshPose = telemetryPose();
  const pose = freshPose || status?.robot?.pose;
  $("robot-pose").textContent = pose
    ? `${(pose.x_mm / 1000).toFixed(2)}, ${(pose.y_mm / 1000).toFixed(2)} · ${(pose.yaw_urad / 1e6 * 180 / Math.PI).toFixed(0)}°${freshPose ? " · TF" : ""}`
    : "无定位";
  const twist = state.telemetry.latest?.data?.odom_twist;
  const velocity = status?.robot?.velocity;
  $("robot-velocity").textContent = twist
    ? `实测 v ${Number(twist.linear || 0).toFixed(2)} m/s · ω ${Number(twist.angular || 0).toFixed(2)} rad/s`
    : velocity
      ? `v ${Number(velocity.linear || 0).toFixed(2)} m/s · ω ${Number(velocity.angular || 0).toFixed(2)} rad/s`
      : "速度 —";
  $("control-owner").textContent = status?.robot?.owner || "空闲";
  $("control-detail").textContent = status?.system?.restful ? "已停稳" : "运动中/未停稳";
  $("map-revision").textContent = (status?.map?.version || "—").slice(0, 18);
  $("map-datum").textContent = status?.map?.datum ? `map = world + (${status.map.datum.slice(0, 2).join(", ")})` : "—";
  const started = state.bootAt ? Math.max(0, (performance.now() - state.bootAt) / 1000) : 0;
  $("run-clock").textContent = `${Math.floor(started / 60)}:${String(Math.floor(started % 60)).padStart(2, "0")}`;
}

// ------------------------------------------------------------ telemetry ---
let telemetryClient = null;

function telemetryPose() {
  const latest = state.telemetry.latest;
  if (latest?.state === "LIVE" && latest.data?.pose) return latest.data.pose;
  return null;
}

function applyMapMode(mode, publishers) {
  if (!mode) return;
  state.mapMode = mode;
  if (publishers) state.mapPublishers = publishers;
  const badge = $("map-mode-badge");
  if (!badge) return;
  badge.dataset.mode = mode;
  badge.textContent = mode === "SLAM_ONLINE" ? "SLAM_ONLINE · slam_toolbox"
    : mode === "STATIC_MAP" ? "STATIC_MAP · map_server"
    : "地图模式 UNKNOWN";
  const who = (state.mapPublishers || []).join(", ");
  badge.title = who ? `实际 /map 发布者：${who}` : "尚未取得 /map 发布者信息";
  const live = $("live-mapmode");
  if (live) {
    live.textContent = mode === "SLAM_ONLINE" ? "SLAM_ONLINE（在线建图）"
      : mode === "STATIC_MAP" ? "STATIC_MAP（静态地图，非在线 SLAM）"
      : "UNKNOWN（未识别发布者）";
  }
}

function freshChip(label, stateName, text) {
  const chip = document.createElement("span");
  chip.className = "fresh-chip";
  chip.dataset.state = stateName;
  const qualifier = {STALE: "已过期", DISCONNECTED: "已断开", NOT_AVAILABLE: "暂无",
    ARCHIVE: "归档", MOCK: "样例"}[stateName];
  chip.textContent = [label, qualifier, text === "—" ? null : text].filter(Boolean).join(" ");
  return chip;
}

function renderFreshStrip() {
  const strip = $("fresh-strip");
  if (!strip) return;
  strip.replaceChildren();
  const nameState = (name) => (telemetryClient ? telemetryClient.layerState(name)
    : state.telemetry[name]?.state || "NOT_AVAILABLE");
  const ageText = (name) => {
    const age = telemetryClient ? telemetryClient.ageMs(name) : null;
    return age === null ? "—" : formatAge(age);
  };
  for (const [name, label] of [["scan", "激光"], ["latest", "位姿"],
                               ["plan", "全局"], ["mppi", "MPPI"]]) {
    if (state.layers[name] === false) continue;
    strip.append(freshChip(label, nameState(name), ageText(name)));
  }
  if (state.layers.obstacle) {
    strip.append(freshChip("障碍", nameState("obstacle"), ageText("obstacle")));
  }
  if (state.layers.costmapLocal) {
    strip.append(freshChip("局部代价", nameState("costmapLocal"), ageText("costmapLocal")));
  }
  if (state.layers.costmapGlobal) {
    strip.append(freshChip("全局代价", nameState("costmapGlobal"), ageText("costmapGlobal")));
  }
  const mapState = nameState("map");
  strip.append(freshChip("地图", mapState, mapState === "STATIC" ? "静态" : ageText("map")));
}

function renderLiveCard() {
  const overall = state.telemetryOverall || { state: "NOT_AVAILABLE" };
  const badge = $("live-quality");
  if (badge) {
    const text = {
      LIVE: "LIVE 实时", STALE: "STALE 数据过旧",
      DISCONNECTED: "已断开", NOT_AVAILABLE: "暂无实时遥测", ARCHIVE: "归档遥测", MOCK: "样例遥测",
    }[overall.state] || overall.state;
    badge.textContent = text;
    badge.dataset.status = overall.state;
  }
  const source = $("live-source");
  if (source) {
    source.textContent = {LIVE: "实时遥测 · 只读订阅", ARCHIVE: "归档遥测", MOCK: "演示遥测"}[overall.source]
      || "暂无遥测来源";
  }
  const latest = state.telemetry.latest?.data;
  const pose = latest?.pose;
  $("live-pose").textContent = pose && telemetryClient
    ? `${(pose.x_mm / 1000).toFixed(2)}, ${(pose.y_mm / 1000).toFixed(2)} m · ${(pose.yaw_urad / 1e6 * 180 / Math.PI).toFixed(0)}° · ${formatAge(telemetryClient.ageMs("latest"))}`
    : latest ? "无 TF 定位" : "—";
  const odom = latest?.odom_twist;
  const cmd = latest?.cmd_vel;
  $("live-velocity").textContent = odom
    ? `实测 ${Number(odom.linear).toFixed(2)}/${Number(odom.angular).toFixed(2)}`
      + (cmd ? ` · 指令 ${Number(cmd.linear).toFixed(2)}/${Number(cmd.angular).toFixed(2)}` : "")
    : "—";
  const plan = latest?.global_plan;
  $("live-plan").textContent = plan
    ? `${Number(plan.length_m).toFixed(2)} m · ${plan.points_n} 点 · seq ${plan.sequence} · ${formatAge(plan.age_ms)}`
    : "尚未收到 NavFn 输出";
  const mppi = latest?.mppi;
  $("live-mppi").textContent = mppi
    ? `${mppi.points_n} 点 · seq ${mppi.sequence} · ${formatAge(mppi.age_ms)}`
    : "NOT_AVAILABLE（/optimal_trajectory 未发布）";
  const local = latest?.local_costmap;
  $("live-costmap").textContent = local
    ? `${local.width}×${local.height} @ ${Number(local.resolution_m).toFixed(2)} m · ${formatAge(local.age_ms)}`
    : state.layers.costmapLocal ? "等待局部代价地图…" : "图层已关闭（未订阅）";
  const entryObstacle = state.telemetry.obstacle?.data;
  const obstaclePose = entryObstacle?.pose_map;
  $("live-obstacle").textContent = entryObstacle?.active
    ? entryObstacle.status + (obstaclePose ? " · (" + obstaclePose.map(value => value.toFixed(2)).join(", ") + ")" : "")
    : "未放置（运行时生成）";
  const ages = ["latest", "scan", "plan", "mppi"].map((name) => {
    const age = telemetryClient ? telemetryClient.ageMs(name) : null;
    return `${LAYER_LABELS[name] || name} ${age === null ? "—" : formatAge(age)}`;
  });
  $("live-ages").textContent = ages.join(" · ");
}

// ----------------------------------------------------------- diagnostics --
function diagKv(label, value, cls = "") {
  return `<div class="diag-kv"><span>${esc(label)}</span><span class="${cls}">${value}</span></div>`;
}

const GOAL_STATUS = { 0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
                      4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED" };

function rateRow(rates, topic, extra = "") {
  const row = rates?.[topic];
  const value = row
    ? `${row.hz.toFixed(2)} Hz · ${row.age_ms === null ? "—" : `${row.age_ms} ms`}`
    : '<span class="diag-na">NOT_AVAILABLE</span>';
  return diagKv(topic, `${value}${extra ? ` <span class="diag-na">${extra}</span>` : ""}`);
}

function tfText(row) {
  if (!row) return '<span class="diag-na">NOT_AVAILABLE</span>';
  return `${(row.x_mm / 1000).toFixed(2)}, ${(row.y_mm / 1000).toFixed(2)} m · ${(row.yaw_urad / 1e6 * 180 / Math.PI).toFixed(1)}°`;
}

function renderDiagnostics(entry = state.telemetry.diagnostics) {
  const d = entry?.data;
  const rates = d?.topics || {};
  const status = state.status || {};
  const latest = state.telemetry.latest?.data;
  const agv = state.telemetryOverall || {};
  const na = '<span class="diag-na">NOT_AVAILABLE</span>';
  const diagState = entry ? entry.state : "NOT_AVAILABLE";
  $("diag-summary").textContent = `${agv.state || diagState} · 节点 ${d?.node_count ?? "—"}`
    + ` · 地图 ${state.mapMode} · run ${agv.runId || "—"}`;

  // A · sensors — only what the collector actually subscribes to is claimed.
  const camera = status.camera || {};
  const scan = latest?.scan;
  const a = [
    diagKv("Camera /inspection/camera/image",
      camera.ok ? `最近帧 ${camera.age_s}s · ${rateRow(rates, "/inspection/camera/image").match(/[0-9.]+ Hz/)?.[0] || "—"}`
        : 'BEST_EFFORT · <span class="diag-na">当前无帧或未订阅</span>'),
    diagKv("ArUco 标记", '<span class="diag-na">NOT_AVAILABLE（C6 采集器未订阅感知话题）</span>'),
    diagKv("IMU", rates["/imu"] ? `${rates["/imu"].hz.toFixed(2)} Hz` : na),
    diagKv("LaserScan /scan",
      scan ? `${scan.points_n} 点（抽稀）· frame ${scan.frame_id} · ${scan.age_ms} ms` : na),
    diagKv("TF map→base", tfText(d?.tf?.["map->base_footprint"] || d?.tf?.["map->base_link"])),
    diagKv("TF 年龄", d?.tf_age_ms === null || d?.tf_age_ms === undefined ? na : `${d.tf_age_ms} ms`),
    diagKv("Odometry /odom",
      latest?.odom_twist
        ? `v ${Number(latest.odom_twist.linear).toFixed(2)} m/s · ω ${Number(latest.odom_twist.angular).toFixed(2)} rad/s · ${latest.odom_twist.age_ms} ms`
        : na),
    rateRow(rates, "/scan"),
  ].join("");

  // B · Nav2
  const b = [
    diagKv("NavFn 全局路径",
      latest?.global_plan
        ? `${Number(latest.global_plan.length_m).toFixed(2)} m · ${latest.global_plan.points_n} 点 · seq ${latest.global_plan.sequence} · ${latest.global_plan.age_ms} ms`
        : na),
    rateRow(rates, "/w213a/executed_plan"),
    diagKv("MPPI 最优轨迹 /optimal_trajectory",
      latest?.mppi ? `${latest.mppi.points_n} 点 · seq ${latest.mppi.sequence} · ${latest.mppi.age_ms} ms` : na),
    rateRow(rates, "/optimal_trajectory"),
    diagKv("候选轨迹 /trajectories",
      state.telemetry.candidates?.data
        ? `${state.telemetry.candidates.data.points_n} 个采样点（PARTIAL，未按候选编号分组）`
        : 'NOT_AVAILABLE（Codex 采集器未绑定 MarkerArray 流；最优轨迹来自 /optimal_trajectory）'),
    diagKv("Nav2 Action goals",
      (d?.navigation?.goals || []).length
        ? d.navigation.goals.slice(-3).map((goal) =>
            `${esc(String(goal.goal_id || "").slice(0, 8))} ${GOAL_STATUS[goal.status] || goal.status}`).join("<br>")
        : na),
    diagKv("局部代价地图 /local_costmap/costmap",
      latest?.local_costmap
        ? `${latest.local_costmap.width}×${latest.local_costmap.height} @ ${Number(latest.local_costmap.resolution_m).toFixed(2)} m · ${latest.local_costmap.age_ms} ms`
        : na),
    diagKv("全局代价地图 /global_costmap/costmap",
      latest?.global_costmap
        ? `${latest.global_costmap.width}×${latest.global_costmap.height} · ${latest.global_costmap.age_ms} ms`
        : na),
    diagKv("Inflation", '编码 1..252 inflated、253 inscribed；<span class="diag-na">未统计膨胀单元数</span>'),
    rateRow(rates, "/local_costmap/costmap"),
    diagKv("Behavior Tree 最近事件",
      (d?.bt_events || []).length
        ? (d.bt_events || []).map((row) => `${esc(row.node)}=${esc(row.event)}`).join("<br>")
        : na),
    diagKv("Recovery", '<span class="diag-na">NOT_AVAILABLE（/behavior_tree_log 无专用恢复事件字段）</span>'),
    diagKv("Planner / Controller 状态", latest?.global_plan || latest?.mppi
      ? "由规划/控制话题实际输出推断：有输出即活跃" : na),
  ].join("");

  // C · safety chain
  const c = [
    diagKv("控制权 / 仲裁", status.robot?.owner ? esc(status.robot.owner)
      : '<span class="diag-na">空闲</span>'),
    diagKv("驾驶租约", status.teleop?.owner ? esc(status.teleop.lease_client || "已租出") : "未租出"),
    diagKv("STOP", status.system?.stop_latched
      ? '<span class="diag-bad">已锁存</span>' : '<span class="diag-ok">未锁存</span>'),
    diagKv("物理停稳", status.system?.restful ? "已停稳" : "运动中/未确认"),
    diagKv("指令 vs 实测",
      latest?.cmd_vel && latest?.odom_twist
        ? `cmd ${Number(latest.cmd_vel.linear).toFixed(2)} / ${Number(latest.cmd_vel.angular).toFixed(2)} · odom ${Number(latest.odom_twist.linear).toFixed(2)} / ${Number(latest.odom_twist.angular).toFixed(2)}`
        : na),
    rateRow(rates, "/cmd_vel"),
    rateRow(rates, "/cmd_vel_nav"),
    rateRow(rates, "/cmd_vel_smoothed"),
    rateRow(rates, "/cmd_vel_arbitrated"),
    diagKv("Collision Monitor",
      d?.safety
        ? `${esc(d.safety.action_type ?? "—")} · 多边形 ${esc(d.safety.polygon_name || "—")} · ${d.safety_age_ms ?? "—"} ms`
        : '<span class="diag-na">NOT_AVAILABLE（/collision_monitor_state 未发布）</span>'),
    diagKv("Velocity Smoother", rates["/cmd_vel_smoothed"]
      ? "有输出（/cmd_vel_smoothed）" : na),
  ].join("");

  // D · SLAM / localization
  const mapUpdates = d?.map_updates || {};
  const amcl = d?.amcl_pose;
  const dBlock = [
    diagKv("地图模式", state.mapMode === "SLAM_ONLINE"
      ? '<span class="diag-ok">SLAM_ONLINE</span>'
      : state.mapMode === "STATIC_MAP" ? "STATIC_MAP（静态图，非在线 SLAM）"
      : '<span class="diag-warn">UNKNOWN</span>'),
    diagKv("/map 发布者", (state.mapPublishers || []).length
      ? esc(state.mapPublishers.join(", ")) : na),
    diagKv("地图版本", mapUpdates.version ? esc(mapUpdates.version) : na),
    diagKv("更新计数 / 变化单元",
      mapUpdates.sequence !== undefined
        ? `${mapUpdates.sequence} 次 · ${mapUpdates.changed_count ?? 0} cells` : na),
    diagKv("最近地图帧年龄", mapUpdates.last_receive_age_ms === null
      || mapUpdates.last_receive_age_ms === undefined ? na : `${mapUpdates.last_receive_age_ms} ms`),
    diagKv("地图更新速率", "变化驱动（无变化不重写文件，故不报固定 Hz）"),
    diagKv("TF map→odom", tfText(d?.tf?.["map->odom"])),
    diagKv("AMCL 协方差",
      amcl ? `σx ${Math.sqrt(Math.max(0, amcl.cov_xx)).toFixed(3)} m · σy ${Math.sqrt(Math.max(0, amcl.cov_yy)).toFixed(3)} m · ${amcl.age_ms} ms` : na),
    diagKv("SLAM 生命周期",
      d?.slam
        ? `${esc(d.slam.start_state ?? "?")} → ${esc(d.slam.goal_state ?? "?")} · ${d.slam_age_ms ?? "—"} ms`
        : na),
    diagKv("地图匹配诊断", '<span class="diag-na">NOT_AVAILABLE（AMCL 未提供匹配分数）</span>'),
  ].join("");

  // E · system
  const nodes = d?.nodes || [];
  const system = d?.system || {};
  const e = [
    diagKv("运行 run_id", esc(agv.runId || na)),
    diagKv("数据源", `${overallSourceText(agv)} · 采集器文件 ${formatAge(telemetryClient?.ageMs("diagnostics"))}`),
    diagKv("仿真时间", latest?.sim_now_s === null || latest?.sim_now_s === undefined
      ? na : `${Number(latest.sim_now_s).toFixed(1)} s`),
    diagKv("节点数", d?.node_count === undefined ? na : String(d.node_count)),
    diagKv("Load average", Array.isArray(system.loadavg) && system.loadavg.length
      ? system.loadavg.map((value) => Number(value).toFixed(2)).join(" / ") : na),
    diagKv("内存", system.memory
      ? `已用 ${system.memory.used_pct}% · 可用 ${system.memory.available_mb} / ${system.memory.total_mb} MB`
      : na),
    diagKv("采集配置", d?.config ? esc(JSON.stringify(d.config)) : na),
    `<div class="diag-sub">话题速率（3 s 窗口）</div>`,
    ...Object.entries(rates).slice(0, 14).map(([topic, row]) =>
      diagKv(topic, `${Number(row.hz).toFixed(2)} Hz · ${row.age_ms === null ? "—" : `${row.age_ms} ms`}`)),
    `<div class="diag-sub">节点（前 24 个）</div>`,
    `<div class="diag-list">${nodes.slice(0, 24).map((name) => `<span>${esc(name)}</span>`).join("<br>") || na}</div>`,
  ].join("");

  $("diag-a").innerHTML = a;
  $("diag-b").innerHTML = b;
  $("diag-c").innerHTML = c;
  $("diag-d").innerHTML = dBlock;
  $("diag-e").innerHTML = e;
}

function overallSourceText(overall) {
  return `LIVE 文件 · ${overall.state || "NOT_AVAILABLE"}`;
}

function wireDiagnostics() {
  const panel = $("diagnostics");
  const toggle = $("diag-toggle");
  const body = $("diag-body");
  const apply = () => {
    body.hidden = panel.dataset.open !== "true";
    toggle.setAttribute("aria-expanded", String(panel.dataset.open === "true"));
  };
  toggle.addEventListener("click", () => {
    panel.dataset.open = panel.dataset.open === "true" ? "false" : "true";
    apply();
    telemetryClient?.setEnabled("diagnostics", panel.dataset.open === "true");
    if (panel.dataset.open === "true") {
      renderDiagnostics();
      telemetryClient?.refreshAll();
    }
  });
  for (const input of document.querySelectorAll("input[data-group-toggle]")) {
    const group = input.dataset.groupToggle;
    const section = input.closest(".diag-group");
    section.dataset.enabled = String(input.checked);
    input.addEventListener("change", () => {
      state.diag[group] = input.checked;
      section.dataset.enabled = String(input.checked);
    });
  }
  apply();
}

function wireMapToolbar() {
  $("map-zoom-in").addEventListener("click", () => view.zoomBy(1.35));
  $("map-zoom-out").addEventListener("click", () => view.zoomBy(1 / 1.35));
  $("map-fit").addEventListener("click", () => {
    view.setFollow(false);
    view.resetView();
  });
  $("map-follow").addEventListener("click", () => {
    view.setFollow(!view.view.follow);
    view.applyView();
  });
  $("map-demo").addEventListener("click", () => {
    state.demoMode = !state.demoMode;
    document.body.classList.toggle("demo-mode", state.demoMode);
    $("map-demo").dataset.active = String(state.demoMode);
  });
  for (const button of document.querySelectorAll("#layer-bar button[data-layer]")) {
    const name = button.dataset.layer;
    button.dataset.active = String(state.layers[name]);
    button.addEventListener("click", () => {
      const active = button.dataset.active !== "true";
      button.dataset.active = String(active);
      state.layers[name] = active;
      view.setLayers({ [name]: active });
      if (name === "candidates") telemetryClient?.setCandidates(active);
      if (name === "costmapLocal" || name === "costmapGlobal") {
        telemetryClient?.setEnabled(name, active);
      }
      renderFreshStrip();
      renderLiveCard();
    });
  }
}

// ------------------------------------------------------------------ map ---
const view = new MapView({
  canvas: $("map-canvas"),
  svg: $("map-overlay"),
  tooltip: $("map-tooltip"),
  stage: $("map-stage"),
  frame: $("map-frame"),
  viewport: $("map-viewport"),
  scanCanvas: $("fx-scan"),
  costCanvas: $("fx-cost"),
  handlers: {
    onMapContextMenu: (point) => { if (!obstacleControls?.selecting()) void mapRightClick(point); },
    onObstaclePoint: (point) => obstacleControls?.selectPoint(point),
    onObstacleEntity: (entity) => obstacleControls?.selectEntity(entity),
    onMapPoint: (point) => {
      if (currentMode() === "AI" && !obstacleControls?.selecting()
          && !$("map-overlay").querySelector('[data-c5-layer="region-selection"].is-drawing')) {
        addAiGoal({ kind: "point", x_mm: point.x_mm, y_mm: point.y_mm });
      }
    },
    onCursorChange: (point) => {
      $("cursor-info").textContent = point
        ? `map  x ${(point.x_mm / 1000).toFixed(2)} m   y ${(point.y_mm / 1000).toFixed(2)} m`
        : "悬停查看 map 坐标（m）";
    },
    onStationSelect: (stationId) => {
      if (currentMode() === "AI") {
        addAiGoal({ kind: "station", id: stationId });
      }
    },
    onSlotSelect: (slotId) => {
      // Selecting a slot always opens the read-only observation detail.  The
      // AI draft path is additive and must never swallow that detail (and is
      // disabled entirely for a read-only archive page).
      if (!slotId) return;
      selectSlot(slotId);
      if (currentMode() === "AI" && !archiveReadOnly()) {
        // A slot click while planning in mode C asks the robot to go and
        // inspect that slot: the backend maps kind=inspection to the
        // operator's own slot catalog and drives to the station overlooking it.
        addAiGoal({ kind: "inspection", id: slotId });
      }
    },
    onRegionChange: (points, meta) => {
      if (meta.final) renderRegion();
    },
    onRegionLimit: () => { $("map-help").textContent = "巡检区域最多 32 个顶点。"; },
    onDrawModeChange: (active) => { $("region-draw").dataset.active = String(active); },
    onViewChange: ({ z, follow }) => {
      const info = $("view-info");
      if (info) info.textContent = `${follow ? "跟随" : "自由"} · ${z.toFixed(2)}×`;
      const button = $("map-follow");
      if (button) button.dataset.active = String(follow);
    },
  },
});

function renderRegion() {
  const points = view.getRegion();
  const info = $("region-info");
  if (info) info.textContent = points.length ? `区域 ${points.length} 个顶点 · ` : "";
}

// The wire context is snake_case; MapView consumes the S2-B camelCase shape.
function normalizeContext(context) {
  const map = context.map || {};
  map.resolutionMm = map.resolution_mm;
  map.originXmm = map.origin_x_mm;
  map.originYmm = map.origin_y_mm;
  map.frameId = map.frame_id;
  map.mapDigest = map.map_digest;
  for (const station of context.stations || []) {
    station.slotIds = station.slot_ids || [];
    station.label = displayRack(station.rack_id);
    if (typeof station.name === "string") {
      station.name = station.name.replace(/^(A1|A2|B1|B2)(?=\s*·)/, displayRack);
    }
  }
  for (const slot of context.slots || []) {
    slot.slotId = slot.slot_id;
    slot.rackId = slot.rack_id;
    slot.stationId = slot.station_id;
    slot.displayOffsetYmm = slot.display_offset_y_mm;
    slot.skuName = slot.sku_name;
  }
  for (const rack of context.racks || []) {
    rack.rackId = rack.rack_id;
    rack.label = displayRack(rack.rack_id);
  }
  return context;
}

async function loadContext() {
  try {
    const context = normalizeContext(await apiGet("/api/w2/context"));
    state.context = context;
    buildPatrolScope();
    view.setContext(context);
    $("map-meta").textContent = `每格 ${(context.map.resolutionMm / 10).toFixed(0)} 厘米`;
    $("map-empty").hidden = true;
  } catch (error) {
    $("map-empty").hidden = false;
    $("map-empty").textContent = `地图尚未就绪：${error.message}`;
  }
}

function slotDisplayStatus(record, verification) {
  const status = record && SLOT_STATUS_TEXT[record.status] ? record.status : "UNOBSERVED";
  if (["OCCUPIED", "REVIEW_REQUIRED", "PENDING"].includes(status)) {
    const flags = verification?.flags || [];
    if (flags.some((flag) => ["WRONG_COLOR", "WRONG_SLOT", "WRONG_RACK"].includes(flag))) return "ANOMALY";
    if (status === "PENDING" || flags.length) return "REVIEW_REQUIRED";
  }
  return status;
}

function slotRows() {
  // The frozen snapshot is the only source of slot state.  The legacy
  // status.inventory is deliberately not read here: missing contract data is
  // "unavailable", never "not observed".
  const snap = snapshotValid() ? state.slotSnapshot : null;
  const byId = new Map((snap?.slots || []).map((row) => [row.slot_id, row]));
  const catalog = state.context?.slots || [];
  return catalog.map((slot) => {
    const record = snap ? byId.get(slot.slot_id) || null : null;
    const patrol = state.status?.patrol;
    const station = slot.station_id || state.context?.stations?.find(
      (item) => item.rack_id === slot.rack_id)?.internal_id;
    const stationState = patrol?.task_id && patrol.task_id === currentTaskId()
      ? patrol.stations?.[station?.replace(/^view:/, "")] : null;
    const inventory = state.status?.inventory;
    const verification = snap && inventory?.task_id === snap.task_id && inventory?.run_id === snap.run_id
      ? inventory.slots?.find((row) => row.slot_id === slot.slot_id)?.verification_w268 : null;
    const status = slotDisplayStatus(record, verification);
    return {
      slotId: slot.slot_id,
      rackId: slot.rack_id,
      level: slot.level,
      column: slot.column,
      stationId: slot.station_id,
      observationStatus: status,
      state: status === "UNAVAILABLE" ? "UNAVAILABLE" : status,
      checked: status !== "UNOBSERVED" && status !== "UNAVAILABLE",
      stationPhase: stationState,
      observing: stationState === "OBSERVING" && !patrol.pause_requested
        && !["STOPPED", "FAILED", "INCOMPLETE", "COMPLETED"].includes(patrol.state),
      skuName: slotSummaryText(record, status),
      displayOffsetYmm: slot.display_offset_y_mm,
      pose: slot.pose,
      anomalyTypes: status === "REVIEW_REQUIRED" ? ["REVIEW_REQUIRED"] : [],
      record,
    };
  });
}

// Map hover text: status plus goods appearance colour, no internal ids.
function slotSummaryText(record, status) {
  if (status === "FAILED") return "本轮未能完成该货位的观察";
  if (status === "UNAVAILABLE") return "暂无观测快照";
  if (status === "EMPTY") return "已确认空置";
  const color = goodsColorText(record);
  return color === "无货物" ? "" : color;
}

function slotReasonText(record) {
  if (!record) return "本次任务没有该货位的观测记录";
  const reason = record.reason;
  if (!reason) return SLOT_STATUS_TEXT[record.status] || "未观察";
  return SLOT_REASON_TEXT[reason] || String(reason);
}

function currentTaskId() {
  const status = state.status || {};
  const id = status.task_id;
  return typeof id === "string" && id ? id : null;
}

function snapshotValid() {
  const snap = state.slotSnapshot;
  return Boolean(state.online && snap
    && snap.schema === "w26718.slot_observations.v1"
    && snap.run_id && snap.run_id === state.runId && snap.run_id === state.context?.run_id
    && snap.task_id === currentTaskId());
}

function slotRowOf(slotId) {
  if (!snapshotValid()) return null;
  return (state.slotSnapshot.slots || []).find((row) => row.slot_id === slotId) || null;
}

// Only a photo whose run/slot/capture triple matches the validated snapshot is
// shown; anything else is treated exactly like "no photo".
function validSlotPhoto(record, snapshot) {
  const photo = record?.photo;
  if (snapshot.source !== "LIVE_ARUCO" || !photo || typeof photo !== "object") return null;
  if (photo.run_id !== snapshot.run_id || photo.slot_id !== record.slot_id) return null;
  if (!/^[a-f0-9]{64}$/.test(String(photo.capture_id || ""))) return null;
  const query = new URLSearchParams({run_id: photo.run_id, slot_id: photo.slot_id, capture_id: photo.capture_id});
  if (photo.url !== `/api/w2/slot-observations/photo?${query}`) return null;
  if (!Number.isFinite(photo.width) || photo.width <= 0
      || !Number.isFinite(photo.height) || photo.height <= 0) return null;
  return photo;
}

function validRoi(photo) {
  const roi = photo?.roi_xyxy;
  if (!Array.isArray(roi) || roi.length !== 4) return null;
  const [x1, y1, x2, y2] = roi;
  if (![x1, y1, x2, y2].every((value) => Number.isInteger(value))) return null;
  if (x2 <= x1 || y2 <= y1) return null;
  if (x1 < 0 || y1 < 0 || x2 > photo.width || y2 > photo.height) return null;
  return { x1, y1, x2, y2 };
}

function archiveReadOnly() {
  const body = document.body;
  const root = document.documentElement;
  return body?.dataset?.archive === "true" || body?.dataset?.readOnly === "true"
    || root?.dataset?.archive === "true" || root?.dataset?.readOnlyArchive === "true"
    || Boolean(document.getElementById("archive-banner"))
    || globalThis.W26718_ARCHIVE_READ_ONLY === true;
}

async function refreshSlotSnapshot() {
  const run = state.runId;
  let snap = null;
  let error = "";
  try {
    snap = await apiGet("/api/w2/slot-observations", {signal: AbortSignal.timeout(1400)});
  } catch (cause) {
    error = cause.message || "读取观测快照失败";
  }
  if (snap && snap.schema !== "w26718.slot_observations.v1") {
    snap = null;
    error = error || "观测快照格式不受支持";
  }
  if (state.runId !== run) return;
  if (snap && (!run || snap.run_id !== run || snap.run_id !== state.context?.run_id
      || !Array.isArray(snap.slots) || snap.source !== state.status?.slot_source)) {
    snap = null;
    error = "观测快照与当前运行不一致";
  }
  const exposedTask = currentTaskId();
  if (snap && snap.task_id !== exposedTask) {
    snap = null;
    error = "观测快照任务与当前任务不一致";
  }
  const inventory = state.status?.inventory;
  if (snap && inventory?.run_id === snap.run_id && inventory?.task_id === snap.task_id) {
    const observed = new Map((inventory.slots || []).map(row => [row.slot_id, row.verification_w268]));
    snap = {...snap, slots: snap.slots.map(row => {
      const evidence = observed.get(row.slot_id);
      if (row.status !== "OCCUPIED" || evidence?.identity_source !== "ARUCO") return row;
      return {...row, color: evidence.color
        ? {state: "KNOWN", name: evidence.color, source: "OPENCV_BOX_BODY"}
        : {state: "UNKNOWN", name: null, source: null}};
    })};
  }
  state.slotSnapshot = snap;
  state.slotError = snap ? "" : (error || "尚未取得观测快照");
  if (!snap) {
    // Identity mismatch or an unreachable snapshot clears the detail and its
    // photo instead of falling back to another run's data.
    state.slotSelected = null;
    state.slotPhotoZoom = 1;
    state.slotPhotoRoi = true;
    return;
  }
  if (state.slotSelected) {
    const record = slotRowOf(state.slotSelected);
    if (!record) {
      state.slotSelected = null;
    } else {
      const photo = record.photo;
      if (photo && (photo.run_id !== snap.run_id || photo.slot_id !== state.slotSelected
          || !/^[a-f0-9]{64}$/.test(String(photo.capture_id || "")))) {
        // A foreign photo identity must not stay open under this selection.
        state.slotSelected = null;
      }
    }
  }
  if (!state.slotSelected) {
    state.slotPhotoZoom = 1;
    state.slotPhotoRoi = true;
  }
}

function selectSlot(slotId) {
  if (!slotId) return;
  state.slotSelected = slotId;
  state.slotPhotoZoom = 1;
  state.slotPhotoRoi = true;
  view?.setSelection?.({ slotId });
  taskResults?.selectSlot?.(slotId);
  renderSlotDetail();
  const detail = $("slot-observation-detail");
  if (detail && !detail.hidden) {
    detail.focus({preventScroll: true});
    detail.scrollIntoView({block: "nearest"});
  }
}

function closeSlotDetail() {
  state.slotSelected = null;
  state.slotPhotoZoom = 1;
  state.slotPhotoRoi = true;
  view?.setSelection?.({ slotId: null });
  taskResults?.selectSlot?.(null);
  renderSlotDetail();
}

function ensureSlotDetailHost() {
  let host = $("slot-observation-detail");
  if (host) return host;
  host = document.createElement("section");
  host.id = "slot-observation-detail";
  host.className = "card slot-detail";
  host.hidden = true;
  host.setAttribute("aria-label", "货位观测详情");
  host.tabIndex = -1;
  const rail = document.querySelector(".rail-pages") || document.querySelector(".c6-rail");
  if (rail) rail.prepend(host);
  return host;
}

function slotMetaRow(label, value, extraClass = "") {
  const row = document.createElement("div");
  if (extraClass) row.className = extraClass;
  const dt = document.createElement("dt");
  dt.textContent = label;
  const dd = document.createElement("dd");
  if (value instanceof Node) dd.append(value);
  else dd.textContent = value;
  row.append(dt, dd);
  return row;
}

function slotColorName(record) {
  const color = record?.color || {};
  return color.state === "KNOWN" && SLOT_COLOR_NAMES.has(color.name) ? color.name : null;
}

// Plain-language colour label; never a BIN id, and never a guess.
function goodsAppearance(record, source) {
  const name = slotColorName(record);
  const wrap = document.createElement("span");
  wrap.className = "slot-color-value";
  if (name) {
    const swatch = document.createElement("span");
    swatch.className = "slot-color-swatch";
    swatch.dataset.color = name;
    const label = document.createElement("span");
    label.className = "slot-color-text";
    label.textContent = SLOT_COLOR_TEXT[name];
    const note = document.createElement("span");
    note.className = "slot-color-note";
    note.textContent = {MOCK: "演示值", ARCHIVE: "来自归档照片", LIVE: "来自本次巡检照片"}[source] || "";
    wrap.append(swatch, label, note);
    return wrap;
  }
  // Only a confirmed empty slot is "no goods"; anything unobserved or
  // unclassified stays "colour not recognized" instead of asserting absence.
  if (record?.status === "EMPTY") {
    wrap.textContent = "无货物（已确认空置）";
    return wrap;
  }
  wrap.textContent = "颜色暂未识别";
  return wrap;
}

function goodsColorText(record) {
  if (!record) return "颜色暂未识别";
  const name = slotColorName(record);
  if (name) return `${SLOT_COLOR_TEXT[name]}货物`;
  return record.status === "EMPTY" ? "无货物" : "颜色暂未识别";
}

function renderSlotDetail() {
  const host = ensureSlotDetailHost();
  if (!host) return;
  const snap = snapshotValid() ? state.slotSnapshot : null;
  const slotId = state.slotSelected;
  if (!snap || !slotId) {
    host.hidden = true;
    host.replaceChildren();
    host.dataset.signature = "";
    return;
  }
  const catalog = (state.context?.slots || []).find((slot) => slot.slot_id === slotId);
  const record = slotRowOf(slotId);
  const inventory = state.status?.inventory;
  const goods = inventory?.task_id === snap.task_id && inventory?.run_id === snap.run_id
    ? inventory.slots?.find((slot) => slot.slot_id === slotId) : null;
  const checked = goods?.verification_w268;
  const status = slotDisplayStatus(record, checked);
  const photo = validSlotPhoto(record, snap);
  const origin = evidenceOrigin(state.status);
  const signature = JSON.stringify([snap.run_id, snap.task_id, origin, slotId, record, checked, photo?.capture_id]);
  if (host.dataset.signature === signature) {
    host.hidden = false;
    applySlotPhotoView();
    return;
  }
  host.dataset.signature = signature;
  host.replaceChildren();
  host.hidden = false;

  const head = document.createElement("div");
  head.className = "slot-detail-head";
  const title = document.createElement("h2");
  title.textContent = "货位观测详情";
  const close = document.createElement("button");
  close.type = "button";
  close.className = "btn-small";
  close.textContent = "关闭";
  close.addEventListener("click", () => closeSlotDetail());
  head.append(title, close);
  host.append(head);

  const idLine = document.createElement("p");
  idLine.className = "slot-detail-id";
  const idValue = document.createElement("b");
  idValue.textContent = displaySlot(slotId);
  idLine.append("货位 ", idValue);
  if (catalog) {
    const where = document.createElement("span");
    where.textContent = ` · ${displayRack(catalog.rack_id)} 货架 · ${String(catalog.level ?? "").replace(/^L/i, "")} 层 · ${catalog.column ?? ""}`;
    idLine.append(where);
  }
  host.append(idLine);

  const statusLine = document.createElement("p");
  statusLine.className = `slot-status-line ${SLOT_STATUS_CLASS[status] || "is-status-unobserved"}`;
  statusLine.dataset.observationStatus = status;
  statusLine.textContent = SLOT_STATUS_TEXT[status] || "未观察";
  host.append(statusLine);

  const colorLine = document.createElement("p");
  colorLine.className = "slot-color-line";
  const colorLabel = document.createElement("b");
  colorLabel.textContent = "货物外观颜色：";
  colorLine.append(colorLabel, goodsAppearance(record, origin));
  host.append(colorLine);

  const meta = document.createElement("dl");
  meta.className = "observation-detail slot-detail-meta";
  meta.append(slotMetaRow("状态说明", slotReasonText(record)));
  const observation = record?.observation;
  meta.append(slotMetaRow("观测时间", Number.isFinite(observation?.sim_time_s)
    ? `${observation.sim_time_s.toFixed(2)} s（仿真）` : "本次无观测时间"));
  meta.append(slotMetaRow("观察站", stationLabel(observation?.station_id)));
  if (goods?.rack_w268) {
    meta.append(slotMetaRow("货架", `${displayRack(catalog?.rack_id)} · ${goods.rack_w268.category} · ${goods.rack_w268.label}`));
  }
  if (checked) {
    const errors = { QR_UNREADABLE: "二维码未读出", UNKNOWN_IDENTITY: "未知身份", DUPLICATE_QR: "重复二维码",
      QR_ARUCO_CONFLICT: "身份标记冲突", WRONG_RACK: "放错货架", WRONG_SLOT: "货位不符",
      WRONG_COLOR: "颜色不符", COLOR_UNCERTAIN: "颜色待确认", QR_AMBIGUOUS: "二维码读数不一致" };
    meta.append(slotMetaRow("三重核验", checked.state === "MATCHED" ? "身份、颜色和货位一致"
      : checked.flags.map((flag) => errors[flag] || flag).join("、")));
    meta.append(slotMetaRow(checked.identity_source === "ARUCO" ? "货箱身份" : "QR 身份", checked.identity || checked.qr_id || "未读出"));
    meta.append(slotMetaRow("实测颜色", SLOT_COLOR_TEXT[checked.color] || "待确认"));
    for (const [key, label] of Object.entries({ name: "货物名称", category: "类别", expected_label: "预期颜色",
      batch: "批次", received_at: "入库时间", best_before: "保质期", storage: "储运属性", current_slot: "当前货位" })) {
      if (checked.details?.[key]) meta.append(slotMetaRow(label, key === "current_slot" ? displaySlot(checked.details[key]) : checked.details[key]));
    }
  }
  host.append(meta);

  // Internal identifiers stay available for traceability but are folded away.
  const recognition = record?.recognition || {};
  const technical = document.createElement("details");
  technical.className = "slot-technical";
  const technicalTitle = document.createElement("summary");
  technicalTitle.textContent = "技术详情";
  const technicalBody = document.createElement("dl");
  technicalBody.className = "observation-detail";
  technicalBody.append(slotMetaRow("货物标识", recognition.object_id || "—"));
  technicalBody.append(slotMetaRow("状态标记 ID", recognition.marker_id === null || recognition.marker_id === undefined
    ? "—" : String(recognition.marker_id)));
  technicalBody.append(slotMetaRow("数据源", snap.source === "MOCK" ? "MOCK 交互样例" : snap.source || "—"));
  technicalBody.append(slotMetaRow("运行", snap.run_id), slotMetaRow("内部站点", observation?.station_id || "—"));
  if (photo) {
    technicalBody.append(slotMetaRow("照片文件", photo.file || "—"));
    technicalBody.append(slotMetaRow("capture_id", photo.capture_id));
  }
  technical.append(technicalTitle, technicalBody);
  host.append(technical);

  if (origin === "ARCHIVE") {
    const archive = document.createElement("p");
    archive.className = "slot-detail-archive";
    archive.textContent = "真实实跑归档 · 只读回看";
    host.append(archive);
  }

  const photoBox = document.createElement("div");
  photoBox.className = "slot-photo";
  const photoTitle = document.createElement("h3");
  photoTitle.className = "slot-photo-title";
  photoTitle.textContent = origin === "ARCHIVE" ? "查看归档照片" : "查看本次照片";
  photoBox.append(photoTitle);
  if (!photo) {
    const absent = document.createElement("p");
    absent.className = "slot-photo-absent";
    absent.textContent = origin === "ARCHIVE" ? "暂无归档照片" : "暂无本次照片";
    photoBox.append(absent);
  } else {
    const tools = document.createElement("div");
    tools.className = "slot-photo-tools";
    for (const [text, action] of [["放大", "in"], ["缩小", "out"], ["原始", "reset"]]) {
      const button = document.createElement("button");
      button.type = "button";
      button.className = "btn-small";
      button.dataset.photoZoom = action;
      button.textContent = text;
      button.addEventListener("click", () => {
        state.slotPhotoZoom = action === "reset" ? 1
          : Math.min(4, Math.max(1, state.slotPhotoZoom + (action === "in" ? 0.5 : -0.5)));
        applySlotPhotoView();
      });
      tools.append(button);
    }
    const roi = validRoi(photo);
    let roiButton = null;
    if (roi) {
      roiButton = document.createElement("button");
      roiButton.type = "button";
      roiButton.className = "btn-small";
      roiButton.dataset.photoRoi = "true";
      roiButton.textContent = "仅显示 ROI";
      roiButton.addEventListener("click", () => {
        state.slotPhotoRoi = !state.slotPhotoRoi;
        applySlotPhotoView();
      });
      tools.append(roiButton);
    }
    photoBox.append(tools);

    const frame = document.createElement("div");
    frame.className = "slot-photo-frame";
    const img = document.createElement("img");
    img.alt = `货位 ${slotId} 本次观测照片`;
    img.decoding = "async";
    img.src = photo.url;
    img.addEventListener("error", () => {
      // No fallback image: the honest answer is that this capture is unreadable.
      frame.hidden = true;
      const absent = document.createElement("p");
      absent.className = "slot-photo-absent";
      absent.textContent = origin === "ARCHIVE" ? "归档照片读取失败" : "本次照片读取失败";
      photoBox.append(absent);
    });
    const photoLabel = document.createElement("span");
    photoLabel.className = "slot-photo-identity";
  photoLabel.textContent = displaySlot(slotId);
    const target = document.createElement("span");
    target.className = "slot-photo-target";
    target.setAttribute("aria-hidden", "true");
    target.hidden = !roi;
    frame.append(img, target, photoLabel);
    photoBox.append(frame);

    const note = document.createElement("p");
    note.className = "slot-photo-note";
    note.textContent = `${photo.width}×${photo.height} · `
      + (Number.isFinite(photo.sim_time_s) ? `${photo.sim_time_s.toFixed(2)} s（仿真）` : "时间未知");
    photoBox.append(note);
    photoBox.dataset.roiAvailable = roi ? "true" : "false";
  }
  host.append(photoBox);
  applySlotPhotoView();
}

// The photo is always this one JPEG; zoom and ROI only change how it is shown.
function applySlotPhotoView() {
  const host = $("slot-observation-detail");
  if (!host) return;
  const frame = host.querySelector(".slot-photo-frame");
  if (!frame || !state.slotSelected) return;
  const snap = snapshotValid() ? state.slotSnapshot : null;
  const record = slotRowOf(state.slotSelected);
  const photo = snap ? validSlotPhoto(record, snap) : null;
  if (!photo) return;
  const width = photo.width;
  const height = photo.height;
  const roi = validRoi(photo);
  const roiButton = host.querySelector('[data-photo-roi="true"]');
  if (roiButton) {
    roiButton.hidden = !roi;
    roiButton.setAttribute("aria-pressed", String(Boolean(roi) && state.slotPhotoRoi));
    roiButton.textContent = roi && state.slotPhotoRoi ? "显示整图" : "仅显示 ROI";
  }
  const useRoi = Boolean(roi) && state.slotPhotoRoi;
  const zoom = Math.min(4, Math.max(1, Number(state.slotPhotoZoom) || 1));
  const viewW = (useRoi ? roi.x2 - roi.x1 : width) / zoom;
  const viewH = (useRoi ? roi.y2 - roi.y1 : height) / zoom;
  const viewX = Math.min(Math.max(0, (useRoi ? (roi.x1 + roi.x2) / 2 : width / 2) - viewW / 2),
    Math.max(0, width - viewW));
  const viewY = Math.min(Math.max(0, (useRoi ? (roi.y1 + roi.y2) / 2 : height / 2) - viewH / 2),
    Math.max(0, height - viewH));
  frame.style.aspectRatio = `${viewW} / ${viewH}`;
  const img = frame.querySelector("img");
  if (!img) return;
  img.style.position = "absolute";
  img.style.width = `${(width / viewW) * 100}%`;
  img.style.height = `${(height / viewH) * 100}%`;
  img.style.left = `${(-viewX / viewW) * 100}%`;
  img.style.top = `${(-viewY / viewH) * 100}%`;
  img.classList.toggle("is-roi", useRoi);
  const target = frame.querySelector(".slot-photo-target");
  if (target && roi) {
    target.hidden = useRoi;
    target.style.left = `${((roi.x1 - viewX) / viewW) * 100}%`;
    target.style.top = `${((roi.y1 - viewY) / viewH) * 100}%`;
    target.style.width = `${((roi.x2 - roi.x1) / viewW) * 100}%`;
    target.style.height = `${((roi.y2 - roi.y1) / viewH) * 100}%`;
  }
}

function renderMap() {
  if (!state.context) return;
  const slots = slotRows();
  const patrol = state.status?.patrol || {};
  const stations = patrol.stations || {};
  const activeStation = (state.context.stations || []).find((station) =>
    ["NAVIGATING", "NAV_RETRY", "OBSERVING"].includes(stations[station.internal_id]));
  const phase = patrol.engine_phase || patrol.state;
  const stage = document.getElementById("slot-map-stage-status");
  if (stage) {
    const nextText = !state.online ? "等待实时连接"
      : patrol.terminal_note || (phase === "RETURNING_HOME" ? "正在返回 HOME"
        : patrol.pause_requested && patrol.engine_alive ? (patrol.pause_ready ? "巡检已暂停" : "巡检正在暂停")
        : activeStation && !["FAILED", "STOPPED", "INCOMPLETE", "COMPLETED"].includes(phase)
          ? `${activeStation.name} · ${STATION_TEXT[stations[activeStation.internal_id]] || stations[activeStation.internal_id]}`
          : PATROL_TEXT[phase] || "等待巡检");
    if (stage.textContent !== nextText) stage.textContent = nextText;
  }
  const currentModeName = currentMode();
  const robot = state.status?.robot;
  const plan = robot?.plan;
  const draftPreview = (currentModeName === 'PATROL' && recheckRoute?.run_id === state.runId ? recheckRoute : null)
    || state.drafts[currentModeName]?.preview;
  $("map-overlay").dataset.recheckRoute = String(draftPreview === recheckRoute && !!recheckRoute);
  $("map-overlay").dataset.evidenceOrigin = evidenceOrigin(state.status) || '';
  const previewLegs = (draftPreview?.legs || []).filter((leg) => Array.isArray(leg.path) && leg.path.length);
  const route = previewLegs.length ? {
    recheck: draftPreview === recheckRoute,
    legs: previewLegs.map((leg) => ({leg_id: `draft-${leg.index}`, index: leg.index,
      from: "PREVIEW", to: leg.role === "HOME" ? "HOME" : leg.goal ? goalLabel(leg.goal) : `观察站 ${leg.index}`,
      role: leg.role, lengthMm: Math.round(leg.length_m*1000),
      points: leg.path.map((p) => ({x_mm: Math.round(p[0]*1000), y_mm: Math.round(p[1]*1000)})),
      navStatus: "PENDING"})),
  } : plan && plan.length >= 2 ? {
    legs: [{ leg_id: "plan", index: 1, from: "ROBOT", to: "GOAL", role: "VISIT", lengthMm: 0,
             points: plan.map((point) => ({ x_mm: Math.round(point[0] * 1000), y_mm: Math.round(point[1] * 1000) })),
             navStatus: "SUCCEEDED" }],
  } : null;
  const stationRows = (state.context.stations || []).map((station) => {
    const name = station.internal_id;
    return {
      id: station.id,
      caption: stations[name] === "OBSERVING" ? "正在拍照留证"
        : stations[name] === "NAV_RETRY" ? "正在重新规划"
        : stations[name] === "NAVIGATING" ? "正在前往"
        : ["FAILED_NAV", "NAV_FAILED"].includes(stations[name]) ? "未到观察位"
        : stations[name] === "OBS_DEGRADED" ? "观察不完整"
        : stations[name] === "DONE" ? "观察完成" : "",
      state: stations[name] === "DONE" || stations[name] === "SKIPPED_DONE" ? "DONE"
        : ["NAVIGATING", "NAV_RETRY"].includes(stations[name]) ? "NAVIGATING"
        : stations[name] === "OBSERVING" ? "OBSERVING"
        : ["FAILED_NAV", "NAV_FAILED", "OBS_DEGRADED"].includes(stations[name]) ? "FAILED"
        : currentModeName === "PATROL" && state.status?.patrol?.pause_requested ? "PAUSED" : "PENDING",
    };
  });
  const navRow = state.status?.manual_nav;
  const navView = navRow ? { ...navRow } : null;
  if (navView && state.navPending
      && (navView.phase === "NAVIGATING" || navView.phase === "CANCELING")) {
    // A local replacement target is only a marker until "替换并预览" asks the
    // backend to cancel the old Action and compute a new Nav2 route.
    navView.pending = state.navPending;
  }
  view.refresh({
    preview: route ? { route } : null,
    status: {
      robot: robot?.pose ? { pose: robot.pose } : null,
      stations: stationRows,
      currentStation: patrol.engine_alive && activeStation ? { id: activeStation.id } : null,
      phase: state.status?.patrol?.state,
      trail: state.trail,
    },
    slots,
    nav: navView,
  });
}

// ------------------------------------------------------------- patrol ----
function renderPatrol() {
  const patrol = state.status?.patrol || {};
  const order = patrol.station_order?.length ? patrol.station_order : Object.keys(patrol.stations || {});
  const done = (patrol.completed || []).length;
  $("patrol-progress").max = order.length || 4;
  $("patrol-progress").value = done;
  $("patrol-progress-text").textContent = `${done}/${order.length || 4}`;
  setBadge($("patrol-badge"), PATROL_TEXT[patrol.state] || patrol.state || "待命", patrol.state || "IDLE");
  const list = $("patrol-stations");
  list.replaceChildren();
  const names = order.length ? order : (state.context?.stations || []).map((station) => station.internal_id);
  for (const [index, name] of names.entries()) {
    const row = patrol.stations?.[name] || "PENDING";
    const label = (state.context?.stations || []).find((station) => station.internal_id === name);
    const li = document.createElement("li");
    li.className = `station-row is-${String(row).toLowerCase().replace(/_/g, "-")}`;
    li.innerHTML = `<b>${index + 1}</b><span>${esc(label?.name || name)}</span><em>${esc(STATION_TEXT[row] || row)}</em>`;
    list.append(li);
  }
  const draft = state.drafts.PATROL;
  const running = Boolean(patrol.engine_alive || patrol.pending);
  const homePaused = Boolean(patrol.home_paused);
  const blocked = currentMode() !== "PATROL" || running || homePaused || draft.busy
    || state.stopSent || state.status?.system?.stop_latched || !state.online || state.status?.mode?.switch?.busy;
  $("patrol-start").disabled = Boolean(blocked || !validTaskPreview("PATROL"));
  $("patrol-preview").disabled = Boolean(blocked || !state.patrolSelected?.length);
  $("patrol-preview").textContent = draft.busy ? "正在计算…" : "预览完整路线";
  for (const input of $("patrol-scope-options").querySelectorAll("input")) input.disabled = Boolean(running || draft.busy);
  $("patrol-pause").disabled = currentMode() !== "PATROL" || !running || patrol.pause_requested;
  $("patrol-resume").disabled = currentMode() !== "PATROL" || !patrol.pause_ready
    || state.stopSent || !state.online || state.status?.mode?.switch?.busy || state.status?.system?.stop_latched;
  renderTaskPreview("PATROL");
  const note = $("patrol-note");
  const overviewBlock = taskOverviewBlock();
  if (overviewBlock) {
    note.hidden = false;
    note.textContent = overviewBlock.detail;
  } else if (patrol.error && (running || draftOwnsBackendResult("PATROL", patrol))) {
    note.hidden = false;
    note.textContent = `执行器报告：${patrol.error}`;
  } else if (homePaused) {
    note.hidden = false;
    note.textContent = "观察位已全部完成，仅剩 HOME 返航；点击“继续”完成返航。";
  } else if (patrol.pause_requested) {
    note.hidden = false;
    note.textContent = patrol.pause_ready ? "已暂停并停稳，可切换模式或继续未完成的检查点。"
      : patrol.pause_stage === "SETTLING" ? "取消已确认，正在等待机器人停稳…" : "已请求暂停，正在等待导航取消与检查点确认…";
  } else {
    const message = patrol.terminal_note || draftNote("PATROL");
    note.hidden = !message;
    note.textContent = message;
  }
}

// ------------------------------------------------------------- teleop ----
const KEY_LABEL = { KeyW: "W", KeyA: "A", KeyS: "S", KeyD: "D" };

function renderTeleop() {
  const teleop = state.status?.teleop || {};
  const nav = state.status?.manual_nav || {};
  const gp = state.gamepadUi || {};
  const gpGear = gp.browser?.gear || gp.usb?.gear || state.gamepad.gear;
  const gpDeadman = gp.usb ? gp.usb.deadman : gp.browser?.deadman;
  const kb = state.keyboard;
  const driving = Boolean(kb.session) || kb.claiming || Boolean(gp.source);
  const navMoving = nav.phase === "NAVIGATING" || nav.phase === "CANCELING";
  setBadge($("teleop-badge"),
    nav.phase === "NAVIGATING" ? "地图导航中"
      : nav.phase === "PREVIEW" ? "路线预览"
      : teleop.owner ? "人工驾驶中" : "未接管",
    navMoving ? "EXECUTING" : teleop.owner ? "TELEOP" : "IDLE");
  $("teleop-owner").textContent = kb.session ? "本页键盘（WASD）" : teleop.lease_client || "—";
  $("teleop-gear").textContent = kb.session
    ? "WASD · 固定低速 0.10 m/s"
    : "WASD 待命 · 固定低速";
  $("teleop-deadman").textContent = kb.session
    ? (kb.brake ? "空格软停车（零速）"
      : kb.keys.size ? `${[...kb.keys].map((code) => KEY_LABEL[code] || code).join("+")} 按住`
      : "无输入（零速）")
    : gp.source ? (gpDeadman ? "LB 按住" : "LB 未按（零速）") : "—";
  const twist = state.telemetry.latest?.data?.odom_twist
    || state.status?.robot?.velocity || {};
  $("teleop-velocity").textContent =
    `${Number(twist.linear || 0).toFixed(2)} / ${Number(twist.angular || 0).toFixed(2)}`;
  $("teleop-nav").textContent = nav.phase === "PREVIEW"
    ? `预览 ${Number(nav.plan?.length_m ?? 0).toFixed(2)} m · 待确认`
    : nav.phase === "NAVIGATING"
      ? `行驶中 · 剩余直线 ${Number(nav.remaining_m ?? 0).toFixed(2)} m`
      : nav.phase === "CANCELING" ? "正在取消并停稳"
      : nav.phase === "DONE" ? "已到达并停稳"
      : nav.phase === "FAILED" ? `失败：${nav.error || "未到达"}`
      : "未设置";
  $("teleop-joy").textContent = gp.usb?.connected ? "USB 在线（deadman 可用）"
    : teleop.gamepad_ready ? "ROS 手柄在线（deadman 可用）" : "未连接";
  const release = $("teleop-release");
  if (release) release.disabled = !driving;
  const note = $("teleop-note");
  if (nav.phase === "CANCELING") {
    note.hidden = false;
    note.textContent = "正在取消地图导航并确认物理停稳，请稍候。";
  } else if (nav.phase === "NAVIGATING") {
    note.hidden = false;
    note.textContent = nav.plan?.planner === "nav2_compute_path_to_pose"
      ? "地图导航执行中：Nav2 经 Motion Arbiter 行驶。要人工接管请先按 Esc 取消导航。"
      : "路线执行中：前端 MOCK 数据，不会移动机器人；Esc 取消。";
  } else if (nav.phase === "PREVIEW") {
    note.hidden = false;
    note.textContent = nav.plan?.planner === "nav2_compute_path_to_pose"
      ? "路线预览：橙色路径是 Nav2 ComputePathToPose 的真实输出；点击“确认前往”后才会行驶。"
      : "路线预览：前端 MOCK 数据，不是 Nav2 结果；确认只改变页面状态。";
  } else if (teleop.owner && !driving) {
    note.hidden = false;
    note.textContent = "控制权被本页之外的会话持有（例如实体手柄或另一浏览器）。";
  } else if (currentMode() === "TELEOP" && !driving) {
    note.hidden = false;
    note.textContent = "按 W/A/S/D 直接接管（固定低速）；空格软停车，Esc 结束驾驶；右键地图设置导航目标。";
  } else {
    note.hidden = true;
  }
}

function renderDriveHud() {
  const nav = state.status?.manual_nav || {};
  const kb = state.keyboard;
  const twist = state.telemetry.latest?.data?.odom_twist
    || state.status?.robot?.velocity || {};
  const moving = nav.phase === "NAVIGATING" || nav.phase === "CANCELING";
  let codeName = "IDLE";
  let text = "非人工驾驶模式";
  if (moving) { codeName = "NAV"; text = nav.phase === "CANCELING" ? "取消导航中" : "地图导航中"; }
  else if (state.status?.system?.stop_latched) { codeName = "BLOCKED"; text = "STOP 锁存"; }
  else if (kb.session) { codeName = "DRIVE"; text = "人工驾驶中"; }
  else if (kb.claiming) { codeName = "DRIVE"; text = "正在接管…"; }
  else if (nav.phase === "PREVIEW") { text = "路线预览 · 待确认"; }
  else if (currentMode() === "TELEOP") { text = "按 W/A/S/D 接管"; }
  const stateEl = $("hud-state");
  const hud = stateEl.closest(".drive-hud");
  if (hud) hud.hidden = currentMode() !== "TELEOP" && !moving && !kb.session;
  stateEl.textContent = text;
  stateEl.dataset.state = codeName;
  $("hud-speed").textContent =
    `v ${Number(twist.linear || 0).toFixed(2)} · ω ${Number(twist.angular || 0).toFixed(2)}`;
  for (const chip of document.querySelectorAll(".hud-key")) {
    chip.dataset.active = String(Boolean(kb.session) && !kb.brake
      && kb.keys.has(chip.dataset.code));
  }
  $("hud-brake").hidden = !kb.brake;
  $("hud-hint").textContent = moving ? "Esc 取消 · 右键换目标"
    : state.navPending ? "点“替换并预览”应用新目标"
    : kb.session ? (kb.brake ? "空格软停中 · 松开恢复" : "松开全部方向键 = 零速并释放")
    : nav.phase === "PREVIEW" ? "确认前往 · 或按 WASD 接管"
    : currentMode() === "TELEOP" ? "WASD 可组合成弧线" : "先切换到人工驾驶";
}

// ----------------------------------------------------------------- AI ----
function editTask(mode) {
  const draft = state.drafts[mode];
  const old = draft.preview;
  draft.revision += 1;
  draft.preview = null;
  draft.submitted = null;
  draft.note = "草稿已更新，请预览完整路线。";
  if (old) void apiPost(`/api/w2/${mode === "AI" ? "ai" : "patrol"}`, {
    op: "invalidate", preview_id: old.preview_id,
  }).catch(() => {});
}

function validTaskPreview(mode) {
  const draft = state.drafts[mode], p = draft.preview;
  return Boolean(p && p.phase === "PREVIEW" && !p.consumed && p.revision === draft.revision
    && p.run_id === state.runId && p.generation === state.status?.mode?.generation
    && p.map_version === state.status?.map?.version && p.expires > state.status?.now);
}

function taskOverviewBlock() {
  if (state.status?.system?.stop_latched) {
    return {label: "STOP 锁存", detail: "安全停止已锁存，暂不能预览或执行。"};
  }
  if (state.stopSent) return {label: "正在请求 STOP", detail: "等待安全停止状态。"};
  if (state.status?.mode?.switch?.busy) {
    return {label: "模式切换中", detail: "等待控制权移交完成。"};
  }
  return null;
}

function draftOwnsBackendResult(mode, backend) {
  const draft = state.drafts[mode];
  if (draft.busy || draft.preview) return false;
  const receipt = draft.submitted;
  return receipt
    ? receipt.task_id === backend.task_id && receipt.revision === draft.revision
    : draft.revision === 0 && !draft.note;
}

function draftOverview(mode) {
  const draft = state.drafts[mode];
  const count = mode === "AI" ? state.aiGoals.length : (state.patrolSelected?.length || 0);
  if (draft.busy) return draft.preview
    ? {label: "正在提交", detail: "等待执行器确认任务。"}
    : {label: "正在规划", detail: `正在计算 ${count} 个目标的完整路线，尚未执行。`};
  if (validTaskPreview(mode)) return {label: "预览待确认", detail: `${count} 个目标 · 核对路线后确认执行`};
  if (draft.preview?.phase === "PREVIEW") return {label: "预览已过期", detail: draftNote(mode)};
  if (draft.preview?.phase === "FAILED") return {label: "预览未完成", detail: draft.note};
  if (draft.submitted?.revision === draft.revision) return {label: "已提交", detail: "等待执行器反馈。"};
  if (count) return {label: "草稿未预览", detail: `${count} 个目标 · 需要预览后才能执行`};
  return null;
}

function draftNote(mode) {
  const draft = state.drafts[mode];
  return draft.preview?.phase === "PREVIEW" && !validTaskPreview(mode)
    ? "路线预览已失效，请重新点击“预览完整路线”后再确认。"
    : draft.note;
}

function receiptFields(preview) {
  return Object.fromEntries(["task_id", "preview_id", "draft_id", "revision", "generation"]
    .map((key) => [key, preview[key]]));
}

async function previewTask(mode) {
  const draft = state.drafts[mode];
  if (draft.busy) return;
  const revision = draft.revision, run = state.runId;
  draft.busy = true;
  draft.preview = null;
  draft.submitted = null;
  draft.note = "正在逐段计算完整路线，尚未执行…";
  renderAll();
  const body = {op: "preview", draft_id: draft.id, revision};
  if (mode === "AI") Object.assign(body, {goals: structuredClone(state.aiGoals), return_home: state.aiReturnHome});
  else body.stations = [...(state.patrolSelected || [])];
  try {
    const answer = await apiPost(`/api/w2/${mode === "AI" ? "ai" : "patrol"}`, body);
    if (revision !== draft.revision || run !== state.runId || currentMode() !== mode) return;
    draft.preview = answer.preview;
    draft.note = "全部路线已计算。核对目标顺序与返航设置后，点击确认执行。";
  } catch (error) {
    if (revision !== draft.revision || run !== state.runId) return;
    draft.preview = error.payload?.preview || null;
    draft.note = `预览失败：${error.message} 本次预览未发送运动指令。可调整障碍或目标后重新预览。`;
  } finally { draft.busy = false; renderAll(); }
}

async function startTask(mode) {
  const draft = state.drafts[mode];
  if (draft.busy || !validTaskPreview(mode)) return;
  const body = {op: "start", ...receiptFields(draft.preview)};
  if (mode === "AI") Object.assign(body, {goals: state.aiGoals, return_home: state.aiReturnHome, source: state.aiSource || "MAP"});
  else body.stations = [...(state.patrolSelected || [])];
  draft.busy = true;
  renderAll();
  try {
    const answer = await apiPost(`/api/w2/${mode === "AI" ? "ai" : "patrol"}`, body);
    draft.submitted = { task_id: answer.task_id || body.task_id, revision: draft.revision };
    draft.preview = null;
    draft.note = "任务已提交，等待执行器反馈。";
    await poll();
  } catch (error) {
    draft.preview = null;
    draft.note = `启动失败：${error.message} 请重新预览。`;
  } finally { draft.busy = false; renderAll(); }
}

function renderTaskPreview(mode) {
  const box = $(mode === "AI" ? "ai-preview-summary" : "patrol-preview-summary");
  const draft = state.drafts[mode], preview = draft.preview;
  box.hidden = !preview;
  if (!preview) return;
  const expired = preview.phase === "PREVIEW" && !validTaskPreview(mode);
  const title = preview.phase === "FAILED" ? "路线未全部计算，不能启动"
    : expired ? "预览已失效，请重新计算" : "完整路线预览";
  const rows = (preview.legs || []).map((leg) => {
    const end = leg.goal_pose;
    return `<li><b>${leg.role === "HOME" ? "返航 HOME" : `${leg.index}. ${esc(leg.goal ? goalLabel(leg.goal) : "目标")}`}</b>`
      + (leg.status === "NOT_CALCULATED" ? `<span>未计算：${esc(leg.error)}</span>`
        : `<span>${leg.already_at_target ? "已在目标处" : `${Number(leg.length_m).toFixed(2)} m`}`
          + ` · map (${end.x.toFixed(2)}, ${end.y.toFixed(2)}) m · ${(end.yaw*180/Math.PI).toFixed(0)}°</span>`)
      + `</li>`;
  }).join("");
  box.innerHTML = `<strong>${title}</strong><ol>${rows}</ol><p>总长 ${Number(preview.length_m || 0).toFixed(2)} m`
    + ` · 行驶估时 ${preview.eta_s || 0} s（不含观察、等待与绕行）</p>`
    + `<p>${preview.return_home ? "完成后返回 HOME" : "完成后停留在末目标"}。后续各段执行前会按现场变化重新校验。</p>`;
}

function buildPatrolScope() {
  const stations = state.context?.stations || [];
  if (state.patrolSelected === null) state.patrolSelected = stations.map((s) => s.internal_id);
  const host = $("patrol-scope-options");
  host.replaceChildren();
  for (const station of stations) {
    const label = document.createElement("label"), input = document.createElement("input");
    input.type = "checkbox";
    input.value = station.internal_id;
    input.checked = state.patrolSelected.includes(station.internal_id);
    input.addEventListener("change", () => {
      state.patrolSelected = [...host.querySelectorAll("input:checked")].map((el) => el.value);
      editTask("PATROL"); renderAll();
    });
    label.append(input, ` ${station.name}`);
    host.append(label);
  }
}

function goalKey(goal) {
  if (goal.kind === "station") return `S:${goal.id}`;
  if (goal.kind === "inspection") return `I:${goal.id}`;
  return `P:${goal.x_mm}:${goal.y_mm}`;
}

function goalLabel(goal) {
  if (goal.kind === "station") {
    return (state.context?.stations || []).find((station) => station.id === goal.id)?.name || goal.id;
  }
  if (goal.kind === "inspection") {
    const meta = (state.context?.slots || []).find((slot) => slot.slotId === goal.id);
    return meta ? `货位 ${displaySlot(goal.id)}（${meta.level} 层）` : `货位 ${displaySlot(goal.id)}`;
  }
  return `点位 (${(goal.x_mm / 1000).toFixed(2)}, ${(goal.y_mm / 1000).toFixed(2)})`;
}

function addAiGoal(goal) {
  if (currentMode() !== "AI" || !state.online || state.stopSent || state.status?.system?.stop_latched
      || state.status?.mode?.switch?.busy || state.drafts.AI.busy
      || ["RUNNING", "CANCELING"].includes(state.status?.ai?.phase)) {
    notice("任务运行或收尾期间不能修改草稿，请等待结束。");
    return;
  }
  const key = goalKey(goal);
  if (state.aiGoals.some((row) => goalKey(row) === key)) return;
  state.aiGoals.push(goal);
  editTask("AI");
  renderAi();
  renderStatusStrip();
}

function renderAi() {
  const ai = state.status?.ai || {};
  const phaseText = {IDLE: "空闲", RUNNING: "执行中", CANCELING: "正在取消", CANCELED: "已取消", STOPPED: "已停止", COMPLETED: "已完成", INCOMPLETE: "部分完成", FAILED: "失败"};
  setBadge($("ai-badge"), phaseText[ai.phase] || ai.phase || "空闲", ai.phase || "IDLE");
  const list = $("ai-goals");
  const signature = JSON.stringify(state.aiGoals);
  if (list.dataset.signature !== signature) {
  list.dataset.signature = signature;
  list.replaceChildren();
  state.aiGoals.forEach((goal, index) => {
    const row = document.createElement("div");
    row.className = "goal-row";
    row.innerHTML = `<b>${index + 1}</b><span>${esc(goalLabel(goal))}</span>`;
    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "icon-button";
    remove.textContent = "移除";
    remove.onclick = () => {
      state.aiGoals.splice(index, 1);
      editTask("AI");
      renderAll();
    };
    const order = document.createElement("span");
    order.className = "goal-actions";
    for (const [text, shift] of [["↑", -1], ["↓", 1]]) {
      const button = document.createElement("button");
      button.type = "button";
      button.textContent = text;
      button.setAttribute("aria-label", `${text === "↑" ? "上移" : "下移"}目标 ${index + 1}`);
      button.dataset.outsideRange = String(index + shift < 0 || index + shift >= state.aiGoals.length);
      button.disabled = button.dataset.outsideRange === "true";
      button.onclick = () => {
        [state.aiGoals[index], state.aiGoals[index + shift]] = [state.aiGoals[index + shift], state.aiGoals[index]];
        editTask("AI"); renderAll();
      };
      order.append(button);
    }
    order.append(remove);
    row.append(order);
    list.append(row);
  });
  if (!state.aiGoals.length) {
    const empty = document.createElement("p");
    empty.className = "empty-note";
    empty.textContent = "尚未选择目标：点击地图设置点位、点击观察站或货位标记。";
    list.append(empty);
  }
  }
  const busy = ai.phase === "RUNNING" || ai.phase === "CANCELING";
  const draft = state.drafts.AI;
  const blocked = currentMode() !== "AI" || busy || draft.busy || !state.online
    || state.stopSent || state.status?.system?.stop_latched || state.status?.mode?.switch?.busy;
  $("ai-preview").disabled = Boolean(blocked || !state.aiGoals.length);
  $("ai-preview").textContent = draft.busy ? "正在处理…" : "预览完整路线";
  $("ai-start").disabled = Boolean(blocked || !validTaskPreview("AI"));
  $("ai-cancel").disabled = !busy || ai.phase === "CANCELING";
  $("ai-clear").disabled = Boolean(blocked);
  $("ai-home").disabled = Boolean(blocked);
  $("ai-add-station").disabled = Boolean(blocked);
  for (const button of list.querySelectorAll("button")) button.disabled = Boolean(blocked || button.dataset.outsideRange === "true");
  aiPanel?.setEnabled(!blocked);
  renderTaskPreview("AI");
  $("ai-home").dataset.active = String(state.aiReturnHome);
  const legs = $("ai-legs");
  legs.replaceChildren();
  for (const leg of ai.legs || []) {
    const div = document.createElement("div");
    div.className = `ai-leg ${leg.ok ? "is-ok" : "is-fail"}`;
    div.textContent = `#${leg.index} ${leg.ok ? "到达" : leg.canceled ? "已取消" : "失败"} · status ${leg.status ?? "—"}`;
    legs.append(div);
  }
  const note = $("ai-note");
  const running = ai.phase === "RUNNING" || ai.phase === "CANCELING";
  const sameTask = draftOwnsBackendResult("AI", ai);
  const overviewBlock = taskOverviewBlock();
  const localNote = draftNote("AI");
  if (overviewBlock) {
    note.hidden = false;
    note.textContent = overviewBlock.detail;
  } else if (ai.phase === "CANCELING") {
    note.hidden = false;
    note.textContent = "正在取消任务，等待导航终态、停稳与执行线程退出…";
  } else if (ai.error && sameTask) {
    note.hidden = false;
    note.textContent = `任务结束：${ai.error}`;
    state.aiNote = "";
  } else if (["COMPLETED", "INCOMPLETE", "CANCELED", "STOPPED"].includes(ai.phase) && sameTask) {
    note.hidden = false;
    note.textContent = ai.phase === "COMPLETED" ? "任务执行结束；实际观测与未判定项可在“结果”中查看。"
      : ai.phase === "INCOMPLETE" ? "导航已结束，部分观测未完成；请查看结果与未知原因。"
      : ai.phase === "CANCELED" ? "任务已取消并完成收尾；再次执行需要重新预览。" : "任务已停止，安全停止仍保持锁存。";
    state.aiNote = "";
  } else if (localNote && !running) {
    note.hidden = false;
    note.textContent = localNote;
  } else if (state.aiNote && !running) {
    // The preview answer is written once by its click handler; this poll
    // re-render ran every 700 ms and used to hide it before it could be read.
    // Keep a sticky line until the task starts, errors or completes.
    note.hidden = false;
    note.textContent = state.aiNote;
  } else {
    note.hidden = true;
  }
}

// ------------------------------------------------------------ inventory ---
function renderInventory() {
  if (!taskResults) taskResults = new TaskResults(apiGet);
  taskResults.render(state.status, state.context, (rackId) => {
    if (archiveReadOnly()) { notice("归档回看为只读，不能加入巡检草稿。"); return; }
    if (currentMode() !== "AI") { notice("请先切换到 AI 自主任务，再加入货架巡检。"); return; }
    addAiGoal({kind: "inspection", id: rackId});
  }, {
    snapshot: snapshotValid() ? state.slotSnapshot : null,
    error: state.slotError,
    selected: state.slotSelected,
    onSelect: (slotId) => selectSlot(slotId),
  });
}

// --------------------------------------------------------------- camera ---
const cameraView = createCameraView({image: $("camera-image"), empty: $("camera-empty"), stamp: $("camera-stamp")});

function renderCamera() {
  cameraView.update(state.status, state.online);
}

// ------------------------------------------------------------------ log ---
function renderLog() {
  const list = $("log-list");
  list.replaceChildren();
  for (const row of (state.status?.log || []).slice(-18).reverse()) {
    const li = document.createElement("li");
    const timestamp = typeof row.utc === "number" ? row.utc * 1000 : row.utc;
    const clock = timestamp && Number.isFinite(new Date(timestamp).getTime())
      ? new Date(timestamp).toLocaleTimeString("zh-CN", { hour12: false })
      : Number.isFinite(row.monotonic) ? `+${row.monotonic.toFixed(1)} s` : "—";
    li.innerHTML = `<time>${esc(clock)}</time><span>${esc(row.text || row.event)}</span>`;
    list.append(li);
  }
}

function renderAll() {
  renderTop();
  recheckPanel?.update(state.online ? state.status : null, state.online ? evidenceOrigin(state.status) : null);
  renderStatusStrip();
  renderMap();
  renderPatrol();
  if (state.online && state.status) {
    voiceEvents?.update({ ...state.status, mapSlots: slotRows().map(({stationId, rackId, observationStatus, slotId}) => ({
      station: state.context?.stations?.find((item) => item.rack_id === rackId)?.internal_id || stationId,
      slotId, observationStatus,
    })) });
  }
  renderTeleop();
  renderDriveHud();
  renderNavDock();
  renderAi();
  renderInventory();
  refreshSlotColorKey();
  renderSlotDetail();
  renderBrief?.(state.status, snapshotValid() ? state.slotSnapshot : null);
  renderCamera();
  renderLog();
  renderLiveCard();
  renderFreshStrip();
}

const preflightLabels = {
  run_identity: "运行身份", c2_preflight: "C2 启动预检", gazebo: "Gazebo 场景与机器人",
  ros_nodes: "雷达、里程计及机器人节点", odom_tf: "里程计 TF", tf: "地图 TF",
  map: "地图", localization: "定位", nav2_lifecycle: "Nav2 生命周期",
  global_costmap: "全局代价地图", local_costmap: "局部代价地图",
  nav2_action_server: "导航 Action", stop_chain: "STOP 路径",
  collision_monitor: "碰撞监控", motion_arbiter: "运动仲裁器", motion_lease: "运动控制权",
  active_task: "任务与模式", patrol_worker: "巡检进程", camera: "相机", vision: "识别进程",
};
let preflightTicket = 0;
let preflightKey;
async function checkStartup(runId, mode) {
  const ticket = ++preflightTicket;
  let panel = $("startup-check");
  if (!panel) {
    panel = document.createElement("div");
    panel.id = "startup-check";
    panel.innerHTML = '<span role="status"></span> <button type="button">重新检查</button>';
    $("connection").parentElement.after(panel);
  }
  const label = panel.querySelector("span");
  label.onpointerenter = () => { label.title = label.textContent; };
  panel.querySelector("button").onclick = () => checkStartup(runId, mode);
  const deadline = performance.now() + 15000;
  label.textContent = "CHECKING · 正在检查系统";
  do {
    if (ticket !== preflightTicket) return;
    try {
      const gate = await apiGet(`/api/w2/readiness?mode=${mode}`, {signal: AbortSignal.timeout(2500)});
      if (ticket !== preflightTicket) return;
      if (gate.run_id !== runId || !Array.isArray(gate.checks)) throw new Error("运行身份或检查回执无效");
      const failures = gate.checks.filter(row => row.blocks);
      if (!failures.length) {
        label.textContent = "READY · 当前模式预检通过";
        return;
      }
      const details = failures.map(row => {
        const fallback = {UNKNOWN: "缺少当前回执", STALE: "数据已过期", FAIL: "检查未通过"};
        const reason = Array.isArray(row.reason) ? row.reason.join("、") : row.reason;
        return `${preflightLabels[row.check] || row.check}（${reason || fallback[row.state] || row.state}）`;
      });
      const timedOut = performance.now() >= deadline;
      label.textContent = `${timedOut ? "BLOCKED · 等待超时" : "WAITING"} · ${details.join("；")}`;
    } catch (error) {
      if (ticket === preflightTicket) label.textContent = `ERROR · 检查未完成（${error.message}）`;
      return;
    }
    if (performance.now() >= deadline) return;
    await new Promise(resolve => setTimeout(resolve, 1000));
  } while (true);
}

// ------------------------------------------------------------- polling ---
async function poll() {
  if (pollBusy) return;
  pollBusy = true;
  try {
    const status = await apiGet("/api/w2/status", {signal: AbortSignal.timeout(2500)});
    const previousTask = state.status?.task_id;
    const previousRun = state.statusRunId;
    state.statusRunId = status.run_id;
    if (previousRun && previousRun !== status.run_id) {
      // A new run must never inherit the previous run's trail, demo marker,
      // keyboard lease or pending map target.
      state.trail = [];
      state.navPending = null;
      state.navError = "";
      state.aiGoals = [];
      state.stopSent = false;
      state.patrolSelected = null;
      state.slotSnapshot = null;
      state.slotError = "";
      state.slotSelected = null;
      state.slotPhotoZoom = 1;
      state.slotPhotoRoi = true;
      for (const draft of Object.values(state.drafts)) {
        draft.id = crypto.randomUUID(); draft.revision += 1; draft.preview = null;
        draft.note = "运行会话已变化，请重新选择目标并预览。";
      }
      void loadContext();
      const kb = state.keyboard;
      if (kb.session || kb.claiming) {
        kb.generation += 1;
        kb.session = null;
        kb.keys.clear();
        kb.brake = false;
        kb.releaseArmed = false;
        stopKeyboardLoop();
        notice("工作台已绑定新的运行会话，键盘驾驶已停止。");
      }
    }
    if (previousTask !== status.task_id) {
      state.slotSelected = null;
      state.slotPhotoZoom = 1;
      state.slotPhotoRoi = true;
      view.setSelection({slotId: null});
    }
    if (previousRun !== status.run_id) {
      cameraView.reset();
      obstacleControls?.reset();
      voiceEvents?.reset();
    }
    state.status = status;
    window.dispatchEvent(new CustomEvent("warehouse-status", {detail: status}));
    const gateMode = status.mode?.current === "TELEOP" ? "MAP_NAV" : "AUTO_PATROL";
    const gateBusy = status.patrol?.engine_alive || status.manual_nav?.phase === "NAVIGATING";
    const gateKey = evidenceOrigin(status) === "LIVE" ? `${status.run_id}:${gateMode}:${Boolean(gateBusy)}` : null;
    if (gateKey !== preflightKey) {
      preflightKey = gateKey;
      if (gateKey && !gateBusy) checkStartup(status.run_id, gateMode);
      else {
        preflightTicket++;
        $("startup-check")?.remove();
      }
    }
    state.runId = status.run_id;
    state.online = true;
    obstacleControls?.update(status);
    view.setObstacleReceipt(status.obstacle, evidenceOrigin(status));
    const backup = status.backup_observation;
    const backupLine = $("w268-backup-status");
    if (backupLine) backupLine.textContent = backup
      ? `备用观察 · ${stationLabel(backup.station)} · ${backup.used.map(item => item.side === "LEFT" ? "左侧" : "右侧").join("、") || "未派发"} · ${backup.reason}`
      : "";
    const verificationLine = $("w268-verification-status");
    if (verificationLine) {
      const found = (status.inventory?.slots || []).filter(row => row.verification_w268);
      const flagged = status.inventory?.verification_anomalies || [];
      const matched = found.filter(row => row.verification_w268.state === "MATCHED").length;
      const uncertain = (status.inventory?.slots || []).filter(row => row.state === "UNKNOWN" && row.unknown_reason !== "NOT_OBSERVED").length;
      verificationLine.textContent = found.length ? `已核验 ${found.length} 箱，${matched} 箱一致`
        + (uncertain ? `，${uncertain} 个货位待确认` : "")
        + (flagged.length ? ` · ${flagged.map(row => `${displaySlot(row.slot_id)} ${row.label}`).join("；")}` : "") : "";
    }
    gamepadModule?.updateStatus(status);
    // Safety state that arrives from the host always wins over local belief.
    if (status.system?.stop_latched
        && (state.keyboard.session || state.keyboard.claiming)) {
      keyboardSafetyRelease("stop_latched");
    }
    if (state.keyboard.session
        && performance.now() - state.keyboard.sessionAt > 2000
        && !status.teleop?.sessions?.[state.keyboard.session]) {
      abandonKeyboard("驾驶会话已结束（控制权已被回收）。");
    }
    if (state.navPending && !NAV_ACTIVE.has(status.manual_nav?.phase)) {
      state.navPending = null;
    }
    // Telemetry owns the trail whenever it exists (even a stale collector
    // freezes it); this fallback only covers a page without a collector.
    telemetryClient?.bindStatus(status);
    renderCamera();
    if (!state.telemetry.latest) accumulateTrail(status?.robot?.pose);
    // Evidence fetch must not delay the safety/lease handling above.
    if (previousRun !== status.run_id || previousTask !== status.task_id) {
      state.slotSnapshot = null;
      renderSlotDetail();
      renderBrief?.(status, null);
    }
    await refreshSlotSnapshot();
  } catch (error) {
    state.online = false;
    state.slotSnapshot = null;
    state.slotSelected = null;
    state.slotError = "观测连接已断开";
    preflightKey = null;
    preflightTicket++;
    const startupLabel = $("startup-check")?.querySelector("span");
    if (startupLabel) startupLabel.textContent = "ERROR · 工作台连接中断";
    voiceEvents?.reset();
    obstacleControls?.reset();
    view.setObstacleReceipt(null, null);
    // A page that cannot see the robot must not keep a drive lease alive.
    if (state.keyboard.session || state.keyboard.claiming) {
      keyboardSafetyRelease("status_unreachable");
    }
    gamepadModule?.updateStatus(null);
    telemetryClient?.bindStatus(null);
    cameraView.reset();
  } finally {
    pollBusy = false;
  }
  renderAll();
}

// 实际轨迹：the pose reported by the operator (TF/odometry) on each poll is
// the only position source common to all three modes (the operator's own
// `trajectory` is only sampled during Nav2 legs, and `actual_path` is the
// bound plan of the current leg, not the travelled trace).  Sampling it here
// keeps the map honest in PATROL, TELEOP and AI alike; it is labelled as a
// ~1.4 Hz display sample, not a precise odometry log.
function accumulateTrail(pose) {
  if (!pose) return;
  const trail = state.trail;
  const last = trail[trail.length - 1];
  if (last && Math.hypot(pose.x_mm - last[0], pose.y_mm - last[1]) < 20
      && Math.abs(pose.yaw_urad - (last[2] || 0)) < 5e4) return;
  trail.push([pose.x_mm, pose.y_mm, pose.yaw_urad]);
  if (trail.length > 4000) trail.splice(0, trail.length - 4000);
}

// A transient notice replaces alert(): alert() blocks headless Chrome and
// would freeze the page (and the keyboard release path with it).
function notice(text) {
  const box = $("toast");
  if (!box) return;
  box.hidden = false;
  box.textContent = String(text);
  clearTimeout(notice.timer);
  notice.timer = setTimeout(() => { box.hidden = true; }, 6000);
}

// --------------------------------------------------------- mode switching --
async function requestSwitch(target) {
  if (target === currentMode()) return;
  if (state.stopSent) {
    notice("安全停止已请求，不能继续切换模式。");
    return;
  }
  editTask("AI"); editTask("PATROL");
  try {
    const answer = await apiPost("/api/w2/switch", { target, reason: "operator" });
    if (!answer.ok) notice(answer.error || "切换请求被拒绝");
  } catch (error) {
    notice(`切换失败：${error.message}`);
  }
}

function openSwitchDialog(target) {
  const nav = state.status?.manual_nav || {};
  if (["PREVIEW", "NAVIGATING", "CANCELING"].includes(nav.phase)) {
    notice("请先按 Esc 结束地图导航（或等待到达并清除目标），再切换模式。");
    return;
  }
  keyboardSafetyRelease("mode_dialog");
  state.switchPending = target;
  $("switch-summary").textContent =
    `将从 ${MODE_LABEL[currentMode()]} 切换到 ${MODE_LABEL[target]}：先回收旧模式控制权，` +
    "确认物理停稳后再授予新权限。切换不会自动启动新任务。";
  $("switch-dialog").showModal();
}

// ---------------------------------------------------------------- actions --
async function doStop() {
  editTask("AI"); editTask("PATROL");
  state.stopSent = true;
  keyboardSafetyRelease("stop_requested");
  renderAll();
  try {
    await apiPost("/api/w2/stop", {});
  } catch (error) {
    notice(`STOP 请求失败：${error.message}`);
  }
}

async function patrolAction(op, body = {}) {
  try {
    const answer = await apiPost("/api/w2/patrol", { op, ...body });
    if (!answer.ok) notice(answer.error || "巡检指令被拒绝");
  } catch (error) {
    notice(`巡检指令失败：${error.message}`);
  }
}

async function claimTeleop(source) {
  try {
    const answer = await apiPost("/api/w2/teleop", {
      op: "claim", source, client: `${source}-${Math.random().toString(36).slice(2, 8)}`,
    });
    if (!answer.ok) throw new Error(answer.error);
    state.gamepad.session = answer.session;
    startGamepadLoop();
  } catch (error) {
    notice(`接管失败：${error.message}`);
  }
}

async function releaseTeleop(source) {
  if (source !== "gamepad") return;
  const session = state.gamepad.session;
  if (!session) return;
  try {
    await apiPost("/api/w2/teleop", { op: "release", session, reason: "operator" });
  } catch (error) { /* reported in log */ }
  state.gamepad.session = null;
  stopGamepadLoop();
}

// ------------------------------------------------------------ keyboard ----
// Arcade drive: W/S forward-back, A/D left-right, combinations produce arcs.
// The frozen arbiter teleop maps KeyW/A/S/D and a synthetic "Control" key to
// its LOW gear (0.10 m/s / 0.40 rad/s).  No Shift gear, no arrows, no
// auto-repeat: a held key is one entry in the set, refreshed by the 90 ms
// loop.  Releasing every direction key sends one confirmed zero frame and
// only then releases the lease.
const DRIVE_CODES = new Set(["KeyW", "KeyA", "KeyS", "KeyD"]);

function keyboardFrame() {
  const keys = state.keyboard.brake ? [] : [...state.keyboard.keys];
  if (keys.length) keys.push("Control");     // frozen LOW gear, always
  return { keys, focused: document.hasFocus(), deadman: true };
}

function beaconTeleop(body) {
  // Best-effort release when the page is going away; the host's input-gap
  // watchdog is the guaranteed backstop.
  try {
    fetch("/api/w2/teleop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ run_id: state.runId, ...body }),
      keepalive: true,
    }).catch(() => {});
  } catch {
    // A blocked keepalive is covered by the watchdog.
  }
}

function keyboardBlockReason() {
  if (currentMode() !== "TELEOP") return "请先切换到“人工驾驶”页面，WASD 才能驾驶。";
  if (!state.online || !state.status) return "工作台未连接，暂不能接管。";
  if (state.stopSent || state.status.system?.stop_latched) return "安全停止已请求或锁存，不能驾驶。";
  if (state.status.mode?.switch?.busy) return "模式切换进行中，请稍候。";
  const nav = state.status.manual_nav || {};
  if (nav.phase === "NAVIGATING" || nav.phase === "CANCELING") {
    return "地图导航行驶中，不能人工驾驶；按 Esc 取消导航。";
  }
  return null;
}

let teleopHintAt = 0;
function maybeNoticeTeleopHint(text) {
  const now = performance.now();
  if (now - teleopHintAt < 2500) return;
  teleopHintAt = now;
  notice(text || "请先切换到“人工驾驶”页面，WASD 才能驾驶。");
}

function abandonKeyboard(message, detail) {
  const kb = state.keyboard;
  kb.session = null;
  kb.keys.clear();
  kb.brake = false;
  kb.releaseArmed = false;
  stopKeyboardLoop();
  if (message) notice(detail ? `${message}：${detail}` : message);
  renderDriveHud();
  renderTeleop();
}

let keyboardInFlight = false;
let keyboardAgain = false;

function pumpKeyboard() {
  const kb = state.keyboard;
  if (!kb.session) return;
  if (keyboardInFlight) { keyboardAgain = true; return; }
  const session = kb.session;
  const frame = keyboardFrame();
  const releaseAfter = kb.releaseArmed && !frame.keys.length;
  keyboardInFlight = true;
  apiPost("/api/w2/teleop", { op: "keys", session, ...frame })
    .then((answer) => {
      if (kb.session !== session) return;
      if (!answer.ok) {
        abandonKeyboard("驾驶会话已失效", answer.error);
        return;
      }
      if (releaseAfter && kb.session === session
          && !kb.keys.size && !kb.brake) {
        void releaseKeyboardLease("keys_released");
      }
    })
    .catch(() => {
      // The host lease watchdog releases on the input gap.  Stop using this
      // dead session immediately so the page never looks like it is driving.
      if (kb.session === session) abandonKeyboard("网络中断，已停止发送驾驶帧");
    })
    .finally(() => {
      keyboardInFlight = false;
      if (keyboardAgain) { keyboardAgain = false; pumpKeyboard(); }
    });
}

async function releaseKeyboardLease(reason) {
  const kb = state.keyboard;
  const session = kb.session;
  if (!session) return;
  kb.session = null;
  kb.releaseArmed = false;
  kb.keys.clear();
  kb.brake = false;
  stopKeyboardLoop();
  try {
    await apiPost("/api/w2/teleop", { op: "release", session, reason });
  } catch {
    beaconTeleop({ op: "release", session, reason });
  }
  renderDriveHud();
  renderTeleop();
}

// Safety path: blur / hidden page / pagehide / offline / Esc / stuck input.
// It clears keys, attempts one zero frame followed by a release, and never
// leaves the page believing it still owns a lease.
function keyboardSafetyRelease(reason) {
  const kb = state.keyboard;
  kb.generation += 1;
  const session = kb.session;
  kb.keys.clear();
  kb.brake = false;
  kb.releaseArmed = false;
  if (!session) {
    stopKeyboardLoop();
    renderDriveHud();
    renderTeleop();
    return;
  }
  kb.session = null;
  stopKeyboardLoop();
  apiPost("/api/w2/teleop", { op: "keys", session, ...keyboardFrame() })
    .catch(() => {})
    .finally(() => beaconTeleop({ op: "release", session, reason }));
  renderDriveHud();
  renderTeleop();
}

async function claimKeyboard() {
  const kb = state.keyboard;
  if (kb.session || kb.claiming) return;
  const reason = keyboardBlockReason();
  if (reason) {
    kb.keys.clear();
    notice(reason);
    renderDriveHud();
    return;
  }
  kb.claiming = true;
  const generation = ++kb.generation;
  const client = `keyboard-${Math.random().toString(36).slice(2, 8)}`;
  try {
    const answer = await apiPost("/api/w2/teleop", {
      op: "claim", source: "keyboard", client,
    });
    if (!answer.ok) throw new Error(answer.error || "接管被拒绝");
    if (generation !== kb.generation) {
      // The user released or the page lost focus while the claim was in
      // flight; do not keep a stray lease alive.
      beaconTeleop({ op: "release", session: answer.session, reason: "claim_cancelled" });
      return;
    }
    kb.session = answer.session;
    kb.sessionAt = performance.now();
    startKeyboardLoop();
    if (!kb.keys.size && !kb.brake) kb.releaseArmed = true;
    pumpKeyboard();          // keys if held, else one zero frame then release
  } catch (error) {
    kb.keys.clear();
    notice(`接管失败：${error.message}`);
  } finally {
    kb.claiming = false;
    renderDriveHud();
    renderTeleop();
  }
}

function endKeyboard(reason = "operator_release") {
  const kb = state.keyboard;
  kb.generation += 1;
  if (!kb.session) {
    kb.keys.clear();
    kb.brake = false;
    stopKeyboardLoop();
    renderDriveHud();
    renderTeleop();
    return;
  }
  kb.keys.clear();
  kb.brake = false;
  kb.releaseArmed = true;
  pumpKeyboard();
}

function startKeyboardLoop() {
  const kb = state.keyboard;
  if (kb.timer) return;
  kb.timer = setInterval(() => {
    if (!kb.session) return;
    if (!document.hasFocus()) {
      keyboardSafetyRelease("window_blur");
      return;
    }
    if (kb.keys.size || kb.brake) pumpKeyboard();
  }, 90);
}

function stopKeyboardLoop() {
  if (state.keyboard.timer) clearInterval(state.keyboard.timer);
  state.keyboard.timer = null;
}

function typingTarget(target) {
  return target instanceof HTMLInputElement || target instanceof HTMLTextAreaElement
    || target instanceof HTMLSelectElement || Boolean(target?.isContentEditable);
}

function modalOpen() {
  return Boolean(document.querySelector("dialog[open]"));
}

document.addEventListener("keydown", (event) => {
  if (typingTarget(event.target) || modalOpen() || state.manipulatingCamera) return;
  if (event.code === "Escape") { handleEscape(event); return; }
  if (event.code === "Space") {
    if (!state.keyboard.session) return;
    event.preventDefault();
    if (event.repeat) return;
    state.keyboard.lastInput = performance.now();
    state.keyboard.brake = true;
    state.keyboard.releaseArmed = false;
    pumpKeyboard();
    renderDriveHud();
    renderTeleop();
    return;
  }
  if (!DRIVE_CODES.has(event.code)) return;
  if (event.metaKey || event.ctrlKey || event.altKey) return;   // keep browser shortcuts
  if (currentMode() !== "TELEOP") {
    maybeNoticeTeleopHint();
    return;
  }
  const nav = state.status?.manual_nav || {};
  if (nav.phase === "NAVIGATING" || nav.phase === "CANCELING") {
    maybeNoticeTeleopHint("地图导航行驶中；按 Esc 取消导航后才能人工驾驶。");
    return;
  }
  event.preventDefault();
  state.keyboard.lastInput = performance.now();
  if (event.repeat) return;                 // one key = one entry in the set
  state.keyboard.keys.add(event.code);
  state.keyboard.brake = false;
  state.keyboard.releaseArmed = false;
  renderDriveHud();
  if (!state.keyboard.session) claimKeyboard();
  else pumpKeyboard();
});

document.addEventListener("keyup", (event) => {
  if (event.code === "Space") {
    if (!state.keyboard.session) return;
    state.keyboard.lastInput = performance.now();
    state.keyboard.brake = false;
    if (!state.keyboard.keys.size) state.keyboard.releaseArmed = true;
    pumpKeyboard();
    renderDriveHud();
    renderTeleop();
    return;
  }
  if (!DRIVE_CODES.has(event.code)) return;
  state.keyboard.lastInput = performance.now();
  state.keyboard.keys.delete(event.code);
  if (!state.keyboard.session) return;
  if (!state.keyboard.keys.size && !state.keyboard.brake) state.keyboard.releaseArmed = true;
  pumpKeyboard();
  renderDriveHud();
});

// A keyup can be lost (window manager focus change, OS gesture).  If the set
// still says a direction is held but no key event has arrived for a while,
// treat the input as stuck and release safely.
setInterval(() => {
  const kb = state.keyboard;
  if (!kb.session || !kb.keys.size) return;
  if (performance.now() - kb.lastInput > 5000) {
    keyboardSafetyRelease("key_input_timeout");
    notice("方向键输入超时，已零速并释放驾驶。");
  }
}, 400);

window.addEventListener("blur", () => {
  // Also releases on an input gap at the host, but an explicit release records
  // the cause in the operation log instead of a silent timeout.
  if (state.keyboard.session || state.keyboard.claiming) {
    keyboardSafetyRelease("window_blur");
  }
  if (state.gamepad.session) releaseTeleop("gamepad");
});

document.addEventListener("visibilitychange", () => {
  if (document.hidden && (state.keyboard.session || state.keyboard.claiming)) {
    keyboardSafetyRelease("page_hidden");
  }
});

window.addEventListener("pagehide", () => {
  if (state.keyboard.session) keyboardSafetyRelease("page_hide");
});

window.addEventListener("offline", () => {
  if (state.keyboard.session) keyboardSafetyRelease("network_offline");
});

// -------------------------------------------------------- map navigation ----
// MOBA-style point navigation.  The browser only asks the host for a preview
// and later confirms that exact preview; Nav2 ComputePathToPose produces the
// path, the operator service validates it, and execution still passes the
// Motion Arbiter.  There is no browser-side planner and no direct /cmd_vel.
const NAV_PHASE_TEXT = {
  IDLE: "—", PREVIEW: "路线预览", NAVIGATING: "地图导航中",
  CANCELING: "正在取消", DONE: "已到达", FAILED: "导航失败",
};
const NAV_ACTIVE = new Set(["NAVIGATING", "CANCELING"]);

function formatDuration(seconds) {
  if (!Number.isFinite(seconds)) return "—";
  const total = Math.max(0, Math.round(seconds));
  return total >= 60 ? `${Math.floor(total / 60)} 分 ${total % 60} 秒` : `${total} 秒`;
}

function navTargetText(target) {
  if (!target) return "地图目标";
  const x = Number(target.x_mm ?? (target.x * 1000));
  const y = Number(target.y_mm ?? (target.y * 1000));
  return Number.isFinite(x) && Number.isFinite(y)
    ? `地图目标 (${(x / 1000).toFixed(2)}, ${(y / 1000).toFixed(2)}) m`
    : "地图目标";
}

// A fast local sanity check only: the target cell and a small surround must be
// known free space.  It keeps an obvious wall/rack click from reaching Nav2;
// the operator service and Nav2 costmap remain the authoritative checks.
function validateNavPoint(point) {
  if (!point || !Number.isFinite(point.x_mm) || !Number.isFinite(point.y_mm)) {
    return "地图坐标无效。";
  }
  if (currentMode() !== "TELEOP") {
    return "地图点选导航只在“人工驾驶”页面可用。";
  }
  const status = state.status;
  if (!state.online || !status) return "工作台未连接，暂不能设置导航目标。";
  if (status.system?.stop_latched) return "安全停止已锁存。";
  if (status.mode?.switch?.busy) return "模式切换进行中，请稍候。";
  if (state.navBusy) return "上一个地图操作仍在处理，请稍候。";
  const map = state.context?.map;
  if (!map?.width || !map?.height) return "地图尚未就绪。";
  const statusDigest = status.map?.digest || status.map?.version;
  const contextDigest = map.mapDigest || map.map_digest;
  if (statusDigest && contextDigest && String(statusDigest) !== String(contextDigest)) {
    return "地图已更新，请刷新工作台后重新选点。";
  }
  if (!status.system?.ros) return "机器人状态或定位数据已过期。";
  if (!status.system?.nav2) return "Nav2 / Motion Arbiter 尚未就绪。";
  if (!status.robot?.pose) return "尚未获得机器人定位，不能设置导航目标。";
  const mapped = view.worldToMap(point);
  const col = Math.floor(mapped.x);
  const row = Math.floor(mapped.y);
  if (col < 0 || col >= map.width || row < 0 || row >= map.height) {
    return "目标在地图范围之外。";
  }
  const occupancy = map.occupancy;
  const value = Number(occupancy[row * map.width + col] ?? -1);
  if (value < 0) return "目标位于未知区域，请选择已建图的空地。";
  if (value >= 65) return "目标位于障碍物或货架上，请选择空地。";
  const radius = Math.max(2, Math.ceil(100 / map.resolutionMm));
  for (let dy = -radius; dy <= radius; dy += 1) {
    for (let dx = -radius; dx <= radius; dx += 1) {
      const c = col + dx;
      const r = row + dy;
      if (c < 0 || c >= map.width || r < 0 || r >= map.height) {
        return "目标离地图边界太近，请往内选一点。";
      }
      const around = Number(occupancy[r * map.width + c] ?? -1);
      if (around < 0) return "目标周围包含未知区域，请选择更空旷的位置。";
      if (around >= 65) return "目标离障碍物太近，请选择更空旷的位置。";
    }
  }
  return null;
}

async function requestNavPreview(point) {
  const problem = validateNavPoint(point);
  if (problem) {
    state.navError = problem;
    notice(problem);
    renderNavDock();
    return;
  }
  state.navBusy = true;
  state.navError = "";
  state.navPending = null;
  if (state.keyboard.session || state.keyboard.claiming) {
    // A map preview takes the wheel intentionally.  The host releases the
    // lease as part of the preview too; doing it here stops stray frames now.
    keyboardSafetyRelease("map_preview");
  }
  renderNavDock();
  try {
    const answer = await apiPost("/api/w2/nav", {
      op: "preview", x: point.x_mm / 1000, y: point.y_mm / 1000,
    });
    if (!answer.ok) throw new Error(answer.error || "路线计算失败。");
    const real = answer.plan?.planner === "nav2_compute_path_to_pose";
    notice(`已计算路线：${Number(answer.plan?.length_m ?? 0).toFixed(2)} m。`
      + (real ? "橙色路径是 Nav2 真实规划结果，点击“确认前往”后才会行驶。"
        : "这是前端 MOCK 预览，不是 Nav2 结果，不会产生运动。"));
  } catch (error) {
    state.navError = error.message;
    notice(`地图导航：${error.message}`);
  } finally {
    state.navBusy = false;
    void poll();
  }
}

function mapRightClick(point) {
  const nav = state.status?.manual_nav || {};
  const active = NAV_ACTIVE.has(nav.phase);
  const problem = validateNavPoint(point);
  if (problem) {
    state.navError = problem;
    notice(problem);
    renderNavDock();
    return;
  }
  if (active) {
    // Keep the current Nav2 goal running and mark the new one locally.  The
    // replacement is a second, explicit step: cancel the old goal, confirm it
    // is resting, then compute a real new Nav2 path.
    state.navPending = { x_mm: point.x_mm, y_mm: point.y_mm };
    state.navError = "";
    notice("已选择新目标：点击“替换并预览”会先取消当前导航并确认停稳，再计算新路线。");
    renderAll();
    return;
  }
  if (state.navBusy) return;
  void requestNavPreview(point);
}

async function confirmNav() {
  const nav = state.status?.manual_nav || {};
  const plan = nav.plan;
  if (nav.phase !== "PREVIEW" || !plan) {
    notice("没有待确认的地图路线，请先右键选择目标。");
    return;
  }
  if (state.navBusy) return;
  state.navBusy = true;
  state.navError = "";
  renderNavDock();
  try {
    const answer = await apiPost("/api/w2/nav", {
      op: "confirm",
      plan_id: plan.plan_id,
      plan_hash: plan.plan_hash,
      map_version: plan.map_version,
      revision: plan.revision,
    });
    if (!answer.ok) throw new Error(answer.error || "确认失败。");
    notice(plan.planner === "nav2_compute_path_to_pose"
      ? "已确认：Nav2 经 Motion Arbiter 开始前往目标。"
      : "MOCK 已确认：只改变页面状态，不会产生运动。");
  } catch (error) {
    state.navError = error.message;
    notice(`地图导航：${error.message}`);
  } finally {
    state.navBusy = false;
    void poll();
  }
}

async function cancelNav(reason = "operator") {
  const nav = state.status?.manual_nav || {};
  if (!nav.phase || nav.phase === "IDLE") {
    state.navPending = null;
    state.navError = "";
    renderAll();
    return;
  }
  if (state.navBusy) return;
  state.navBusy = true;
  state.navPending = null;
  state.navError = "";
  renderNavDock();
  try {
    const answer = await apiPost("/api/w2/nav", { op: "cancel", reason });
    if (!answer.ok) throw new Error(answer.error || "取消请求失败。");
    notice(answer.canceling ? "正在取消地图导航并确认物理停稳…" : "已清除地图导航。");
  } catch (error) {
    state.navError = error.message;
    notice(`地图导航：${error.message}`);
  } finally {
    state.navBusy = false;
    void poll();
  }
}

async function replaceNav() {
  if (!state.navPending) return;
  if (state.navBusy) return;
  const point = state.navPending;
  const problem = validateNavPoint(point);
  if (problem) {
    state.navPending = null;
    state.navError = problem;
    notice(problem);
    renderAll();
    return;
  }
  state.navBusy = true;
  state.navError = "";
  renderNavDock();
  try {
    const answer = await apiPost("/api/w2/nav", {
      op: "replace", x: point.x_mm / 1000, y: point.y_mm / 1000,
    });
    if (!answer.ok) throw new Error(answer.error || "替换目标失败。");
    state.navPending = null;
    const real = answer.plan?.planner === "nav2_compute_path_to_pose";
    notice(real
      ? (answer.replaced
        ? "旧导航已取消并确认停稳；Nav2 已计算新路线，确认后前往。"
        : "Nav2 已计算新路线，确认后前往。")
      : (answer.replaced
        ? "MOCK：旧预览已清除，新的前端预览只是页面状态。"
        : "MOCK：已生成前端预览，不会产生运动。"));
  } catch (error) {
    state.navPending = null;
    state.navError = error.message;
    notice(`地图导航：${error.message}`);
  } finally {
    state.navBusy = false;
    void poll();
  }
}

function closeNavDock() {
  const nav = state.status?.manual_nav || {};
  if (state.navPending) {
    state.navPending = null;
    notice(NAV_ACTIVE.has(nav.phase) ? "已清除待替换目标，当前导航继续。"
      : "已清除待替换目标。");
    renderAll();
    return;
  }
  if (!nav.phase || nav.phase === "IDLE") {
    state.navError = "";
    renderAll();
    return;
  }
  void cancelNav("close");
}

function handleEscape(event) {
  if (modalOpen()) return;                    // native <dialog> closes itself
  const nav = state.status?.manual_nav || {};
  if (state.navPending) {
    event.preventDefault();
    state.navPending = null;
    notice(NAV_ACTIVE.has(nav.phase) ? "已清除待替换目标，当前导航继续。"
      : "已清除待替换目标。");
    renderAll();
    return;
  }
  if (nav.phase && nav.phase !== "IDLE") {
    event.preventDefault();
    void cancelNav("escape");
    return;
  }
  if (state.keyboard.session || state.keyboard.claiming) {
    event.preventDefault();
    keyboardSafetyRelease("escape");
    notice("已结束键盘驾驶。");
    return;
  }
  if (state.navError) {
    event.preventDefault();
    state.navError = "";
    renderAll();
    return;
  }
  if ($("camera-expand")?.dataset.expanded === "true") {
    event.preventDefault();
    setCameraExpanded(false);
  }
}

function renderNavDock() {
  const dock = $("nav-dock");
  if (!dock) return;
  const nav = state.status?.manual_nav || {};
  const phase = nav.phase || "IDLE";
  const plan = nav.plan;
  const hasPending = Boolean(state.navPending) && NAV_ACTIVE.has(phase);
  if (phase === "IDLE" && !hasPending && !state.navError) {
    dock.hidden = true;
    $("map-stage")?.classList.remove("has-nav-dock");
    return;
  }
  dock.hidden = false;
  $("map-stage")?.classList.add("has-nav-dock");
  const phaseEl = $("nav-phase");
  phaseEl.textContent = state.navBusy ? "处理中…" : (NAV_PHASE_TEXT[phase] || phase);
  phaseEl.dataset.phase = phase;
  if (hasPending) {
    $("nav-title").textContent = phase === "CANCELING"
      ? "正在停稳旧导航 · 已选新目标" : "当前导航中 · 已选新目标";
  } else if (phase === "PREVIEW") {
    $("nav-title").textContent = navTargetText(plan?.goal_pose || nav.target);
  } else if (phase === "NAVIGATING") {
    $("nav-title").textContent = navTargetText(plan?.goal_pose || nav.target);
  } else if (phase === "CANCELING") {
    $("nav-title").textContent = "正在取消当前导航";
  } else if (phase === "DONE") {
    $("nav-title").textContent = "已到达目标并确认停稳";
  } else if (phase === "FAILED") {
    $("nav-title").textContent = "地图导航未完成";
  } else {
    $("nav-title").textContent = "地图导航";
  }
  $("nav-length").textContent = Number.isFinite(plan?.length_m)
    ? `${Number(plan.length_m).toFixed(2)} m` : "—";
  $("nav-eta").textContent = formatDuration(plan?.eta_s);
  $("nav-planner").textContent = plan
    ? (plan.planner === "nav2_compute_path_to_pose" ? "ComputePathToPose"
      : (plan.planner || "未知"))
    : "—";

  let note = "";
  let error = false;
  if (state.navError) { note = state.navError; error = true; }
  else if (hasPending) {
    note = `待替换目标 ${navTargetText(state.navPending)}。替换会先取消当前导航并确认停稳，再计算新路线。`;
  } else if (phase === "PREVIEW") {
    note = plan?.planner === "nav2_compute_path_to_pose"
      ? "橙色路径是 Nav2 ComputePathToPose 的真实输出；确认前机器人不会移动。"
      : "前端 MOCK 预览（不是 Nav2 结果）；确认只改变页面状态，不会移动机器人。";
  } else if (phase === "NAVIGATING") {
    note = `剩余直线 ${Number(nav.remaining_m ?? 0).toFixed(2)} m（显示值，非沿路径剩余）。`
      + "行驶中不可人工驾驶；Esc 取消。";
  } else if (phase === "CANCELING") {
    note = nav.notice || "正在取消导航并等待物理停稳，请稍候。";
  } else if (phase === "FAILED") {
    note = nav.error || nav.notice || "导航未完成，请清除后重新选点。";
    error = true;
  } else if (phase === "DONE") {
    note = nav.notice || "已到达并停稳；可清除该目标。";
  } else if (nav.error) {
    note = nav.error;
    error = true;
  }
  const noteEl = $("nav-note");
  noteEl.hidden = !note;
  noteEl.textContent = note;
  noteEl.classList.toggle("is-error", error);

  $("nav-progress").hidden = true;
  const busy = state.navBusy;
  const confirm = $("nav-confirm");
  confirm.hidden = phase !== "PREVIEW" || hasPending;
  confirm.disabled = busy;
  const replace = $("nav-replace");
  replace.hidden = !hasPending;
  replace.disabled = busy;
  const cancel = $("nav-cancel");
  cancel.hidden = !["PREVIEW", "NAVIGATING", "CANCELING"].includes(phase);
  cancel.disabled = busy || (phase === "CANCELING" && !nav.replacing);
  cancel.textContent = phase === "PREVIEW" ? "放弃路线" : "取消导航";
  const clear = $("nav-clear");
  clear.hidden = !["DONE", "FAILED"].includes(phase);
  clear.disabled = busy;
  $("nav-close").disabled = busy;
}

function setCameraExpanded(expanded) { cameraPip?.setExpanded(expanded); }

// ------------------------------------------------------------- gamepad ----
function pollGamepad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const pad = [...pads].find((item) => item && item.connected);
  if (!pad) {
    if (state.gamepad.session) releaseTeleop("gamepad");
    return;
  }
  const buttons = new Set();
  const map = { 0: "A", 1: "B", 4: "LB", 5: "RB", 6: "LT" };
  for (const [index, name] of Object.entries(map)) {
    if (pad.buttons[Number(index)]?.pressed) buttons.add(name);
  }
  if (buttons.has("B") && state.gamepad.session) {
    releaseTeleop("gamepad");
    return;
  }
  if (buttons.has("A") && !state.gamepad.session && currentMode() === "TELEOP") {
    claimTeleop("browser_gamepad");
  }
  const deadman = buttons.has("LB");
  const low = buttons.has("LT");
  const forward = -(pad.axes[1] || 0);
  const left = -(pad.axes[0] || 0);
  state.gamepad.deadman = deadman;
  state.gamepad.gear = low ? "LOW" : buttons.has("RB") ? "HIGH" : "MEDIUM";
  if (state.gamepad.session) {
    // Same one-in-flight rule as the keyboard: the arbiter rejects an
    // out-of-order seq frame and would drop the lease.
    const session = state.gamepad.session;
    gamepadQueue = gamepadQueue.then(async () => {
      if (state.gamepad.session !== session) return;
      try {
        const answer = await apiPost("/api/w2/teleop", {
          op: "gamepad", session,
          forward, left, buttons: [...buttons], low, connected: true,
          focused: document.hasFocus(),
        });
        if (!answer.ok) {
          state.gamepad.session = null;
          stopGamepadLoop();
        }
      } catch (error) {
        // A network gap is left to the host watchdog; the poll shows 连接中断.
      }
    });
  }
}

let gamepadQueue = Promise.resolve();

function startGamepadLoop() {
  if (state.gamepad.raf) return;
  const loop = () => {
    pollGamepad();
    if (state.gamepad.session) state.gamepad.raf = requestAnimationFrame(loop);
    else state.gamepad.raf = null;
  };
  state.gamepad.raf = requestAnimationFrame(loop);
}

function stopGamepadLoop() {
  if (state.gamepad.raf) cancelAnimationFrame(state.gamepad.raf);
  state.gamepad.raf = null;
}

window.addEventListener("gamepadconnected", () => { if (state.status) renderAll(); });

// -------------------------------------------------------------- bindings ---
function bind() {
  for (const tab of document.querySelectorAll(".mode-tab")) {
    tab.addEventListener("click", () => {
      const target = tab.dataset.mode;
      if (target !== currentMode()) openSwitchDialog(target);
    });
  }
  $("switch-confirm").addEventListener("click", () => {
    $("switch-dialog").close();
    // Do not carry a drive lease across a mode change; the coordinator also
    // waits for a restful robot, but releasing here records the operator cause.
    if (state.keyboard.session || state.keyboard.claiming) {
      keyboardSafetyRelease("mode_switch");
    }
    if (state.switchPending) requestSwitch(state.switchPending);
    state.switchPending = null;
  });
  $("stop-button").addEventListener("click", () => {
    keyboardSafetyRelease("stop_dialog");
    $("stop-dialog").showModal();
  });
  $("stop-confirm").addEventListener("click", () => {
    $("stop-dialog").close();
    state.navPending = null;
    if (state.keyboard.session || state.keyboard.claiming) {
      keyboardSafetyRelease("stop_requested");
    }
    gamepadModule?.stop();
    doStop();
  });
  $("patrol-preview").addEventListener("click", () => void previewTask("PATROL"));
  $("patrol-start").addEventListener("click", () => void startTask("PATROL"));
  $("patrol-pause").addEventListener("click", () => patrolAction("pause"));
  $("patrol-resume").addEventListener("click", () => patrolAction("resume"));
  $("teleop-release").addEventListener("click", () => {
    endKeyboard("operator_release");
    void gamepadModule?.release("operator");
  });
  for (const tab of document.querySelectorAll(".rail-tab")) {
    tab.addEventListener("click", () => {
      state.railPage = tab.dataset.page;
      state.railManual = true;
      applyRailPage();
    });
  }
  $("nav-confirm").addEventListener("click", () => { void confirmNav(); });
  $("nav-replace").addEventListener("click", () => { void replaceNav(); });
  $("nav-cancel").addEventListener("click", () => { void cancelNav("button"); });
  $("nav-clear").addEventListener("click", () => { void cancelNav("clear"); });
  $("nav-close").addEventListener("click", closeNavDock);
  // PiP owns its controls, preventing duplicate expand/restore handlers.
  $("ai-add-station").addEventListener("click", () => {
    for (const station of state.context?.stations || []) addAiGoal({ kind: "station", id: station.id });
  });
  $("ai-clear").addEventListener("click", () => {
    state.aiGoals = [];
    state.aiSource = null;
    editTask("AI");
    renderAll();
  });
  $("ai-home").addEventListener("click", () => {
    state.aiReturnHome = !state.aiReturnHome;
    editTask("AI");
    $("ai-home").dataset.active = String(state.aiReturnHome);
    renderAll();
  });
  $("ai-preview").addEventListener("click", () => void previewTask("AI"));
  $("ai-start").addEventListener("click", () => void startTask("AI"));
  $("ai-cancel").addEventListener("click", async () => {
    try { await apiPost("/api/w2/ai", {op: "cancel"}); await poll(); }
    catch (error) { notice(`取消请求失败：${error.message}`); }
  });
  $("region-example").addEventListener("click", () => {
    if (!state.context) return;
    view.setRegion(state.context.example_polygon, { drawing: false });
    // The AI panel's region compiler owns the actual task geometry; mirror the
    // example into it so "生成区域任务" works right after loading it.
    aiRegion?.setRegion(state.context.example_polygon, { kind: "POLYGON" });
    renderRegion();
  });
  // Region drawing now feeds the AI panel's rectangle/polygon compiler; the
  // legacy visual polygon stays in MapView for the C4 map layers.
  $("region-draw").addEventListener("click", () => {
    const active = $("region-draw").dataset.active !== "true";
    $("region-draw").dataset.active = String(active);
    aiRegion?.setMode(active ? "polygon" : "idle");
    if (active) notice("在地图上逐点点击圈定区域，双击或回车闭合，再在 AI 面板点击“生成区域任务”。");
  });
  $("region-clear").addEventListener("click", () => {
    view.setRegion([], { drawing: false });
    aiRegion?.clear();
    aiPanel?.setRegion(aiRegion?.snapshot() || null);
    $("region-draw").dataset.active = "false";
    renderRegion();
  });
}

// ----------------------------------------------------------------- boot ---
async function boot() {
  state.bootAt = performance.now();
  setupWorkbench();
  setupSprint();
  cameraPip = mountCameraPip({
    card: document.querySelector(".camera-pip"),
    stage: $("map-stage"),
    onManipulation(active, reason) {
      state.manipulatingCamera = active;
      if (active) keyboardSafetyRelease(reason);
    },
  });
  aiRegion = new RegionSelection({
    svg: $("map-overlay"),
    context: () => state.context,
  });
  aiPanel = new AITaskPanel({
    host: $("ai-task-host"),
    region: aiRegion,
    context: () => state.context,
    runId: () => state.runId,
    getReturnHome: () => state.aiReturnHome,
    draftVersion: () => state.drafts.AI.revision,
    canEdit: () => currentMode() === "AI" && !state.status?.mode?.switch?.busy
      && !state.status?.system?.stop_latched && !state.stopSent
      && !["RUNNING", "CANCELING"].includes(state.status?.ai?.phase),
    api: {
      // The panel's ok:false responses arrive as HTTP 409 from the core
      // adapter; return the structured body instead of hiding it behind the
      // generic apiPost error.
      async post(payload) {
        try {
          return await apiPost("/api/w2/ai", payload);
        } catch (error) {
          if (error.payload) return error.payload;
          throw error;
        }
      },
    },
    onDraft(plan) {
      if (["RUNNING", "CANCELING"].includes(state.status?.ai?.phase)) {
        notice("当前任务仍在运行，请取消或等待结束后生成新草稿。"); return;
      }
      state.aiGoals = (plan.goals || []).map((goal) => ({ ...goal }));
      state.aiReturnHome = Boolean(plan.return_home);
      state.aiSource = plan.source || "RULES";
      editTask("AI");
      $("ai-home").dataset.active = String(state.aiReturnHome);
      renderAll();
    },
  });
  bind();
  wireMapToolbar();
  wireDiagnostics();
  await loadContext();
  if (archiveReadOnly()) {
    await poll();
    const refresh = async () => {
      await poll();
      setTimeout(refresh, 700);
    };
    setTimeout(refresh, 700);
    return;
  }
  // MapView.setContext() replaces the overlay children, which would leave the
  // region layer detached; re-attach it after the map is drawn so a drawn
  // rectangle/polygon is visible on the live map.
  if (aiRegion.layer && !aiRegion.layer.isConnected) {
    $("map-overlay").append(aiRegion.layer);
  }
  aiRegion.refreshContext();
  telemetryClient = new TelemetryClient({
    onLayer(name, entry) {
      state.telemetry[name] = entry;
      if (name === "latest") {
        if (entry.state === "LIVE" && entry.data?.pose) accumulateTrail(entry.data.pose);
        if (entry.state === "LIVE" && entry.data?.map_mode && !state.telemetry.map) {
          applyMapMode(entry.data.map_mode, entry.data.map_publisher);
        }
        view.updateLayer("latest", entry);
        renderLiveCard();
        renderFreshStrip();
      } else if (name === "map") {
        if (entry.state === "STATIC" || entry.state === "LIVE") {
          applyMapMode(entry.data.mode, entry.data.publishers || []);
        } else {
          applyMapMode("UNKNOWN", []);
        }
        view.updateLayer("map", entry);
        if (!["STATIC", "LIVE"].includes(entry.state)) {
          view.slamChanged = null;
          view.slamCount = 0;
          view.renderMapSlam();
        }
        renderLiveCard();
      } else {
        view.updateLayer(name, entry);
        if (["scan", "plan", "mppi", "obstacle", "candidates",
             "costmapLocal", "costmapGlobal"].includes(name)) {
          renderFreshStrip();
          renderLiveCard();
        }
        if (name === "diagnostics" && $("diagnostics").dataset.open === "true") {
          renderDiagnostics(entry);
        }
      }
    },
    onOverall(overall) {
      state.telemetryOverall = overall;
      renderLiveCard();
      renderFreshStrip();
    },
    onRunChange(runId, previous) {
      state.telemetry = {};
      state.trail = [];
      state.mapMode = "UNKNOWN";
      state.mapPublishers = null;
      applyMapMode("UNKNOWN", null);
      view.clearTelemetry();
      renderMap();
      if (runId && previous && runId !== previous) notice("已切换到新的运行会话");
    },
  });
  telemetryClient.start();
  setInterval(() => {
    if (document.hidden) return;
    telemetryClient.refreshAges();
    cameraView.refresh();
  }, 500);
  await poll();
  setInterval(poll, 700);
  // No browser or USB gamepad polling in W2.67-17-B.
}

boot().catch((error) => {
  console.error("Workbench initialization failed", error);
  notice(`页面初始化未完成：${error.message}。请刷新后重试。`);
});

if (!archiveReadOnly()) void import('/round-session.js').catch(() => {});
