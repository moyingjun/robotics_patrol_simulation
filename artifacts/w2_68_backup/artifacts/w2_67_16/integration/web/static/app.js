// W2.67-16 driving workbench: WASD arcade driving and MOBA-style map point
// navigation on top of the accepted C6 three-mode page.
// The page only calls /api/w2/* ; every motion effect is decided by the
// backend (Phase A operator, Motion Arbiter, W2.60 MissionEngine).  The
// browser never publishes /cmd_vel and never computes a substitute path:
// the orange route is the nav_msgs/Path returned by Nav2 ComputePathToPose.

import { MapView } from "/static/mapview.js";
import { mountGamepad } from "/static/gamepad.js";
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
const PATROL_TEXT = {
  IDLE: "待命", RUNNING: "运行中", PAUSED: "已暂停", RETURNING_HOME: "返回 HOME",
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
  aiReturnHome: false,
  aiConfirm: null,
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
  cameraTick: 0,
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
  obstacleDemo: null,
  mapMode: "UNKNOWN",
  mapPublishers: null,
};

let gamepadModule = null;
let aiRegion = null;
let aiPanel = null;

// ------------------------------------------------------------------ api ---
async function apiGet(path) {
  const response = await fetch(path, { cache: "no-store" });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
  return payload;
}

async function apiPost(path, body) {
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
function railPageFor(mode) {
  return mode === "TELEOP" ? "drive" : "task";
}

function applyRailPage() {
  const page = state.railPage || railPageFor(currentMode());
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

function renderTop() {
  const status = state.status;
  const online = Boolean(status) && state.online;
  $("connection").dataset.online = String(online);
  $("connection").textContent = online ? "实时连接" : "连接中断，正在重试";
  const source = status?.source || "—";
  const badge = $("evidence-badge");
  badge.textContent = online ? source : "OFFLINE";
  badge.dataset.level = online ? source : "OFFLINE";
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
  if (previousMode && previousMode !== mode && previousMode === "AI") {
    // Contract 6.4: the goal list and return-home flag survive a mode switch,
    // but the old confirmation and preview do not.  Keep the source string so
    // a token-less start is still refused as an AI plan; the operator must
    // acknowledge, confirm and preview again after re-entering AI.
    state.aiConfirm = null;
    state.aiNote = "";
    $("ai-note").hidden = true;
    aiPanel?.requireReconfirm?.();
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
  if (mode === "PATROL") {
    taskState.textContent = PATROL_TEXT[patrol.state] || patrol.state || "待命";
    $("task-label").textContent = patrol.label || `进度 ${(patrol.completed || []).length}/${(patrol.station_order || []).length || 4}`;
  } else if (mode === "TELEOP") {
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
    const ai = status?.ai || {};
    taskState.textContent = ai.phase && ai.phase !== "IDLE" ? `AI：${ai.phase}` : "AI 空闲";
    $("task-label").textContent = (ai.goals || []).length ? `${(ai.goals || []).length} 个目标` : "在地图上选点或选择观察站";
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
  chip.textContent = `${label} ${text}`;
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
  const mapEntry = state.telemetry.map;
  const mapState = mapEntry ? (mapEntry.state === "LIVE" ? "LIVE" : mapEntry.state)
    : "NOT_AVAILABLE";
  strip.append(freshChip("地图", mapState,
    state.mapMode === "SLAM_ONLINE" ? "SLAM" : state.mapMode === "STATIC_MAP" ? "STATIC" : "—"));
}

function renderLiveCard() {
  const overall = state.telemetryOverall || { state: "NOT_AVAILABLE" };
  const badge = $("live-quality");
  if (badge) {
    const text = {
      LIVE: "LIVE 实时", STALE: "STALE 数据过旧",
      DISCONNECTED: "DISCONNECTED 已断开", NOT_AVAILABLE: "NOT_AVAILABLE",
    }[overall.state] || overall.state;
    badge.textContent = text;
    badge.dataset.status = overall.state;
  }
  const source = $("live-source");
  if (source) {
    source.textContent = `只读订阅 · 来源 ${overall.source || "—"}`
      + (overall.runId ? ` · run ${overall.runId}` : "");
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
  $("live-obstacle").textContent = entryObstacle?.active
    ? `${entryObstacle.status} · (${Number(entryObstacle.pose_map?.[0] ?? 0).toFixed(2)}, ${Number(entryObstacle.pose_map?.[1] ?? 0).toFixed(2)})`
    : "未放置（运行时生成）";
  const ages = ["latest", "scan", "plan", "mppi"].map((name) => {
    const age = telemetryClient ? telemetryClient.ageMs(name) : null;
    return `${LAYER_LABELS[name] || name} ${age === null ? "—" : formatAge(age)}`;
  });
  $("live-ages").textContent = ages.join(" · ");
  renderObstacleButtons(entryObstacle);
}

function renderObstacleButtons(entryObstacle = state.telemetry.obstacle?.data) {
  const spawn = $("obstacle-spawn");
  const remove = $("obstacle-remove");
  if (!spawn || !remove) return;
  const live = state.telemetryOverall?.state === "LIVE";
  const active = entryObstacle?.active;
  const spawning = entryObstacle?.status === "SPAWNING";
  spawn.disabled = !live || active || spawning;
  remove.disabled = !live || !active || spawning;
  spawn.title = live ? "沿当前全局路径前方放置 W2.59 pallet stack（运行时 spawn，不改 World）"
    : "遥测未连接，无法演示";
}

function obstaclePoint() {
  // 1.2 m ahead of the robot along the live NavFn path, else along its heading.
  const latest = state.telemetry.latest?.data;
  const pose = latest?.pose;
  if (!pose) return null;
  const points = state.telemetry.plan?.data?.points || [];
  if (points.length >= 2) {
    let best = 0;
    let bestDistance = Infinity;
    points.forEach((row, index) => {
      const distance = Math.hypot(row[0] - pose.x_mm, row[1] - pose.y_mm);
      if (distance < bestDistance) { bestDistance = distance; best = index; }
    });
    let travelled = 0;
    for (let index = best; index < points.length - 1; index += 1) {
      travelled += Math.hypot(points[index + 1][0] - points[index][0],
                              points[index + 1][1] - points[index][1]) / 1000;
      if (travelled >= 1.2) return [points[index + 1][0] / 1000, points[index + 1][1] / 1000];
    }
  }
  const yaw = pose.yaw_urad / 1e6;
  return [pose.x_mm / 1000 + 1.2 * Math.cos(yaw), pose.y_mm / 1000 + 1.2 * Math.sin(yaw)];
}

async function obstacleAction(op) {
  try {
    const body = { op };
    if (op === "spawn") {
      const point = obstaclePoint();
      if (!point) throw new Error("尚无机器人位姿，无法选择放置点");
      body.pose_map = point.map((value) => Math.round(value * 1000) / 1000);
      state.obstacleDemo = {
        requestedAt: Date.now(),
        pose: body.pose_map,
        planSequenceBefore: state.telemetry.plan?.data?.sequence ?? null,
        planLengthBefore: state.telemetry.plan?.data?.length_m ?? null,
      };
    }
    const answer = await apiPost("/api/w2/demo/obstacle", body);
    if (!answer.ok) throw new Error(answer.error);
    notice(op === "spawn"
      ? `已请求运行时放置障碍 @ (${body.pose_map[0].toFixed(2)}, ${body.pose_map[1].toFixed(2)})`
      : "已请求移除动态障碍");
  } catch (error) {
    notice(`障碍演示失败：${error.message}`);
  }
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
  $("obstacle-spawn").addEventListener("click", () => obstacleAction("spawn"));
  $("obstacle-remove").addEventListener("click", () => obstacleAction("remove"));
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
    onMapContextMenu: (point) => { void mapRightClick(point); },
    onStationSelect: (stationId) => {
      if (currentMode() === "AI") {
        addAiGoal({ kind: "station", id: stationId });
      }
    },
    onSlotSelect: (slotId) => {
      // A slot click while planning in mode C asks the robot to go and inspect
      // that slot: the backend maps kind=inspection to the operator's own slot
      // catalog and drives to the station that overlooks it.
      if (currentMode() === "AI" && slotId) addAiGoal({ kind: "inspection", id: slotId });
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

// A plain map click (not on a station/slot and not while drawing) sets an AI
// point.  Registered before MapView's own listener so drawing mode is skipped.
$("map-overlay").addEventListener("click", (event) => {
  if (view.drawMode || currentMode() !== "AI") return;
  if (view.clickBlocked()) return;                 // drag-pan is not a goal click
  if ($("map-overlay").querySelector('[data-c5-layer="region-selection"].is-drawing')) return;
  if (event.target.closest?.("[data-station-id]") || event.target.closest?.("[data-slot-id]")) return;
  if (event.target.closest?.(".vertex-handle")) return;
  const point = view.eventToWorld(event);
  if (point) addAiGoal({ kind: "point", x_mm: point.x_mm, y_mm: point.y_mm });
}, true);

function renderRegion() {
  const points = view.getRegion();
  $("cursor-info").textContent = points.length ? `${points.length} 个顶点` : "";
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
  }
  return context;
}

async function loadContext() {
  try {
    const context = normalizeContext(await apiGet("/api/w2/context"));
    state.context = context;
    view.setContext(context);
    $("map-meta").textContent = `${context.map.width}×${context.map.height} @ ${(context.map.resolutionMm / 1000).toFixed(2)} m · ${String(context.map.mapDigest || context.map.map_digest || "").slice(0, 22)}`;
    $("map-empty").hidden = true;
  } catch (error) {
    $("map-empty").hidden = false;
    $("map-empty").textContent = `地图尚未就绪：${error.message}`;
  }
}

function slotRows() {
  const inventory = state.status?.inventory;
  const byId = new Map((inventory?.slots || []).map((row) => [row.slot_id, row]));
  const catalog = state.context?.slots || [];
  return catalog.map((slot) => {
    const record = byId.get(slot.slot_id) || {};
    const stateName = record.state || "UNKNOWN";
    return {
      slotId: slot.slot_id,
      rackId: slot.rack_id,
      level: slot.level,
      column: slot.column,
      stationId: slot.station_id,
      state: stateName,
      checked: Boolean(record.state),
      observing: false,
      skuName: record.sku_name || slot.sku_name,
      displayOffsetYmm: slot.display_offset_y_mm,
      pose: slot.pose,
      anomalyTypes: (inventory?.anomalies || [])
        .filter((row) => row.slot_id === slot.slot_id).map((row) => row.type),
    };
  });
}

function renderMap() {
  if (!state.context) return;
  const slots = slotRows();
  const stations = (state.status?.patrol?.stations || {});
  const currentModeName = currentMode();
  const robot = state.status?.robot;
  const plan = robot?.plan;
  const route = plan && plan.length >= 2 ? {
    legs: [{ leg_id: "plan", index: 1, from: "ROBOT", to: "GOAL", role: "VISIT", lengthMm: 0,
             points: plan.map((point) => ({ x_mm: Math.round(point[0] * 1000), y_mm: Math.round(point[1] * 1000) })),
             navStatus: "SUCCEEDED" }],
  } : null;
  const stationRows = (state.context.stations || []).map((station) => {
    const name = station.internal_id;
    return {
      id: station.id,
      state: stations[name] === "DONE" || stations[name] === "SKIPPED_DONE" ? "DONE"
        : stations[name] === "NAVIGATING" ? "NAVIGATING"
        : stations[name] === "OBSERVING" ? "OBSERVING"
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
      currentStation: null,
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
  const running = patrol.state === "RUNNING" || patrol.state === "PAUSED";
  const homePaused = Boolean(patrol.home_paused);
  $("patrol-start").disabled = currentMode() !== "PATROL" || running || homePaused;
  $("patrol-pause").disabled = currentMode() !== "PATROL" || !running || patrol.pause_requested;
  $("patrol-resume").disabled = currentMode() !== "PATROL"
    || (!homePaused && (!running || !patrol.pause_requested));
  const note = $("patrol-note");
  if (patrol.error) {
    note.hidden = false;
    note.textContent = `执行器报告：${patrol.error}`;
  } else if (homePaused) {
    note.hidden = false;
    note.textContent = "观察位已全部完成，仅剩 HOME 返航；点击“继续”完成返航。";
  } else if (patrol.pause_requested) {
    note.hidden = false;
    note.textContent = "已暂停：可以切换到其它模式；回来点击“继续”从同一检查点恢复。";
  } else {
    note.hidden = true;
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
    : `手柄档位 ${gpGear}`;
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
function aiConfirmPayload() {
  // After a mode switch the token is gone but the plan source is kept, so the
  // core sees an AI-generated task without a confirmation and refuses it
  // instead of treating the goals as a legacy manual selection.
  if (state.aiConfirm) return state.aiConfirm;
  return state.aiSource ? { source: state.aiSource } : {};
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
    return meta ? `货位 ${goal.id}（${meta.level} 层）` : `货位 ${goal.id}`;
  }
  return `点位 (${(goal.x_mm / 1000).toFixed(2)}, ${(goal.y_mm / 1000).toFixed(2)})`;
}

function addAiGoal(goal) {
  const key = goalKey(goal);
  if (state.aiGoals.some((row) => goalKey(row) === key)) return;
  state.aiGoals.push(goal);
  state.aiNote = "";          // a preview of the old list no longer applies
  // Editing the confirmed list invalidates the AI panel's confirm_token.
  state.aiConfirm = null;
  renderAi();
}

function renderAi() {
  const ai = state.status?.ai || {};
  setBadge($("ai-badge"), ai.phase && ai.phase !== "IDLE" ? ai.phase : "空闲", ai.phase || "IDLE");
  const list = $("ai-goals");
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
      state.aiConfirm = null;
      renderAi();
    };
    row.append(remove);
    list.append(row);
  });
  if (!state.aiGoals.length) {
    const empty = document.createElement("p");
    empty.className = "empty-note";
    empty.textContent = "尚未选择目标：点击地图设置点位、点击观察站或货位标记。";
    list.append(empty);
  }
  const busy = ai.phase === "RUNNING" || ai.phase === "CANCELING";
  $("ai-preview").disabled = currentMode() !== "AI" || busy || !state.aiGoals.length;
  $("ai-start").disabled = currentMode() !== "AI" || busy || !state.aiGoals.length;
  $("ai-add-station").disabled = currentMode() !== "AI" || busy;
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
  if (ai.error) {
    note.hidden = false;
    note.textContent = `AI 任务：${ai.error}`;
    state.aiNote = "";
  } else if (ai.phase === "COMPLETED") {
    note.hidden = false;
    note.textContent = "AI 任务全部完成。";
    state.aiNote = "";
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
  const inventory = state.status?.inventory || {};
  const counts = inventory.counts || {};
  const chips = $("inventory-counts");
  chips.replaceChildren();
  for (const [key, label] of [["OCCUPIED", "占用"], ["EMPTY", "空置"], ["UNKNOWN", "未判定"]]) {
    const chip = document.createElement("span");
    chip.className = "count-chip";
    chip.dataset.state = key;
    chip.textContent = `${label} ${counts[key] ?? "—"}`;
    chips.append(chip);
  }
  const racks = $("inventory-racks");
  racks.replaceChildren();
  const rows = slotRows();
  const groups = new Map();
  for (const row of rows) {
    if (!groups.has(row.rackId)) groups.set(row.rackId, []);
    groups.get(row.rackId).push(row);
  }
  if (!groups.size) {
    racks.innerHTML = `<p class="empty-note">巡检尚未产生货位结论。</p>`;
    return;
  }
  for (const [rackId, slots] of [...groups.entries()].sort()) {
    const card = document.createElement("div");
    card.className = "rack-group";
    const heading = document.createElement("div");
    heading.className = "rack-heading";
    heading.innerHTML = `<h3>${esc(rackId)} 货架</h3>`;
    // Rack-level task: queue every slot of this rack as one ordered inspection
    // task in mode C.  The backend plans each slot's station in turn through
    // the operator, so nothing moves without preview + confirm.
    const button = document.createElement("button");
    button.type = "button";
    button.className = "btn-small";
    button.textContent = "巡检此货架";
    button.onclick = () => {
      if (currentMode() !== "AI") {
        notice("请先切换到 AI 自主任务模式，再选择货架巡检。");
        return;
      }
      for (const slot of [...slots].sort((a, b) => a.slotId.localeCompare(b.slotId))) {
        addAiGoal({ kind: "inspection", id: slot.slotId });
      }
      notice(`${rackId} 货架的 ${slots.length} 个货位已加入目标；请先预览，再确认执行。`);
    };
    heading.append(button);
    card.append(heading);
    const grid = document.createElement("div");
    grid.className = "slot-grid";
    for (const slot of slots.sort((a, b) => a.slotId.localeCompare(b.slotId))) {
      const cell = document.createElement("div");
      cell.className = `slot-cell is-${slot.state.toLowerCase()}${slot.checked ? "" : " is-unchecked"}`;
      cell.innerHTML = `<b>${esc(slot.level)}·${esc(slot.column)}</b><span>${esc(slot.skuName || "—")}</span><em>${STATE_TEXT[slot.state] || slot.state}</em>`;
      grid.append(cell);
    }
    card.append(grid);
    racks.append(card);
  }
  const anomalies = [];
  for (const [type, count] of Object.entries(inventory.anomaly_counts || {})) {
    anomalies.push(`${type} ×${count}`);
  }
  $("anomaly-box").textContent = anomalies.length ? anomalies.join(" · ") : "暂无异常记录。";
}

// --------------------------------------------------------------- camera ---
function renderCamera() {
  const camera = state.status?.camera || {};
  const img = $("camera-image");
  $("camera-stamp").textContent = camera.ok ? `帧龄 ${camera.age_s}s` : "无新帧";
  if (camera.ok) {
    img.hidden = false;
    $("camera-empty").hidden = true;
    const now = performance.now();
    if (now - (state.cameraTick || 0) > 240) {
      state.cameraTick = now;
      img.src = `/api/w2/camera?t=${Math.floor(now)}`;
    }
  } else if (!img.naturalWidth) {
    // A transient camera read error must not blank a frame that is already
    // on screen; only show the placeholder when nothing good ever loaded.
    img.hidden = true;
    $("camera-empty").hidden = false;
  } else {
    img.hidden = false;
    $("camera-empty").hidden = true;
  }
  // A transient camera read error (the snapshot file is rewritten at ~1 Hz)
  // must not blank the last good frame; keep it and only show the placeholder
  // when nothing has ever loaded.
  img.onload = () => { img.hidden = false; $("camera-empty").hidden = true; };
  img.onerror = () => {
    if (!img.naturalWidth) { img.hidden = true; $("camera-empty").hidden = false; }
  };
}

// ------------------------------------------------------------------ log ---
function renderLog() {
  const list = $("log-list");
  list.replaceChildren();
  for (const row of (state.status?.log || []).slice(-18).reverse()) {
    const li = document.createElement("li");
    li.innerHTML = `<time>${new Date().toLocaleTimeString("zh-CN", { hour12: false })}</time><span>${esc(row.text || row.event)}</span>`;
    list.append(li);
  }
}

function renderAll() {
  renderTop();
  renderStatusStrip();
  renderMap();
  renderPatrol();
  renderTeleop();
  renderDriveHud();
  renderNavDock();
  renderAi();
  renderInventory();
  renderCamera();
  renderLog();
  renderLiveCard();
  renderFreshStrip();
}

// ------------------------------------------------------------- polling ---
async function poll() {
  try {
    const status = await apiGet("/api/w2/status");
    const previousRun = state.statusRunId;
    state.statusRunId = status.run_id;
    if (previousRun && previousRun !== status.run_id) {
      // A new run must never inherit the previous run's trail, demo marker,
      // keyboard lease or pending map target.
      state.trail = [];
      state.obstacleDemo = null;
      state.navPending = null;
      state.navError = "";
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
    state.status = status;
    state.runId = status.run_id;
    state.online = true;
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
    if (!state.telemetry.latest) accumulateTrail(status?.robot?.pose);
  } catch (error) {
    state.online = false;
    // A page that cannot see the robot must not keep a drive lease alive.
    if (state.keyboard.session || state.keyboard.claiming) {
      keyboardSafetyRelease("status_unreachable");
    }
    gamepadModule?.updateStatus(null);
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
  state.switchPending = target;
  $("switch-summary").textContent =
    `将从 ${MODE_LABEL[currentMode()]} 切换到 ${MODE_LABEL[target]}：先回收旧模式控制权，` +
    "确认物理停稳后再授予新权限。切换不会自动启动新任务。";
  $("switch-dialog").showModal();
}

// ---------------------------------------------------------------- actions --
async function doStop() {
  try {
    await apiPost("/api/w2/stop", {});
    state.stopSent = true;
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
  if (state.status.system?.stop_latched) return "安全停止已锁存，不能驾驶。";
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
  if (typingTarget(event.target) || modalOpen()) return;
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

function setCameraExpanded(expanded) {
  const card = document.querySelector(".camera-pip");
  if (!card) return;
  card.classList.toggle("is-expanded", expanded);
  const button = $("camera-expand");
  if (!button) return;
  button.dataset.expanded = String(expanded);
  button.setAttribute("aria-pressed", String(expanded));
  button.textContent = expanded ? "还原" : "放大";
}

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
  $("stop-button").addEventListener("click", () => $("stop-dialog").showModal());
  $("stop-confirm").addEventListener("click", () => {
    $("stop-dialog").close();
    state.navPending = null;
    if (state.keyboard.session || state.keyboard.claiming) {
      keyboardSafetyRelease("stop_requested");
    }
    gamepadModule?.stop();
    doStop();
  });
  $("patrol-start").addEventListener("click", () => patrolAction("start"));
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
  $("camera-expand").addEventListener("click", () => {
    setCameraExpanded($("camera-expand").dataset.expanded !== "true");
  });
  $("ai-add-station").addEventListener("click", () => {
    for (const station of state.context?.stations || []) addAiGoal({ kind: "station", id: station.id });
  });
  $("ai-clear").addEventListener("click", () => {
    state.aiGoals = [];
    state.aiConfirm = null;
    state.aiSource = null;
    renderAi();
  });
  $("ai-home").addEventListener("click", () => {
    state.aiReturnHome = !state.aiReturnHome;
    state.aiConfirm = null;
    $("ai-home").dataset.active = String(state.aiReturnHome);
  });
  $("ai-preview").addEventListener("click", async () => {
    try {
      const answer = await apiPost("/api/w2/ai", {
        op: "preview", goals: state.aiGoals, return_home: state.aiReturnHome,
        ...aiConfirmPayload(),
      });
      if (!answer.ok) throw new Error(answer.error);
      state.aiNote =
        `第一段路线已预览：${(answer.plan.length_m ?? 0).toFixed(2)} m · 预计 ${answer.plan.eta_s ?? "—"} s。点击“确认并执行全部”开始。`;
      $("ai-note").hidden = false;
      $("ai-note").textContent = state.aiNote;
    } catch (error) {
      state.aiNote = "";
      $("ai-note").hidden = false;
      $("ai-note").textContent = `预览失败：${error.message}`;
    }
  });
  $("ai-start").addEventListener("click", async () => {
    try {
      const answer = await apiPost("/api/w2/ai", {
        op: "start", goals: state.aiGoals, return_home: state.aiReturnHome,
        ...aiConfirmPayload(),
      });
      if (!answer.ok) throw new Error(answer.error);
      // The preview described the goal list as it was confirmed; once the task
      // runs (or the list is edited) it no longer applies.
      state.aiNote = "";
    } catch (error) {
      $("ai-note").hidden = false;
      $("ai-note").textContent = `启动失败：${error.message}`;
    }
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
  gamepadModule = mountGamepad({
    root: $("gamepad-panel"),
    cameraElement: document.querySelector(".camera-card"),
    onState(value) {
      state.gamepadUi = value;
      renderTeleop();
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
    onConfirm(plan) {
      // Human gate: the panel only calls this after its acknowledgement box
      // is ticked.  Keep the token so the core can reject an edited goal list.
      state.aiGoals = (plan.goals || []).map((goal) => ({ ...goal }));
      state.aiReturnHome = Boolean(plan.return_home);
      state.aiSource = plan.source || null;
      state.aiConfirm = { confirm_token: plan.confirm_token, source: plan.source };
      $("ai-home").dataset.active = String(state.aiReturnHome);
      renderAi();
      notice(`AI 计划已确认 ${state.aiGoals.length} 个目标；请点击“预览第一段”核对路线，`
        + "再点击“确认并执行全部”。");
    },
  });
  bind();
  wireMapToolbar();
  wireDiagnostics();
  await loadContext();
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
        if (entry.data?.map_mode) applyMapMode(entry.data.map_mode, entry.data.map_publisher);
        view.updateLayer("latest", entry);
        renderLiveCard();
        renderFreshStrip();
      } else if (name === "map") {
        if (entry.data?.mode) applyMapMode(entry.data.mode, entry.data.publishers);
        view.updateLayer("map", entry);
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
      state.trail = [];
      state.obstacleDemo = null;
      state.mapMode = "UNKNOWN";
      state.mapPublishers = null;
      applyMapMode("UNKNOWN", null);
      view.clearTelemetry();
      renderMap();
      if (previous) notice(`遥测已绑定新 run：${runId}`);
    },
  });
  telemetryClient.start();
  setInterval(() => {
    if (document.hidden) return;
    renderFreshStrip();
    renderLiveCard();
  }, 500);
  await poll();
  setInterval(poll, 700);
  setInterval(() => {
    if (state.gamepad.session && !state.gamepad.raf) startGamepadLoop();
  }, 500);
}

boot();
