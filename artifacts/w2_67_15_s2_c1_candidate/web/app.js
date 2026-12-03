import { api, normalizeContext, normalizePreview, normalizeStatus, sameBinding } from "./api.js";
import { MapView } from "./mapview.js";

// W2.67-15-S2-C1: this copy is wired to a real read-only Phase A standby stack.
// No write endpoint exists in the adapter; all six task buttons are disabled.
const READ_ONLY = true;
const LIVE_SOURCE_TEXT = "实时运行数据 · LIVE";
const READ_ONLY_TITLE = "W2.67-15-S2-C1 只读联调预检：写操作已禁用（服务端 405）";

const ui = Object.fromEntries(
  [...document.querySelectorAll("[id]")].map((element) => [element.id, element]),
);

const STATUS_TEXT = {
  IDLE: "待命",
  PREVIEWED: "已预览",
  CONFIRMED: "已确认",
  EXECUTING: "执行中",
  ARCHIVED: "已归档",
  FAILED: "失败",
  BLOCKED: "已阻塞",
};
const PHASE_TEXT = {
  IDLE: "等待任务",
  PREVIEWED: "等待确认",
  CONFIRMED: "等待执行",
  NAVIGATING: "前往观察站",
  OBSERVING: "观察中",
  RETURNING_HOME: "返回 HOME",
  PAUSED: "已暂停",
  COMPLETED: "已完成",
  STOPPED: "已安全停止",
  FAILED: "失败",
  BLOCKED: "安全门阻止",
};
const STATION_STATE_TEXT = {
  PENDING: "待执行",
  NAVIGATING: "前往中",
  OBSERVING: "观察中",
  DONE: "已完成",
  PAUSED: "已暂停",
  STOPPED: "已停止",
  CANCELED: "已取消",
};
const NAV_TEXT = {
  SUCCEEDED: "已到达",
  NAVIGATING: "导航中",
  NOT_STARTED: "未开始",
  CANCELED: "已取消",
  UNKNOWN: "未知",
};
const OBS_TEXT = {
  SUCCEEDED: "已完成",
  OBSERVING: "观察中",
  PAUSED: "已暂停",
  NOT_STARTED: "未开始",
  CANCELED: "已取消",
  UNKNOWN: "未知",
};
const SLOT_STATE_TEXT = { OCCUPIED: "占用", EMPTY: "空置", UNKNOWN: "未判定" };
const FINAL_STATUS_TEXT = {
  COMPLETED: "已完成",
  STOPPED: "已安全停止",
  FAILED: "失败",
  BLOCKED: "已阻塞",
  ARCHIVED: "已归档",
  CANCELED: "已取消",
};
const ANOMALY_TEXT = {
  WRONG_LOCATION: "错位",
  OCCUPANCY_MISMATCH: "状态不一致",
  MISSING_ITEM: "缺失",
  OCCLUDED: "遮挡",
  UNKNOWN_REASON: "原因不明",
};
const UNKNOWN_REASON_TEXT = {
  OCCLUDED: "遮挡未判定",
  NOT_DETECTED: "未检出",
  LOW_CONFIDENCE: "可判定帧不足",
};
const PERCEPTION_STATUS_TEXT = {
  OBSERVING: "观察中",
  SUCCEEDED: "已完成",
  COMPLETED: "已完成",
  CANCELED: "已取消",
  NOT_STARTED: "未开始",
};

const state = {
  context: null,
  status: null,
  preview: null,
  previewExpiresAt: 0,
  confirmationId: null,
  online: false,
  busy: false,
  error: null,
  notice: "",
  invalidated: "",
  selectedStation: null,
  selectedSlot: null,
  region: [],
  drawMode: false,
  archiveOpen: false,
};

const mapView = new MapView({
  canvas: ui["map-canvas"],
  svg: ui["map-overlay"],
  tooltip: ui["map-tooltip"],
  handlers: {
    onRegionChange(points, info) {
      state.region = points;
      if (state.preview) {
        invalidatePreview("巡检区域已修改，旧预览已失效，请重新预览。");
      }
      renderRegionInfo();
      if (info?.final) render();
    },
    onStationSelect(id) {
      selectStation(id);
    },
    onSlotSelect(id) {
      selectSlot(id);
    },
    onRegionLimit() {
      state.error = { message: "巡检区域最多支持 32 个顶点。" };
      render();
    },
    onDrawModeChange(drawing) {
      state.drawMode = drawing;
      renderMapTools();
    },
  },
});

function esc(value) {
  return String(value ?? "").replace(/[&<>"']/g, (char) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[char]));
}

function formatMm(mm) {
  if (!Number.isFinite(Number(mm))) return "—";
  return `${(Number(mm) / 1000).toFixed(2)} m`;
}

function formatClock(value) {
  if (!value) return "—";
  const date = new Date(value);
  if (Number.isNaN(date.getTime())) return String(value);
  return date.toLocaleTimeString("zh-CN", { hour12: false });
}

function shortDigest(value) {
  if (!value) return "—";
  const text = String(value);
  const body = text.startsWith("sha256:") ? text.slice(7) : text;
  return body.length > 12 ? `${body.slice(0, 12)}…` : body;
}

function isFixture() {
  return state.context?.evidenceLevel === "OFFLINE_FIXTURE" ||
    state.status?.evidenceLevel === "OFFLINE_FIXTURE" ||
    state.preview?.evidenceLevel === "OFFLINE_FIXTURE";
}

function sourceLabel() {
  if (!state.context) return state.online ? "正在读取" : "正在连接";
  if (isFixture()) return "离线 Mock 夹具";
  if (!state.online) return "实时数据已中断";
  if (state.context.evidenceLevel === "LIVE") return LIVE_SOURCE_TEXT;
  return state.context.evidenceLevel === "UNKNOWN" ? "数据源未标注" : "真实后端";
}

function stationById(id) {
  return state.context?.stations.find((station) => station.id === id) ??
    state.preview?.stations.find((station) => station.id === id) ??
    null;
}

function labelFor(id) {
  if (id === "START" || id === "HOME" || !id) return "HOME";
  return stationById(id)?.label ?? id.replace(/^view:/, "").replace(/^obs_/, "");
}

function nameFor(id) {
  return stationById(id)?.name ?? id;
}

function orderLabels(order) {
  return (order ?? []).map((id) => labelFor(id));
}

function activeStatus() {
  if (state.preview && state.status?.status === "IDLE") return "PREVIEWED";
  return state.status?.status ?? "IDLE";
}

function activePhase() {
  if (state.preview && !state.status?.phase) return "PREVIEWED";
  return state.status?.phase ?? (state.preview ? "PREVIEWED" : "IDLE");
}

function isExecuting() {
  return activeStatus() === "EXECUTING" || ["NAVIGATING", "OBSERVING", "RETURNING_HOME", "PAUSED"].includes(activePhase());
}

function previewExpired() {
  return Boolean(state.preview) && Date.now() >= state.previewExpiresAt;
}

function previewSecondsLeft() {
  if (!state.preview) return 0;
  return Math.max(0, Math.ceil((state.previewExpiresAt - Date.now()) / 1000));
}

function mergedSlots() {
  if (!state.context) return [];
  const actual = new Map((state.status?.inventory?.slots ?? []).map((slot) => [slot.slotId, slot]));
  return state.context.slots.map((catalog) => {
    const observed = actual.get(catalog.slotId);
    if (!observed) {
      return {
        ...catalog,
        state: "UNKNOWN",
        checked: false,
        observing: false,
        anomalyTypes: [],
        unknownReason: null,
        lastObservedAt: null,
        lastSeenSim: null,
      };
    }
    return {
      ...catalog,
      ...observed,
      pose: catalog.pose,
      displayOffsetYmm: catalog.displayOffsetYmm,
      rackId: catalog.rackId,
      level: catalog.level,
      column: catalog.column,
      stationId: catalog.stationId,
      skuId: observed.skuId || catalog.skuId,
      skuName: observed.skuName || catalog.skuName,
      anomalyTypes: observed.anomalyTypes ?? [],
    };
  });
}

function slotCounts() {
  const inventory = state.status?.inventory;
  if (inventory?.counts) return inventory.counts;
  const slots = mergedSlots();
  return {
    CHECKED: slots.filter((slot) => slot.checked).length,
    TOTAL: slots.length,
    OCCUPIED: slots.filter((slot) => slot.checked && slot.state === "OCCUPIED").length,
    EMPTY: slots.filter((slot) => slot.checked && slot.state === "EMPTY").length,
    UNKNOWN: slots.filter((slot) => slot.checked && slot.state === "UNKNOWN").length,
  };
}

function anomalyLabel(type) {
  return ANOMALY_TEXT[String(type)] ?? String(type ?? "异常");
}

function setContext(context) {
  state.context = context;
  state.region = context.examplePolygon.map((point) => ({ ...point }));
  mapView.setContext(context);
  mapView.setRegion(state.region, { drawing: false });
  state.drawMode = false;
}

function invalidatePreview(reason) {
  if (!state.preview) return;
  state.preview = null;
  state.previewExpiresAt = 0;
  state.confirmationId = null;
  state.invalidated = reason;
  render();
}

function selectStation(id) {
  if (!id) return;
  state.selectedStation = id;
  state.selectedSlot = null;
  mapView.setSelection({ stationId: id, slotId: null });
  renderStations();
  renderInventory();
  ui["station-list"].querySelector(`[data-station-id="${CSS.escape(id)}"]`)?.scrollIntoView({ block: "nearest" });
}

function selectSlot(id) {
  if (!id) return;
  const slot = mergedSlots().find((item) => item.slotId === id);
  state.selectedSlot = id;
  state.selectedStation = slot?.stationId ?? null;
  mapView.setSelection({ stationId: state.selectedStation, slotId: id });
  renderInventory();
  renderStations();
  ui["inventory-racks"].querySelector(`[data-slot-id="${CSS.escape(id)}"]`)?.scrollIntoView({ block: "nearest" });
}

function renderConnection() {
  ui.connection.dataset.online = String(state.online);
  ui.connection.textContent = state.online ? "巡检服务已连接" : "连接中断，正在重试";
  ui["evidence-badge"].textContent = sourceLabel();
  ui["evidence-badge"].dataset.level = state.context?.evidenceLevel ?? "UNKNOWN";
  document.body.dataset.online = String(state.online);
  document.body.dataset.runId = state.context?.runId ?? "";
  document.body.dataset.liveAt = state.online ? (state.status?.updatedAt ?? "") : "";
  document.body.dataset.readonly = String(READ_ONLY);
  if (ui["readonly-banner"]) ui["readonly-banner"].hidden = !READ_ONLY;
  if (ui["live-stamp"]) {
    if (!state.online) {
      ui["live-stamp"].textContent = "实时数据已中断";
      ui["live-stamp"].dataset.state = "offline";
    } else if (state.status?.updatedAt) {
      const stamp = new Date(state.status.updatedAt);
      const clock = Number.isNaN(stamp.valueOf())
        ? state.status.updatedAt
        : stamp.toLocaleTimeString("zh-CN", { hour12: false });
      ui["live-stamp"].textContent = `LIVE · ${state.context?.runId ?? "—"} · 更新 ${clock}`;
      ui["live-stamp"].dataset.state = "live";
    } else {
      ui["live-stamp"].textContent = "LIVE · 等待首帧状态";
      ui["live-stamp"].dataset.state = "waiting";
    }
  }
  const binding = state.preview?.binding ?? state.status?.binding;
  const revision = binding?.revision;
  ui["map-revision"].textContent = revision !== undefined && revision !== null
    ? `revision ${revision} · ${shortDigest(binding.map_digest ?? state.context?.mapDigest)}`
    : state.context ? `未发布 · ${shortDigest(state.context.mapDigest)}` : "—";
  ui["map-meta"].textContent = state.context
    ? `${state.context.map.width} × ${state.context.map.height} 栅格 · ${(state.context.map.resolutionMm / 1000).toFixed(2)} m/格 · ${state.context.map.frameId}`
    : "正在读取 SLAM 栅格地图";
}

function renderPreflight() {
  const grid = ui["preflight-grid"];
  const badge = ui["preflight-badge"];
  if (!grid || !badge) return;
  const pf = state.status?.raw?.preflight;
  if (!pf) {
    grid.replaceChildren();
    badge.textContent = state.online ? "等待预检数据" : "未连接";
    badge.dataset.state = "waiting";
    ui["preflight-note"].textContent = state.online
      ? "巡检服务已连接，等待后台生成 Phase A 预检快照。"
      : "巡检服务已断开；不会把上次结果当作本次实时结论。";
    return;
  }
  const pa = pf.phase_a ?? {};
  const ma = pf.motion_arbiter ?? {};
  const r3 = pf.r3_stop ?? {};
  const w260 = pf.w260_manager ?? {};
  const safety = pf.safety ?? {};
  const mapId = pf.map_identity ?? {};
  const cfg = pf.planning_config ?? {};
  const inputShort = (key) => (cfg[key]?.sha256 ? shortDigest(cfg[key].sha256) : "—");
  const violations = safety.all_violations ?? [];
  const pass = pa.state === "STANDBY" && pa.ready === true && violations.length === 0 &&
    ma.lease_handle_present === false && ma.armed_action === false;
  badge.textContent = !state.online ? "数据已中断" : (pass ? "PASS · STANDBY" : "BLOCKED");
  badge.dataset.state = !state.online ? "offline" : (pass ? "pass" : "blocked");
  const rows = [
    ["实时数据源", state.online ? `LIVE · ${pf.run_id ?? "—"}` : `已中断 · 断开前快照 · ${pf.run_id ?? "—"}`, state.online ? "ok" : "warn"],
    ["Phase A 待命", `${pa.state ?? "—"} · ready=${String(pa.ready)} · violations=${violations.length}`, pass ? "ok" : "warn"],
    ["地图身份", `${mapId.live_short ?? "—"} · version 一致=${String(mapId.version_matches_digest)} · W2.57 参考=${String(mapId.matches_w257_reference)}`, "ok"],
    ["规划配置", `Nav2 ${inputShort("nav")} · 地图 ${inputShort("map")} · 世界 ${inputShort("world")}`, "ok"],
    ["W2.60 管理器", `${w260.state ?? "—"} · 检查点=${String(w260.checkpoint_present)}`, "ok"],
    ["Motion Arbiter", `${ma.state ?? "—"} · owner=${ma.owner ?? "null"} · restful=${String(ma.restful)} · 租约=${ma.lease_handle_present ? "有" : "无"} · armed=${String(ma.armed_action)}`, "ok"],
    ["机器人速度", `v=${Number(safety.robots_velocity?.linear_mps ?? 0).toFixed(3)} m/s · ω=${Number(safety.robots_velocity?.angular_radps ?? 0).toFixed(3)} rad/s`, "ok"],
    ["R3 停车就绪", `ready=${String(r3.ready)} · ${(r3.actions ?? []).length} 个 action · latch=${String(r3.latched)}`, r3.ready ? "ok" : "warn"],
    ["活动导航目标", `${safety.active_navigation_goals ?? 0} 个 · dispatch=${safety.dispatch_count ?? 0} · active_uuid=${safety.active_uuid ?? "null"}`, "ok"],
    ["静止证明", `stationary=${String(safety.stationary)} · GT 位移=${Number(safety.gt_max_displacement_m ?? 0).toFixed(4)} m`, "ok"],
    ["许可代次", pa.permit?.present ? `${pa.permit.uuid ?? "—"}` : "未发放（C1 禁止 preview）", "ok"],
    ["写接口策略", "全部 POST / PUT / PATCH / DELETE 返回 405", "ok"],
  ];
  grid.replaceChildren();
  for (const [term, value, stateName] of rows) {
    const wrap = document.createElement("div");
    const dt = document.createElement("dt");
    dt.textContent = term;
    const dd = document.createElement("dd");
    dd.className = `preflight-value is-${stateName}`;
    dd.textContent = value;
    wrap.append(dt, dd);
    grid.append(wrap);
  }
  grid.dataset.phaseA = String(pa.state ?? "");
  grid.dataset.phaseAReady = String(pa.ready);
  grid.dataset.w260 = String(w260.state ?? "");
  grid.dataset.arbiter = String(ma.state ?? "");
  grid.dataset.arbiterLease = String(ma.lease_handle_present);
  grid.dataset.arbiterArmed = String(ma.armed_action);
  grid.dataset.r3Ready = String(r3.ready);
  grid.dataset.goals = String(safety.active_navigation_goals ?? 0);
  grid.dataset.velocity = String(safety.robots_velocity?.linear_mps ?? 0);
  grid.dataset.mapDigest = String(mapId.live_digest ?? "");
  grid.dataset.mapMatches = String(mapId.matches_w257_reference);
  grid.dataset.pass = String(pass && state.online);
  ui["preflight-note"].textContent = !state.online
    ? "连接已中断；以下为断开前最后一次快照，不代表当前就绪状态，也不会被当作本次实时结论。"
    : "只读预检：地图来自本次运行的 /map，机器人位姿来自本次运行的 TF；16 个货位未执行感知，全部为“未观察/未判定”，不伪造识别结果。";
}

function renderStatusStrip() {
  const status = state.status;
  const current = status?.currentStation;
  ui["task-state"].textContent = state.context ? (STATUS_TEXT[activeStatus()] ?? activeStatus()) : "等待地图";
  ui["task-phase"].textContent = state.context ? (PHASE_TEXT[activePhase()] ?? activePhase()) : "";
  ui["current-station"].textContent = current ? `${current.label} · ${current.name}` : "—";
  const progress = status?.progress;
  ui["progress-stations"].textContent = `${progress?.stationsDone ?? 0}/${progress?.stationsTotal ?? 4}`;
  ui["progress-slots"].textContent = `${slotCounts().CHECKED ?? 0}/${slotCounts().TOTAL ?? 16}`;
  ui["status-source"].textContent = sourceLabel();
}

function renderMapTools() {
  ui["region-draw"].textContent = state.drawMode ? "完成绘制" : "绘制区域";
  ui["region-draw"].dataset.active = String(state.drawMode);
  ui["region-undo"].disabled = !state.online || !state.region.length;
  ui["region-clear"].disabled = !state.online || !state.region.length;
  ui["region-example"].disabled = !state.online || !state.context?.examplePolygon.length;
  ui["map-stage"].classList.toggle("is-drawing", state.drawMode);
  ui["map-help"].textContent = state.drawMode
    ? "绘制中：在地图上依次点击添加顶点；拖动白色顶点可调整；完成后点击“完成绘制”。"
    : "拖动白色顶点可调整巡检区域；点击“绘制区域”后在地图上依次点击添加顶点。";
  renderRegionInfo();
}

function renderRegionInfo() {
  ui["region-vertices"].textContent = `${state.region.length} 个顶点`;
  ui["cursor-info"].textContent = state.drawMode ? "区域绘制模式" : "";
  mapView.setDrawing(state.drawMode);
}

function renderTask() {
  const status = state.status;
  const displayStatus = activeStatus();
  const displayPhase = activePhase();
  ui["task-state-badge"].textContent = `${STATUS_TEXT[displayStatus] ?? displayStatus}${displayPhase ? ` · ${PHASE_TEXT[displayPhase] ?? displayPhase}` : ""}`;
  ui["task-state-badge"].dataset.status = displayStatus;
  ui["task-state-badge"].dataset.phase = displayPhase;
  const progress = status?.progress;
  const done = progress?.stationsDone ?? 0;
  ui["station-progress-text"].textContent = `${done}/${progress?.stationsTotal ?? 4}`;
  ui["mission-progress"].max = progress?.stationsTotal ?? 4;
  ui["mission-progress"].value = done;
  ui["task-map-revision"].textContent = ui["map-revision"].textContent;
  ui["task-route-algorithm"].textContent = state.preview
    ? `${state.preview.route.algorithm} · ${state.preview.route.legs.length} 段`
    : "—";
  ui["task-confirm-state"].textContent = state.status?.evidence
    ? "已归档"
    : state.confirmationId
      ? (isExecuting() ? "已确认，执行中" : "已确认")
      : state.preview
        ? (previewExpired() ? "已过期" : "待确认")
        : "未预览";
  ui["task-execution-state"].textContent = status?.evidence
    ? "已结束 · 归档可用"
    : status?.executionId
      ? (displayPhase === "PAUSED" ? "已暂停" : "执行中")
      : "未启动";

  const hint = [];
  if (!state.context) hint.push("正在读取地图与任务上下文。");
  else if (state.invalidated) hint.push(state.invalidated);
  else if (!state.preview) hint.push("绘制或调整巡检区域后，点击“开始预览”生成优化顺序与 Nav2 路径。");
  else if (previewExpired()) hint.push("预览确认窗口已过期，请重新预览。");
  else if (state.confirmationId) hint.push("确认已提交，等待后端推进任务状态。");
  else hint.push(`预览已生成，确认窗口剩余 ${previewSecondsLeft()} 秒。请核对地图版本与路线后确认。`);
  ui["task-hint"].textContent = hint.join(" ");

  const error = state.error ?? (status?.error ? { message: status.error.message ?? "后端报告任务错误。", code: status.error.code } : null);
  ui.alert.hidden = !error;
  ui["alert-text"].textContent = error ? error.message : "";
  ui["alert-code"].textContent = error?.code ? `诊断代码：${error.code}` : "";
  ui.notice.hidden = !state.notice;
  ui.notice.textContent = state.notice;

  const binding = state.preview?.binding ?? status?.binding;
  ui.binding.textContent = binding ? JSON.stringify(binding, null, 2) : "";
  ui["binding-details"].hidden = !binding;
  ui["stop-details"].hidden = !status?.stop;
  ui["stop-json"].textContent = status?.stop ? JSON.stringify(status.stop, null, 2) : "";

  const executing = isExecuting();
  ui["preview-button"].textContent = state.preview && !executing ? "重新预览" : "开始预览";
  ui["preview-button"].disabled = !state.online || state.busy || !state.context || state.region.length < 3 || executing;
  ui["confirm-button"].disabled = !state.online || state.busy || !state.preview || previewExpired() ||
    executing || !sameBinding(status?.binding ?? state.preview.binding, state.preview.binding);
  ui["pause-button"].disabled = !state.online || state.busy || !executing || displayPhase === "PAUSED";
  ui["resume-button"].disabled = !state.online || state.busy || displayPhase !== "PAUSED";
  ui["stop-button"].disabled = !state.online || state.busy || !executing;
  ui["archive-button"].disabled = !status?.evidence;
  ui["archive-button"].title = status?.evidence ? "查看本次运行归档" : "任务完成或安全停止后可查看归档";

  if (READ_ONLY) {
    for (const id of ["preview-button", "confirm-button", "pause-button",
                      "resume-button", "stop-button", "archive-button"]) {
      ui[id].disabled = true;
      ui[id].title = READ_ONLY_TITLE;
    }
  }

  const next = [
    [ui["preview-button"], !ui["preview-button"].disabled],
    [ui["confirm-button"], !ui["confirm-button"].disabled],
    [ui["resume-button"], !ui["resume-button"].disabled],
    [ui["pause-button"], !ui["pause-button"].disabled],
  ].find(([, enabled]) => enabled)?.[0];
  for (const button of [ui["preview-button"], ui["confirm-button"], ui["pause-button"], ui["resume-button"]]) {
    button.dataset.next = String(button === next);
  }
}

function renderRoutePreview() {
  const status = state.preview
    ? (previewExpired() ? "EXPIRED" : state.confirmationId || activeStatus() === "EXECUTING" ? "EXECUTING" : "PREVIEWED")
    : "NONE";
  const pillText = {
    NONE: "未预览",
    PREVIEWED: "待确认",
    EXECUTING: "已确认 / 执行中",
    EXPIRED: "已过期",
  }[status];
  ui["preview-status"].textContent = pillText;
  ui["preview-status"].dataset.status = status;
  if (!state.preview) {
    ui["route-summary"].textContent = "尚未生成路径预览。";
    ui["route-strip"].replaceChildren();
    ui["route-note"].textContent = "点击“开始预览”后，将显示四个观察站的优化访问顺序、Nav2 规划折线与每段规划长度。";
    return;
  }
  const route = state.preview.route;
  const revision = state.preview.binding.revision;
  ui["route-summary"].innerHTML = [
    `<strong>${esc(orderLabels(["START", ...route.order, "HOME"]).join(" → "))}</strong>`,
    `<span>${route.legs.length} 段 · 总长 ${esc(formatMm(route.totalLengthMm))} · ${esc(route.algorithm)}</span>`,
    `<span>地图版本 revision ${esc(revision)} · ${esc(shortDigest(state.preview.binding.map_digest))}</span>`,
  ].join("");
  ui["route-strip"].replaceChildren();
  const appendNode = (text, className = "route-node") => {
    const span = document.createElement("span");
    span.className = className;
    span.textContent = text;
    ui["route-strip"].append(span);
  };
  appendNode("HOME", "route-node route-home");
  for (const leg of route.legs) {
    const segment = document.createElement("span");
    segment.className = `route-segment role-${leg.role.toLowerCase()}`;
    segment.dataset.legIndex = String(leg.index);
    const arrow = document.createElement("span");
    arrow.className = "route-arrow";
    arrow.textContent = "→";
    const length = document.createElement("b");
    length.textContent = formatMm(leg.lengthMm);
    segment.append(arrow, length);
    ui["route-strip"].append(segment);
    appendNode(leg.to === "HOME" ? "HOME" : labelFor(leg.to), "route-node");
  }
  ui["route-note"].textContent = isFixture()
    ? "离线 Mock 夹具：以上为预置规划折线的长度，不是 Nav2 实测里程；实际路径以地图折线为准。"
    : "以上为 Nav2 规划折线长度，不是实测里程；实际路径以地图折线为准。";
}

function renderStations() {
  const list = ui["station-list"];
  list.replaceChildren();
  const progress = state.status?.stations ?? [];
  let rows;
  if (progress.length) {
    rows = progress.map((station) => ({ ...station, ...stationById(station.id) }));
  } else {
    rows = (state.context?.stations ?? [])
      .slice()
      .sort((a, b) => a.displayOrder - b.displayOrder)
      .map((station) => ({
        ...station,
        orderIndex: station.displayOrder,
        state: "PENDING",
        navStatus: "NOT_STARTED",
        observationStatus: "NOT_STARTED",
        slotsTotal: station.slotIds.length,
        slotsObserved: 0,
      }));
  }
  const currentId = state.status?.currentStation?.id;
  for (const station of rows) {
    const item = document.createElement("li");
    item.className = "station-row";
    item.dataset.stationId = station.id;
    item.dataset.state = station.state;
    item.classList.toggle("is-current", currentId === station.id);
    item.classList.toggle("is-selected", state.selectedStation === station.id);
    item.classList.toggle("is-done", station.state === "DONE");
    const order = document.createElement("span");
    order.className = "station-order";
    order.textContent = String(station.orderIndex ?? "—");
    const badge = document.createElement("span");
    badge.className = "station-badge";
    badge.textContent = station.label ?? "?";
    const body = document.createElement("div");
    body.className = "station-body";
    const title = document.createElement("div");
    title.className = "station-title";
    const name = document.createElement("strong");
    name.textContent = station.name ?? station.id;
    const statePill = document.createElement("span");
    statePill.className = `pill station-state state-${String(station.state ?? "PENDING").toLowerCase()}`;
    statePill.textContent = STATION_STATE_TEXT[station.state] ?? station.state ?? "待执行";
    title.append(name, statePill);
    const meta = document.createElement("p");
    meta.className = "station-meta";
    meta.textContent = `导航 ${NAV_TEXT[station.navStatus] ?? station.navStatus ?? "未开始"} · 观察 ${OBS_TEXT[station.observationStatus] ?? station.observationStatus ?? "未开始"} · 货位 ${station.slotsObserved ?? 0}/${station.slotsTotal ?? 4}`;
    body.append(title, meta);
    if (currentId === station.id) {
      const current = document.createElement("span");
      current.className = "current-mark";
      current.textContent = "当前";
      body.append(current);
    }
    const details = document.createElement("details");
    details.className = "station-details";
    const summary = document.createElement("summary");
    summary.textContent = "站点详情";
    const pre = document.createElement("pre");
    pre.textContent = JSON.stringify({
      station_id: station.id,
      name: station.name,
      pose: station.pose,
      slot_ids: station.slotIds,
      nav_status: station.navStatus,
      observation_status: station.observationStatus,
      observation_window_s: station.observationWindowS,
      arrival_sim_s: station.arrivalSimS,
    }, null, 2);
    details.append(summary, pre);
    body.append(details);
    item.append(order, badge, body);
    item.addEventListener("click", (event) => {
      if (event.target.closest("details")) return;
      selectStation(station.id);
    });
    list.append(item);
  }
}

function renderInventory() {
  const slots = mergedSlots();
  const counts = slotCounts();
  ui["inventory-counts"].innerHTML = [
    `<span class="count-chip count-checked">已检查 <b>${esc(counts.CHECKED ?? 0)}</b>/${esc(counts.TOTAL ?? slots.length)}</span>`,
    `<span class="count-chip count-occupied">占用 <b>${esc(counts.OCCUPIED ?? 0)}</b></span>`,
    `<span class="count-chip count-empty">空置 <b>${esc(counts.EMPTY ?? 0)}</b></span>`,
    `<span class="count-chip count-unknown">未判定 <b>${esc(counts.UNKNOWN ?? 0)}</b></span>`,
  ].join("");
  const container = ui["inventory-racks"];
  container.replaceChildren();
  if (!slots.length) {
    ui["inventory-empty"].hidden = false;
    ui["inventory-empty"].textContent = "后端上下文没有提供货位目录；当前只能显示观察站与规划路径。";
    return;
  }
  ui["inventory-empty"].hidden = true;
  const racks = state.context.racks.length
    ? state.context.racks
    : [...new Set(slots.map((slot) => slot.rackId))].map((rackId) => ({ rackId, label: rackId }));
  for (const rack of racks) {
    const rackSlots = slots.filter((slot) => slot.rackId === rack.rackId);
    const block = document.createElement("section");
    block.className = "rack-block";
    const head = document.createElement("header");
    head.className = "rack-head";
    const title = document.createElement("h3");
    title.textContent = `${rack.label} 货架`;
    const count = document.createElement("span");
    count.textContent = `${rackSlots.filter((slot) => slot.checked).length}/${rackSlots.length} 已检查`;
    head.append(title, count);
    const grid = document.createElement("div");
    grid.className = "slot-grid";
    for (const slot of rackSlots) {
      const card = document.createElement("article");
      card.className = "slot-card";
      card.dataset.slotId = slot.slotId;
      card.dataset.state = slot.state;
      card.dataset.checked = String(slot.checked);
      card.classList.toggle("is-checked", slot.checked);
      card.classList.toggle("is-unchecked", !slot.checked);
      card.classList.toggle("is-observing", slot.observing);
      card.classList.toggle("is-selected", state.selectedSlot === slot.slotId);
      card.classList.toggle("has-anomaly", Boolean(slot.anomalyTypes?.length) || Boolean(slot.unknownReason));
      card.tabIndex = 0;
      card.setAttribute("role", "button");
      card.setAttribute("aria-label", `货位 ${slot.slotId}，${SLOT_STATE_TEXT[slot.state] ?? "未判定"}，${slot.checked ? "已观察" : "未观察"}`);
      const top = document.createElement("div");
      top.className = "slot-top";
      const id = document.createElement("strong");
      id.className = "slot-id";
      id.textContent = slot.slotId;
      const statePill = document.createElement("span");
      statePill.className = `pill slot-state state-${String(slot.state).toLowerCase()}`;
      statePill.textContent = SLOT_STATE_TEXT[slot.state] ?? "未判定";
      top.append(id, statePill);
      const sku = document.createElement("p");
      sku.className = "slot-sku";
      sku.textContent = slot.skuName || "未登记 SKU";
      const recognition = document.createElement("p");
      recognition.className = "slot-recognition";
      if (slot.observing) recognition.textContent = "观察中 · 尚未形成结论";
      else if (slot.checked) recognition.textContent = `识别状态：已观察${slot.unknownReason ? ` · ${UNKNOWN_REASON_TEXT[slot.unknownReason] ?? slot.unknownReason}` : ""}`;
      else recognition.textContent = "识别状态：未观察";
      const time = document.createElement("p");
      time.className = "slot-time";
      time.textContent = slot.lastObservedAt
        ? `最近观察 ${formatClock(slot.lastObservedAt)}`
        : slot.lastSeenSim != null
          ? `最近观察：仿真 ${Number(slot.lastSeenSim).toFixed(1)} s`
          : "最近观察：尚无记录";
      const tags = document.createElement("div");
      tags.className = "slot-tags";
      for (const type of slot.anomalyTypes ?? []) {
        const tag = document.createElement("span");
        tag.className = "tag tag-anomaly";
        tag.textContent = anomalyLabel(type);
        tags.append(tag);
      }
      if (slot.unknownReason) {
        const tag = document.createElement("span");
        tag.className = "tag tag-unknown";
        tag.textContent = UNKNOWN_REASON_TEXT[slot.unknownReason] ?? slot.unknownReason;
        tags.append(tag);
      }
      if (!tags.childElementCount) {
        const tag = document.createElement("span");
        tag.className = "tag tag-quiet";
        tag.textContent = slot.checked ? "无异常" : "待观察";
        tags.append(tag);
      }
      card.append(top, sku, recognition, time, tags);
      card.addEventListener("click", () => selectSlot(slot.slotId));
      card.addEventListener("keydown", (event) => {
        if (event.key === "Enter" || event.key === " ") {
          event.preventDefault();
          selectSlot(slot.slotId);
        }
      });
      grid.append(card);
    }
    block.append(head, grid);
    container.append(block);
  }
}

function renderCamera() {
  const camera = state.status?.camera;
  if (camera?.url) {
    ui["camera-image"].hidden = false;
    ui["camera-empty"].hidden = true;
    if (ui["camera-image"].getAttribute("src") !== camera.url) {
      ui["camera-image"].src = camera.url;
    }
    const station = stationById(camera.stationId);
    ui["camera-caption"].textContent = `${station?.label ?? camera.label ?? "观察站"} · ${station?.name ?? ""} · ${camera.current ? "当前观察画面" : "最近观察画面"}${isFixture() ? "（离线夹具）" : ""}`;
  } else {
    ui["camera-image"].hidden = true;
    ui["camera-image"].removeAttribute("src");
    ui["camera-empty"].hidden = false;
    ui["camera-empty"].textContent = isExecuting() ? "等待观察站画面…" : "任务开始后显示观察画面。";
    ui["camera-caption"].textContent = isFixture() ? "离线夹具：画面来自 W2.57 历史采集帧。" : "";
  }
}

function renderPerception() {
  const list = ui["perception-list"];
  list.replaceChildren();
  const records = state.status?.perception?.records ?? [];
  if (!records.length) {
    const empty = document.createElement("p");
    empty.className = "empty-note";
    empty.textContent = "等待第一个观察站完成观察。";
    list.append(empty);
  }
  for (const record of records) {
    const item = document.createElement("div");
    item.className = "perception-row";
    item.dataset.stationId = record.stationId;
    const head = document.createElement("div");
    head.className = "perception-head";
    const label = document.createElement("strong");
    label.textContent = `${record.label ?? labelFor(record.stationId)} · ${record.stationName ?? nameFor(record.stationId)}`;
    const status = document.createElement("span");
    status.className = "pill perception-state";
    status.textContent = PERCEPTION_STATUS_TEXT[record.status] ?? record.status;
    head.append(label, status);
    const meta = document.createElement("p");
    meta.textContent = `帧 ${record.framesProcessed} · 标记 ${record.markers} · 可判定货位 ${record.decidableSlots}/${record.slotsTotal}`;
    item.append(head, meta);
    const tags = document.createElement("div");
    tags.className = "slot-tags";
    for (const anomaly of record.anomalies ?? []) {
      const tag = document.createElement("span");
      tag.className = "tag tag-anomaly";
      tag.textContent = anomaly.message ?? anomalyLabel(anomaly.type);
      tags.append(tag);
    }
    if (tags.childElementCount) item.append(tags);
    list.append(item);
  }
  const anomalies = state.status?.anomalies ?? [];
  ui["anomaly-box"].replaceChildren();
  if (!anomalies.length) {
    const empty = document.createElement("p");
    empty.className = "empty-note";
    empty.textContent = "未发现货位异常。";
    ui["anomaly-box"].append(empty);
  } else {
    for (const anomaly of anomalies) {
      const row = document.createElement("div");
      row.className = "anomaly-row";
      const type = document.createElement("strong");
      type.textContent = anomalyLabel(anomaly.type);
      const detail = document.createElement("span");
      const slot = anomaly.slot_id ?? anomaly.actual_slot ?? anomaly.plan_slot ?? "";
      detail.textContent = [slot, anomaly.object_id, anomaly.message].filter(Boolean).join(" · ");
      row.append(type, detail);
      ui["anomaly-box"].append(row);
    }
  }
}

function render() {
  renderConnection();
  renderStatusStrip();
  renderMapTools();
  renderTask();
  renderPreflight();
  renderRoutePreview();
  renderStations();
  renderInventory();
  renderCamera();
  renderPerception();
  mapView.refresh({
    preview: state.preview,
    status: state.status,
    slots: mergedSlots(),
  });
}

function renderAll() {
  render();
}

function setBusy(busy) {
  state.busy = busy;
  document.body.classList.toggle("is-busy", busy);
}

async function act(work) {
  if (state.busy) return;
  setBusy(true);
  state.error = null;
  state.notice = "";
  render();
  try {
    await work();
  } catch (error) {
    handleActionError(error);
  } finally {
    setBusy(false);
    render();
  }
}

function handleActionError(error) {
  const code = error?.code;
  const message = error?.payload?.error?.message ?? error?.message ?? "请求失败";
  state.error = { message, code };
  if (["BINDING_MISMATCH", "MAP_DIGEST_MISMATCH", "CONFIRMATION_EXPIRED", "CONFIRMATION_MISMATCH",
    "CONFIRMATION_CONSUMED", "TASK_STATE_CONFLICT"].includes(code) && state.preview) {
    invalidatePreview("后端拒绝了旧预览或确认，旧预览已失效，请重新预览。");
  }
  if (error instanceof TypeError || error?.name === "TimeoutError") state.online = false;
}

async function doPreview() {
  if (!state.context || state.region.length < 3 || isExecuting()) return;
  await act(async () => {
    state.invalidated = "";
    const raw = await api.preview({
      run_id: state.context.runId,
      map_digest: state.context.mapDigest || state.context.map.mapDigest,
      polygon: state.region,
    });
    const preview = normalizePreview(raw);
    state.preview = preview;
    state.previewExpiresAt = Date.now() + Math.max(1, preview.expiresInS ?? 120) * 1000;
    state.confirmationId = null;
    state.status = {
      ...(state.status ?? {}),
      status: "PREVIEWED",
      phase: "PREVIEWED",
      binding: preview.binding,
    };
    state.notice = "路径预览已生成，请核对地图版本与路线后确认。";
  });
}

function openConfirmDialog() {
  if (!state.preview || previewExpired() || isExecuting()) return;
  const route = state.preview.route;
  ui["confirm-summary"].innerHTML = `
    <div><dt>地图版本</dt><dd>revision ${esc(state.preview.binding.revision)} · <span class="mono">${esc(shortDigest(state.preview.binding.map_digest))}</span></dd></div>
    <div><dt>访问顺序</dt><dd>${esc(orderLabels(["START", ...route.order, "HOME"]).join(" → "))}</dd></div>
    <div><dt>路径摘要</dt><dd>${route.legs.length} 段 · ${esc(formatMm(route.totalLengthMm))} · ${esc(route.algorithm)}</dd></div>
    <div><dt>规划来源</dt><dd>${esc(isFixture() ? "离线 Mock 夹具，非实测" : "Nav2 规划结果，长度非实测里程")}</dd></div>
    <div><dt>确认窗口</dt><dd>剩余 ${esc(previewSecondsLeft())} 秒</dd></div>`;
  ui["confirm-check"].checked = false;
  ui["confirm-execute"].disabled = true;
  ui["confirm-dialog"].showModal();
}

async function doConfirmExecute() {
  const preview = state.preview;
  if (!preview || previewExpired() || isExecuting()) return;
  if (!ui["confirm-check"].checked) return;
  ui["confirm-dialog"].close();
  await act(async () => {
    const confirmed = await api.confirm(preview.binding);
    if (!sameBinding(confirmed.binding, preview.binding) || !confirmed.confirmation_id) {
      throw new Error("确认回执与当前预览的 binding 不一致，已停止执行。");
    }
    state.confirmationId = confirmed.confirmation_id;
    state.status = {
      ...(state.status ?? {}),
      status: "CONFIRMED",
      phase: "CONFIRMED",
      binding: confirmed.binding,
    };
    const executed = await api.execute(preview.binding, confirmed.confirmation_id);
    if (!executed.execution_id) throw new Error("执行回执缺少 execution_id。");
    state.status = {
      ...(state.status ?? {}),
      status: executed.status ?? "EXECUTING",
      phase: "NAVIGATING",
      executionId: executed.execution_id,
      binding: executed.binding ?? preview.binding,
    };
    state.notice = "任务已启动，正在前往第一个观察站。";
  });
}

async function doPause() {
  const executionId = state.status?.executionId;
  if (!executionId) return;
  await act(async () => {
    await api.pause(state.context.runId, executionId);
    state.status = { ...state.status, phase: "PAUSED" };
    state.notice = "暂停请求已受理。";
  });
}

async function doResume() {
  const executionId = state.status?.executionId;
  if (!executionId) return;
  await act(async () => {
    await api.resume(state.context.runId, executionId);
    state.status = { ...state.status, phase: "OBSERVING" };
    state.notice = "恢复请求已受理，等待后端检查点通过。";
  });
}

function openStopDialog() {
  if (!state.status || !isExecuting()) return;
  ui["stop-summary"].textContent = [
    `当前阶段：${PHASE_TEXT[activePhase()] ?? activePhase()}`,
    `当前站点：${state.status.currentStation ? `${state.status.currentStation.label} · ${state.status.currentStation.name}` : "—"}`,
    "点击确认后将调用后端安全停止接口；回执仅表示请求已受理。",
  ].join("\n");
  ui["stop-dialog"].showModal();
}

async function doStop() {
  if (!state.context || !isExecuting()) return;
  ui["stop-dialog"].close();
  await act(async () => {
    const receipt = await api.stop(state.context.runId);
    state.status = {
      ...state.status,
      status: "ARCHIVED",
      phase: "STOPPED",
      stop: receipt,
    };
    state.notice = "安全停止请求已受理，等待后端完成取消与物理停车确认。";
  });
}

function archiveRouteSvg(route) {
  if (!state.context || !route?.legs?.length) return "";
  const { map } = state.context;
  const point = (p) => {
    const x = (p.x_mm - map.originXmm) / map.resolutionMm;
    const y = map.height - (p.y_mm - map.originYmm) / map.resolutionMm;
    return [x, y];
  };
  const paths = route.legs.map((leg) => {
    const points = leg.points.map((p) => point(p).map((value) => value.toFixed(1)).join(",")).join(" ");
    return `<polyline points="${points}" class="archive-path role-${esc(leg.role.toLowerCase())}" fill="none"></polyline>`;
  }).join("");
  const stations = state.context.stations.map((station) => {
    const [x, y] = point(station.pose);
    return `<g class="archive-station"><circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="3.2"></circle><text x="${(x + 4.5).toFixed(1)}" y="${(y + 1).toFixed(1)}">${esc(station.label)}</text></g>`;
  }).join("");
  const [hx, hy] = point(state.context.home);
  return `<svg class="archive-route-map" viewBox="0 0 ${map.width} ${map.height}" role="img" aria-label="归档实际路线示意">
    <rect width="${map.width}" height="${map.height}" class="archive-map-bg"></rect>${paths}${stations}
    <circle cx="${hx.toFixed(1)}" cy="${hy.toFixed(1)}" r="3" class="archive-home"></circle>
    <text x="${(hx + 4.5).toFixed(1)}" y="${(hy + 1).toFixed(1)}" class="archive-home-label">HOME</text>
  </svg>`;
}

function archiveTable(headers, rows, className = "") {
  return `<table class="archive-table ${className}">
    <thead><tr>${headers.map((header) => `<th>${esc(header)}</th>`).join("")}</tr></thead>
    <tbody>${rows.map((row) => `<tr>${row.map((cell) => `<td>${cell}</td>`).join("")}</tr>`).join("")}</tbody>
  </table>`;
}

function buildArchiveHtml(evidence) {
  const fixture = evidence.evidence_level === "OFFLINE_FIXTURE" || isFixture();
  const route = evidence.route ?? state.preview?.route ?? null;
  const inventory = evidence.inventory ?? state.status?.inventory ?? null;
  const home = evidence.home_return ?? null;
  const visits = evidence.stations ?? state.status?.stations ?? [];
  const runtimeAnomalies = evidence.runtime_anomalies ?? [];
  const inventoryAnomalies = evidence.inventory_anomalies ?? evidence.inventory?.anomalies ?? [];
  const settle = evidence.settle_evidence ?? home?.settle ?? null;
  const finalStatus = evidence.final_status ?? state.status?.status ?? "—";
  const finalText = FINAL_STATUS_TEXT[finalStatus] ?? STATUS_TEXT[finalStatus] ?? finalStatus;
  const section = (title, body) => `<section class="archive-section"><h3>${esc(title)}</h3>${body}</section>`;
  const summary = `<div class="archive-grid">
    <div><span>运行标识</span><strong class="mono">${esc(evidence.run_id ?? "—")}</strong></div>
    <div><span>执行标识</span><strong class="mono">${esc(evidence.execution_id ?? "—")}</strong></div>
    <div><span>最终状态</span><strong>${esc(finalText)} <small>${esc(finalStatus)}</small></strong></div>
    <div><span>开始时间</span><strong>${esc(formatClock(evidence.started_at))}</strong></div>
    <div><span>结束时间</span><strong>${esc(formatClock(evidence.finished_at))}</strong></div>
    <div><span>仿真用时</span><strong>${evidence.duration_sim_s != null ? `${esc(Number(evidence.duration_sim_s).toFixed(1))} s` : "—"}</strong></div>
  </div>${fixture ? '<p class="archive-note">本归档来自离线 Mock 夹具（历史 W2.57 数据形状），不代表真实 Gazebo 运行结论。</p>' : '<p class="archive-note">本归档来自后端返回的运行证据。</p>'}`;

  const routeSection = route ? `<div class="archive-route-wrap">
      ${archiveRouteSvg(route)}
      <div>
        <p class="archive-route-order">${esc(orderLabels(["START", ...(route.order ?? []), "HOME"]).join(" → "))}</p>
        ${archiveTable(["段", "起点", "终点", "角色", "长度", "折线点", "导航状态"], (route.legs ?? []).map((leg) => [
          esc(leg.index),
          esc(leg.from === "START" ? "HOME / START" : labelFor(leg.from)),
          esc(leg.to === "HOME" ? "HOME" : labelFor(leg.to)),
          esc(leg.role === "HOME" ? "返回 HOME" : leg.role === "START" ? "出发" : "巡检"),
          esc(formatMm(leg.length_mm ?? leg.lengthMm)),
          esc((leg.points ?? []).length),
          esc(NAV_TEXT[leg.nav_status ?? leg.navStatus] ?? leg.nav_status ?? leg.navStatus ?? "—"),
        ]), "archive-route-table")}
        <p class="archive-note">总长 ${esc(formatMm(route.total_length_mm ?? route.totalLengthMm))} · 算法 ${esc(route.algorithm ?? "—")} · 来源 ${esc(route.source ?? "—")}。${fixture ? "离线规划折线，不是实测里程。" : "规划折线长度，不是实测里程。"}</p>
      </div>
    </div>` : '<p class="empty-note">归档没有提供实际路线。</p>';

  const stationSection = archiveTable(["顺序", "站点", "到达", "观察窗口", "货位", "异常"], visits.map((visit) => [
    esc(visit.order ?? visit.order_index ?? "—"),
    esc(`${visit.label ?? labelFor(visit.station_id ?? visit.id)} · ${visit.station_name ?? visit.name ?? nameFor(visit.station_id ?? visit.id)}`),
    visit.arrived_sim != null ? `${esc(Number(visit.arrived_sim).toFixed(1))} s` : "—",
    visit.observation_window_s != null ? `${esc(Number(visit.observation_window_s).toFixed(1))} s` : "—",
    `${esc(visit.slots_observed ?? visit.slotsObserved ?? 0)}/${esc(visit.slots_total ?? visit.slotsTotal ?? 4)}`,
    esc((visit.anomalies ?? []).map((a) => a.message ?? anomalyLabel(a.type)).join("；") || "无"),
  ]), "archive-station-table");

  const slotSlots = inventory?.slots ?? [];
  const inventorySection = slotSlots.length ? archiveTable(["货位", "SKU", "状态", "识别", "最近观察", "异常"], slotSlots.map((slot) => [
    esc(slot.slot_id ?? slot.slotId),
    esc(slot.sku_name ?? slot.skuName ?? "—"),
    esc(SLOT_STATE_TEXT[slot.state] ?? slot.state ?? "—"),
    slot.checked ? "已观察" : "未观察",
    esc(slot.last_observed_at ? formatClock(slot.last_observed_at) : slot.last_seen_sim != null ? `仿真 ${Number(slot.last_seen_sim).toFixed(1)} s` : "—"),
    esc([...(slot.anomaly_types ?? slot.anomalyTypes ?? []).map(anomalyLabel), slot.unknown_reason ? UNKNOWN_REASON_TEXT[slot.unknown_reason] ?? slot.unknown_reason : null].filter(Boolean).join("；") || "无"),
  ]), "archive-slot-table") : '<p class="empty-note">归档没有提供货位结果。</p>';

  const homeSection = `<div class="archive-grid">
    <div><span>HOME 返回</span><strong>${esc(home?.status ?? "—")}${home?.result ? ` · ${esc(home.result)}` : ""}</strong></div>
    <div><span>位置误差</span><strong>${home?.gt_position_error_m != null ? `${esc(Number(home.gt_position_error_m).toFixed(3))} m` : "—"}</strong></div>
    <div><span>航向误差</span><strong>${home?.gt_yaw_error_rad != null ? `${esc(Number(home.gt_yaw_error_rad).toFixed(3))} rad` : "—"}</strong></div>
    <div><span>联合停稳</span><strong>${settle?.joint_settle_s != null ? `${esc(Number(settle.joint_settle_s).toFixed(2))} s` : home?.joint_settle_s != null ? `${esc(Number(home.joint_settle_s).toFixed(2))} s` : "—"}</strong></div>
    <div><span>阈值</span><strong>${esc(home?.thresholds ? `≤${home.thresholds.position_m} m / ≤${home.thresholds.yaw_rad} rad / ≥${home.thresholds.settle_s} s` : "—")}</strong></div>
    <div><span>证据引用</span><strong class="mono">${esc(home?.evidence_ref ?? "—")}</strong></div>
  </div><p class="archive-note">${fixture ? "以上真值与停稳数据为离线夹具（取自 W2.57 历史归档），不是本轮真实测量。" : "以上为后端归档的真值与停稳证据。"}</p>`;

  const anomalyRows = [
    ...runtimeAnomalies.map((item) => `<li><strong>${esc(item.type ?? "运行异常")}</strong> ${esc(item.message ?? "")}</li>`),
    ...inventoryAnomalies.map((item) => `<li><strong>${esc(anomalyLabel(item.type))}</strong> ${esc([item.slot_id ?? item.actual_slot ?? item.plan_slot, item.object_id, item.message].filter(Boolean).join(" · "))}</li>`),
  ];
  const anomalySection = anomalyRows.length ? `<ul class="archive-anomalies">${anomalyRows.join("")}</ul>` : '<p class="empty-note">无运行或库存异常记录。</p>';
  const refs = evidence.evidence_refs ?? evidence.evidenceRefs ?? null;
  const refsSection = refs ? `<details class="archive-refs"><summary>证据引用（内部）</summary><pre>${esc(JSON.stringify(refs, null, 2))}</pre></details>` : "";

  return `${summary}
    ${section("实际路线", routeSection)}
    ${section("四站访问记录", stationSection)}
    ${section("16 个货位结果", inventorySection)}
    ${section("HOME 返回与停稳证据", homeSection)}
    ${section("运行与库存异常", anomalySection)}
    ${refsSection}`;
}

function openArchive() {
  const evidence = state.status?.evidence;
  if (!evidence) return;
  ui["archive-content"].innerHTML = buildArchiveHtml(evidence);
  ui["archive-dialog"].showModal();
}

async function loadContext() {
  const raw = await api.getContext();
  const context = normalizeContext(raw);
  const mapChanged = state.context && state.context.mapDigest !== context.mapDigest;
  setContext(context);
  if (mapChanged && state.preview) {
    invalidatePreview("地图已更新，旧预览已失效，请重新预览。");
  }
  render();
}

async function pollStatus() {
  try {
    const latest = normalizeStatus(await api.getStatus());
    if (!state.context) await loadContext();
    if (latest.binding?.map_digest && state.context && latest.binding.map_digest !== state.context.mapDigest) {
      await loadContext();
      state.notice = "检测到地图版本变化，已重新加载地图并清空旧预览。";
      invalidatePreview("地图版本变化，旧预览已失效。");
    }
    if (state.preview && latest.binding && !sameBinding(latest.binding, state.preview.binding)) {
      invalidatePreview("后端地图、路线或许可版本已变化，旧预览已失效，请重新预览。");
    }
    if (state.preview && latest.status === "IDLE" && !latest.binding) {
      invalidatePreview("后端任务已重置，旧预览已失效。");
    }
    state.status = latest;
    state.online = true;
    if (latest.error && !state.error) {
      state.error = { message: latest.error.message ?? "后端报告任务错误。", code: latest.error.code };
    }
    render();
  } catch (error) {
    state.online = false;
    if (!state.context) {
      ui["map-empty"].textContent = "地图暂不可用，正在重试。";
    }
    render();
  }
}

async function boot() {
  render();
  try {
    await loadContext();
    const latest = normalizeStatus(await api.getStatus());
    state.status = latest;
    state.online = true;
    render();
  } catch (error) {
    state.online = false;
    state.error = { message: error?.payload?.error?.message ?? error.message ?? "无法连接巡检服务。" };
    render();
  }
  window.setInterval(async () => {
    if (state.busy) return;
    await pollStatus();
  }, 1000);
  window.setInterval(() => {
    if (state.preview && previewExpired()) {
      invalidatePreview("预览确认窗口已过期，旧预览已失效，请重新预览。");
    } else if (state.preview) {
      renderTask();
      renderRoutePreview();
    }
  }, 1000);
}

// ------------------------------------------------------------------ events
ui["region-example"].addEventListener("click", () => {
  if (!state.context) return;
  state.region = state.context.examplePolygon.map((point) => ({ ...point }));
  state.drawMode = false;
  mapView.setRegion(state.region, { drawing: false });
  if (state.preview) invalidatePreview("巡检区域已修改，旧预览已失效，请重新预览。");
  render();
});
ui["region-draw"].addEventListener("click", () => {
  state.drawMode = !state.drawMode;
  mapView.setDrawing(state.drawMode);
  renderMapTools();
});
ui["region-undo"].addEventListener("click", () => {
  if (!state.region.length) return;
  state.region = state.region.slice(0, -1);
  mapView.setRegion(state.region);
  if (state.preview) invalidatePreview("巡检区域已修改，旧预览已失效，请重新预览。");
  render();
});
ui["region-clear"].addEventListener("click", () => {
  state.region = [];
  state.drawMode = true;
  mapView.setRegion(state.region, { drawing: true });
  if (state.preview) invalidatePreview("巡检区域已清空，旧预览已失效，请重新预览。");
  render();
});
ui["preview-button"].addEventListener("click", () => { if (!READ_ONLY) doPreview(); });
ui["confirm-button"].addEventListener("click", () => { if (!READ_ONLY) openConfirmDialog(); });
ui["confirm-check"].addEventListener("change", () => {
  ui["confirm-execute"].disabled = READ_ONLY || !ui["confirm-check"].checked;
});
ui["confirm-execute"].addEventListener("click", () => { if (!READ_ONLY) doConfirmExecute(); });
ui["confirm-cancel"].addEventListener("click", () => ui["confirm-dialog"].close());
ui["pause-button"].addEventListener("click", () => { if (!READ_ONLY) doPause(); });
ui["resume-button"].addEventListener("click", () => { if (!READ_ONLY) doResume(); });
ui["stop-button"].addEventListener("click", () => { if (!READ_ONLY) openStopDialog(); });
ui["stop-cancel"].addEventListener("click", () => ui["stop-dialog"].close());
ui["stop-confirm"].addEventListener("click", () => { if (!READ_ONLY) doStop(); });
ui["archive-button"].addEventListener("click", () => { if (!READ_ONLY) openArchive(); });
ui["archive-close"].addEventListener("click", () => ui["archive-dialog"].close());
ui["camera-image"].addEventListener("error", () => {
  ui["camera-image"].hidden = true;
  ui["camera-empty"].hidden = false;
  ui["camera-empty"].textContent = "观察画面暂不可用。";
});
ui.notice.addEventListener("click", () => {
  state.notice = "";
  render();
});

boot();
