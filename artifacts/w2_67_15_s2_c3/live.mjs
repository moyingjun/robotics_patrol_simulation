import {mapToScreen} from "/map-transform.mjs";

const el = id => document.getElementById(id);
const canvas = el("map");
const context = canvas.getContext("2d");
const navLabels = {ready: "待命", draft: "生成目标", preview: "审核路线", navigating: "正在导航",
  settling: "等待停稳", arrived: "已到站", stopping: "正在停止", stopped: "已安全停止", stop_failed: "停稳待核验"};
const stationLabels = {PENDING: "待巡检", NAVIGATING: "导航中", NAV_RETRY: "重新规划",
  OBSERVING: "采集中", OBS_RETRY: "重新采集", VISION_WAIT: "等待新帧",
  OBS_DEGRADED: "证据不足", DONE: "已核验", CANCELED: "已停止"};
const stockLabels = {OCCUPIED: "占用", EMPTY: "空位", UNKNOWN: "待确认",
  VERIFIED: "已核验", UNVERIFIED: "待确认", WRONG_LOCATION: "错位", DUPLICATE: "重复归属", MISSING: "缺失"};
let map, raster, lastRun, cameraStamp, latest;
let showPlan = true;

function loadMap(data) {
  map = data;
  raster = document.createElement("canvas");
  raster.width = data.width;
  raster.height = data.height;
  const ctx = raster.getContext("2d");
  const bitmap = ctx.createImageData(data.width, data.height);
  data.cells.forEach((cell, i) => {
    const j = ((data.height - 1 - Math.floor(i / data.width)) * data.width + i % data.width) * 4;
    const color = cell < 0 ? [171, 190, 201] : cell >= 65 ? [44, 62, 72] : [248, 251, 249];
    bitmap.data.set([...color, 255], j);
  });
  ctx.putImageData(bitmap, 0, 0);
}

function draw() {
  if (!map || !latest) return;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const ratio = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  const scale = Math.min((width - 26) / map.width, (height - 20) / map.height);
  const view = {x: (width - map.width * scale) / 2, y: (height - map.height * scale) / 2, scale};
  const point = xy => mapToScreen(xy, map, view);
  context.imageSmoothingEnabled = false;
  context.drawImage(raster, view.x, view.y, map.width * scale, map.height * scale);
  function line(points, color, dash = []) {
    if (points.length < 2) return;
    context.beginPath();
    points.forEach((p, i) => {
      if (i === 0) context.moveTo(...point(p));
      else context.lineTo(...point(p));
    });
    context.strokeStyle = color;
    context.lineWidth = 2.6;
    context.setLineDash(dash);
    context.stroke();
    context.setLineDash([]);
  }
  for (const track of latest.completed_tracks) line(track, "#a45e23");
  if (showPlan) line(latest.plan, "#2a6ba1", [6, 4]);
  line(latest.trajectory, "#bf6b20");
  context.font = "bold 12px system-ui";
  for (const station of latest.mapping) {
    const [x, y] = point(station.map);
    context.fillStyle = "#fff";
    context.beginPath();
    context.arc(x, y, 5, 0, 2 * Math.PI);
    context.fill();
    context.strokeStyle = "#425c6a";
    context.lineWidth = 1.6;
    context.stroke();
    context.fillStyle = "#243f4f";
    context.fillText(station.c2, x + 8, y - 8);
  }
  const pose = latest.pose;
  if (pose) {
    const start = point([pose.x, pose.y]);
    const end = point([pose.x + .3 * Math.cos(pose.yaw), pose.y + .3 * Math.sin(pose.yaw)]);
    context.fillStyle = "#087477";
    context.beginPath();
    context.arc(...start, 7, 0, 2 * Math.PI);
    context.fill();
    context.strokeStyle = "#087477";
    context.lineWidth = 4;
    context.beginPath();
    context.moveTo(...start);
    context.lineTo(...end);
    context.stroke();
  }
}

function table(target, rows) {
  const tbody = el(target);
  tbody.replaceChildren(...rows.map(row => {
    const tr = document.createElement("tr");
    for (const value of row) {
      const td = document.createElement("td");
      td.textContent = stockLabels[value] || value;
      if (stockLabels[value]) td.dataset.status = value;
      tr.append(td);
    }
    return tr;
  }));
}

function show(s) {
  el("connection").textContent = s.live ? "LIVE · Gazebo" : s.archive_complete ? "已归档" : "等待实时数据";
  el("run-id").textContent = s.run_id;
  el("mission").textContent = s.phase === "COMPLETED" ? "任务完成" : s.phase === "RETURNING_HOME" ? "正在返回 HOME"
    : navLabels[s.nav_phase] || s.nav_phase;
  el("owner").textContent = s.owner ? "控制权 · " + s.owner : "控制权 · 已释放";
  el("speed").textContent = s.velocity ? "速度 · " + Math.abs(s.velocity.linear).toFixed(3) + " m/s" : "速度 —";
  if (s.pose) {
    const p = s.pose;
    el("position").textContent = (s.live && s.pose_fresh ? "实时位置" : "最后位置") +
      ` · x ${p.x.toFixed(3)} m · y ${p.y.toFixed(3)} m · ${(p.yaw * 180 / Math.PI).toFixed(1)}°`;
  }
  if (s.camera_stamp != null) {
    el("camera-status").textContent = `${s.live && s.camera_fresh ? "实时帧" : "最后帧"} · 仿真 ${s.camera_stamp.toFixed(1)} s`;
    if (cameraStamp !== s.camera_stamp) {
      cameraStamp = s.camera_stamp;
      const img = el("camera");
      img.src = "/api/camera?t=" + s.camera_stamp;
      img.hidden = false;
    }
  }
  el("map-version").textContent = s.map_version || "";
  el("progress-count").textContent = s.completed.length + " / 4";
  el("stations").replaceChildren(...s.mapping.filter(r => r.c2 !== "HOME").map(r => {
    const li = document.createElement("li");
    const label = document.createElement("span");
    const status = document.createElement("strong");
    const done = s.completed.includes(r.station);
    const obs = s.inventory.observations?.find(item => item.station === r.station);
    const active = s.active_observation?.station === r.station ? s.active_observation : null;
    label.textContent = r.c2 + " · " + r.station;
    status.textContent = done ? `已核验 · ${obs?.frames ?? 0} 帧`
      : active && s.camera_stamp != null ? `采集中 · ${Math.min(active.duration_sim, Math.max(0, s.camera_stamp - active.start_sim)).toFixed(1)} / ${active.duration_sim} s`
      : stationLabels[s.stations[r.station]] || "待巡检";
    li.dataset.done = done;
    li.append(label, status);
    return li;
  }));
  el("home-status").textContent = s.home?.ok ? (s.physical_stop?.ok ? "HOME 已停稳 · STOP 已确认" : "HOME 已停稳 · 租约已释放")
    : s.phase === "RETURNING_HOME" ? "正在返回 HOME" : "等待返航";
  const inv = s.inventory;
  if (inv.counts) el("inventory-counts").textContent =
    `占用 ${inv.counts.OCCUPIED} · 空位 ${inv.counts.EMPTY} · 待确认 ${inv.counts.UNKNOWN}`;
  if (inv.identities) {
    el("identity-count").textContent = `已核验 ${inv.identity_counts.VERIFIED || 0} / ${inv.identities.length} 个身份`;
    table("identities", inv.identities.map(r => [r.object_id, r.marker_id, r.status]));
  }
  table("slots", inv.slots.map(r => [r.slot_id, r.state, r.object_id || "—"]));
  el("anomalies").replaceChildren(...(inv.anomalies?.length ? inv.anomalies.map(a =>
    [a.type, a.object_id, a.slot_id || a.observed_slot].filter(Boolean).join(" · "))
    : [s.completed.length === 4 ? "未发现异常" : "已观察货位暂无异常"]).map(label => {
      const li = document.createElement("li");
      li.textContent = label;
      return li;
    }));
  draw();
}

async function refresh() {
  try {
    const response = await fetch("/api/state");
    const state = await response.json();
    if (!state.run_id) return;
    if (lastRun !== state.run_id || map?.version !== state.map_version) {
      const result = await fetch("/api/map");
      if (!result.ok) return;
      loadMap(await result.json());
      lastRun = state.run_id;
      cameraStamp = null;
    }
    latest = state;
    show(state);
  } catch (error) {
    el("connection").textContent = "连接中断";
    console.error(error);
  } finally {
    setTimeout(refresh, 550);
  }
}

el("show-plan").onclick = () => {
  showPlan = !showPlan;
  el("show-plan").setAttribute("aria-pressed", String(showPlan));
  draw();
};
new ResizeObserver(draw).observe(canvas);
refresh();
