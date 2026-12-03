/* W2.57-A4 console — vanilla JS, no framework.
   Every value shown comes from /api/state, which the server builds from the
   running stack's files, TF trace and vision HTTP status. */
'use strict';

const $ = (s) => document.querySelector(s);
const NS = 'http://www.w3.org/2000/svg';

const el = {
  scenario: $('#scenario'), start: $('#btn-start'), stop: $('#btn-stop'),
  stSystem: $('#st-system'), stNav: $('#st-nav'), stMission: $('#st-mission'),
  stProgress: $('#st-progress'), stRobot: $('#st-robot'), conns: $('#st-conns'),
  mapImg: $('#map-img'), mapSvg: $('#map-svg'), mapError: $('#map-error'),
  mapMeta: $('#map-meta'), mapPos: $('#map-pos'),
  cam: $('#cam'), camOverlay: $('#cam-overlay'), camState: $('#cam-state'),
  camSim: $('#cam-sim'), camCounts: $('#cam-counts'),
  fStation: $('#f-station'), fVproc: $('#f-vproc'), fFrames: $('#f-frames'),
  fDetect: $('#f-detect'), fSource: $('#f-source'),
  invCounts: $('#inv-counts'), invSlots: $('#inv-slots'),
  invAnomalies: $('#inv-anomalies'), refresh: $('#btn-refresh'),
  lastRun: $('#last-run'), lastBtn: $('#btn-last'),
  pause: $('#btn-pause'), resume: $('#btn-resume'),
  mgrPhase: $('#mgr-phase'), mgrRetries: $('#mgr-retries'),
  mgrConsec: $('#mgr-consec'), mgrVrestart: $('#mgr-vrestart'),
  mgrRecovery: $('#mgr-recovery'), mgrStations: $('#mgr-stations'),
  mgrFaults: $('#mgr-faults'), mgrCkpt: $('#mgr-ckpt'),
  mgrResumeHint: $('#mgr-resume-hint'),
  log: $('#log'), logRun: $('#log-run'),
  modal: $('#run-modal'), modalClose: $('#modal-close'),
  runSelect: $('#run-select'), runDetail: $('#run-detail'),
  notice: $('#notice'),
};

const PHASE_ZH = {
  STARTING: '启动中', GATE: '就绪检查', PATROL: '巡检中', HOLDING: '巡检完成（保持连接）',
  FINISHING: '收尾中', STOPPING: '停止中', COMPLETED: '已完成', STOPPED: '已停止',
  FAILED: '失败', IDLE: '待机',
};
const PHASE_S = {
  STARTING: 'RUNNING', GATE: 'RUNNING', PATROL: 'RUNNING', HOLDING: 'RUNNING',
  FINISHING: 'RUNNING', STOPPING: 'RUNNING', COMPLETED: 'COMPLETED', STOPPED: 'STOPPED',
  FAILED: 'FAILED', IDLE: 'OFF',
};
/* W2.60: when the manager checkpoint exists it is the authority for the top
   bar — the legacy event reader cannot tell a paused run from a stopped one,
   nor "interrupted mid-station" from "arrived". */
const MGR_PHASE_ZH_TOP = {
  IDLE: '待机', RUNNING: '巡检中', PAUSED: '已暂停', RETURNING_HOME: '返回 HOME 中',
  COMPLETED: '已完成', INCOMPLETE: '未完成（已安全返回）',
  ABORTED_SAFE_HOME: '熔断中止（已安全返回）', STOPPED: '已停止', FAILED: '失败',
};
const REASON_ZH = {
  NOT_OBSERVED: '未进入可判定视野',
  OCCLUDED: '被遮挡（可见比例不足）',
  NO_MARKER: '可判定但未解出标记',
  LOW_QUALITY: '证据不足（标记过小 / 帧数不足）',
  CONTRADICTORY_MARKERS: '货箱与标牌标记矛盾',
  MULTIPLE_OBJECTS: '同时检出多个货箱',
  WRONG_SLOT_PLACARD: '标牌不属于本货位',
  UNKNOWN_OBJECT: '未知货物（不在目录）',
};
const ANOMALY_ZH = {
  WRONG_LOCATION: '错位放置', OCCUPANCY_MISMATCH: '占用状态不符',
  UNEXPECTED_ITEM: '计划外货物', MISSING_ITEM: '缺失货物',
};
const NAV_STATUS_ZH = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED', '-4': 'CANCELED（安全停止）'};

let state = null;
let route = null;
let logRunId = null;
let logSince = 0;
let actionBusy = false;
let camTimer = null;
let camBusy = false;
let camReqAt = 0;
let lastProcessed = null;
let lastVisionText = '—';
let lastRuns = [];

function esc(v) {
  return String(v == null ? '' : v).replace(/[&<>"']/g, (c) => (
    { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
function num(v, d = 2) {
  return (v == null || Number.isNaN(Number(v))) ? '—' : Number(v).toFixed(d);
}
function sim(v) { return v == null ? '—' : 't=' + Number(v).toFixed(1) + ' s'; }
function hhmmss(iso) {
  if (!iso) return '—';
  const d = new Date(iso);
  if (Number.isNaN(d.getTime())) return String(iso);
  return d.toLocaleString('zh-CN', { hour12: false });
}
function notify(text, cls = '') {
  el.notice.textContent = text;
  el.notice.className = cls;
  el.notice.hidden = false;
  clearTimeout(notify._t);
  notify._t = setTimeout(() => { el.notice.hidden = true; }, 5200);
}

async function getJSON(url) {
  const r = await fetch(url, { cache: 'no-store' });
  const body = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(body.error || ('HTTP ' + r.status));
  return body;
}
async function postJSON(url, body) {
  const r = await fetch(url, {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {}),
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.error || ('HTTP ' + r.status));
  return data;
}

/* ------------------------------------------------------------------ status */
function renderStatus(s) {
  const phase = (s.run && s.run.phase) || 'IDLE';
  el.stSystem.textContent = PHASE_ZH[phase] || phase;
  el.stSystem.dataset.s = PHASE_S[phase] || 'OFF';

  const nav0 = s.nav || { state: 'IDLE' };
  let navText = 'IDLE';
  let navS = 'OFF';
  if (nav0.state === 'NAVIGATING') {
    navText = 'NAVIGATING → ' + (nav0.goal_name || '?');
    navS = 'NAVIGATING';
  } else if (nav0.state === 'CANCELED') {
    navText = 'CANCELED（安全停止）'; navS = 'STOPPED';
  } else if (nav0.state === 'FAILED') {
    navText = '导航失败'; navS = 'FAILED';
  } else if (s.run.active) {
    navText = nav0.state; navS = 'RUNNING';
  } else if (s.process.nav2) {
    navText = 'IDLE（栈保持）'; navS = 'READY';
  } else if (s.run && s.run.id) {
    navText = 'IDLE';
  }
  el.stNav.textContent = navText;
  el.stNav.dataset.s = navS;

  const m = s.mission || {};
  let cur = m.current || '等待启动';
  if (s.run.active && phase === 'STARTING') cur = '系统启动中（Gazebo / Nav2 / 视觉）';
  if (s.run.active && phase === 'GATE') cur = '就绪检查（Nav2 / TF / 视觉）';
  let done = m.obs_done || 0;
  let total = m.obs_total || 2;
  const mgr = s.manager;
  if (mgr && mgr.stations && mgr.stations.length) {
    total = mgr.stations.length;
    done = (mgr.completed || []).length;
    if (mgr.interrupted && mgr.resumable) {
      el.stSystem.textContent = '任务中断';
      el.stSystem.dataset.s = 'STOPPED';
    } else {
      el.stSystem.textContent = MGR_PHASE_ZH_TOP[mgr.phase] || mgr.phase;
      el.stSystem.dataset.s = MGR_PHASE_S[mgr.phase] || PHASE_S[phase] || 'OFF';
    }
    const active = (mgr.stations || []).find((x) => ['NAVIGATING', 'NAV_RETRY',
      'OBSERVING', 'OBS_RETRY', 'VISION_WAIT'].includes(x.state));
    if (mgr.phase === 'PAUSED') {
      cur = `已暂停${mgr.recovery && mgr.recovery.station ? '（' + mgr.recovery.station + '）' : ''}`;
    } else if (mgr.interrupted && mgr.resumable) {
      cur = `任务中断 · 已完成 ${done}/${total} · 可续跑（${(mgr.stations || []).filter((x) => !x.completed).map((x) => x.station).join(' / ')}）`;
    } else if (active) {
      cur = `${active.state_zh} · ${active.station}`
        + (mgr.recovery && mgr.recovery.state !== 'NONE' ? ` · ${mgr.recovery.state_zh}` : '')
        + `（已完成 ${done}/${total}）`;
    } else if (mgr.phase === 'RETURNING_HOME') {
      cur = `返回 HOME（已完成 ${done}/${total}）`;
    } else if (mgr.phase && MGR_PHASE_ZH_TOP[mgr.phase]) {
      cur = `${MGR_PHASE_ZH_TOP[mgr.phase]}（已完成 ${done}/${total}）`
        + (mgr.retries_total ? ` · 重试 ${mgr.retries_total} 次` : '');
    }
  }
  el.stMission.textContent = cur;
  el.stProgress.style.width = Math.min(100, 100 * done / total) + '%';

  const w = s.robot && s.robot.world;
  el.stRobot.textContent = w ? `(${num(w.x)}, ${num(w.y)}) m · ${num((w.yaw || 0) * 180 / Math.PI, 1)}°` : '—';
  el.stRobot.title = s.robot && s.robot.map
    ? `map 坐标 (${num(s.robot.map.x)}, ${num(s.robot.map.y)})` : '';

  const p = s.process || {};
  const items = [
    ['Gazebo', p.gazebo], ['ROS 2', p.ros], ['Nav2', p.nav2], ['视觉', p.vision],
  ];
  el.conns.innerHTML = items.map(([name, on]) =>
    `<span class="conn ${on ? 'on' : ''}">${esc(name)}</span>`).join('') +
    `<span class="conn ${s.run && s.run.active ? 'on' : ''}">${s.run && s.run.active ? '巡检 LIVE' : '巡检 IDLE'}</span>`;

  el.start.disabled = actionBusy || !!(s.run && s.run.active) || !!(p.gazebo || p.launcher || p.nav2 || p.mapping);
  el.stop.disabled = actionBusy || !(s.run && s.run.active) || !!(s.run && s.run.stop_requested);
  el.refresh.disabled = actionBusy || !(s.run && s.run.id);
}

/* --------------------------------------------------------------------- map */
function mapPoint(s, x, y) {
  const mm = s.map || {};
  const W = mm.width || 162, H = mm.height || 122;
  const res = mm.resolution || 0.05;
  const ox = (mm.origin && mm.origin[0] != null) ? mm.origin[0] : -1.447;
  const oy = (mm.origin && mm.origin[1] != null) ? mm.origin[1] : -3.079;
  return [(x - ox) / res, H - (y - oy) / res];
}
function svgNode(tag, attrs, text) {
  const n = document.createElementNS(NS, tag);
  for (const k in attrs) n.setAttribute(k, attrs[k]);
  if (text != null) n.textContent = text;
  return n;
}

function renderMap(s) {
  const mm = s.map || {};
  const W = mm.width || 162, H = mm.height || 122;
  el.mapSvg.setAttribute('viewBox', `0 0 ${W} ${H}`);
  el.mapMeta.textContent = mm.resolution
    ? `SLAM 地图 ${W}×${H} @ ${mm.resolution} m · map = world + (${mm.offset[0]}, ${mm.offset[1]})`
    : '真实 SLAM 地图';

  const gRoute = $('#g-route'), gTrail = $('#g-trail');
  const gGoal = $('#g-goal'), gSt = $('#g-stations'), gRobot = $('#g-robot');
  [gRoute, gTrail, gGoal, gSt, gRobot].forEach((g) => { g.innerHTML = ''; });

  // planned patrol route HOME -> obs_R1 -> obs_R2 -> HOME
  if (route && route.stations && route.stations.length) {
    const pts = [];
    const home = (route.home && route.home.map) || [0, 0];
    pts.push(mapPoint(s, home[0], home[1]));
    route.stations.forEach((st) => pts.push(mapPoint(s, st.map[0], st.map[1])));
    pts.push(mapPoint(s, home[0], home[1]));
    gRoute.appendChild(svgNode('polyline', {
      points: pts.map((q) => q[0].toFixed(1) + ',' + q[1].toFixed(1)).join(' '),
      fill: 'none', stroke: '#8fb6c9', 'stroke-width': 0.7,
      'stroke-dasharray': '2.2 1.6', 'stroke-linecap': 'round',
    }));
  }

  // walked trail (AMCL map->base_footprint trace of this run)
  if (s.trail && s.trail.length > 1) {
    const pts = s.trail.map(([x, y]) => mapPoint(s, x, y));
    gTrail.appendChild(svgNode('polyline', {
      points: pts.map((q) => q[0].toFixed(1) + ',' + q[1].toFixed(1)).join(' '),
      fill: 'none', stroke: '#0a8f87', 'stroke-width': 1.05,
      'stroke-linejoin': 'round', 'stroke-linecap': 'round', opacity: 0.9,
    }));
  }

  // current navigation goal
  if (s.nav && s.nav.goal) {
    const [gx, gy] = mapPoint(s, s.nav.goal[0], s.nav.goal[1]);
    gGoal.appendChild(svgNode('circle', {
      cx: gx, cy: gy, r: 4.6, fill: 'none', stroke: '#c9451f',
      'stroke-width': 0.9, 'stroke-dasharray': '1.6 1.2',
    }));
    gGoal.appendChild(svgNode('path', {
      d: `M${gx - 2.6},${gy}H${gx + 2.6}M${gx},${gy - 2.6}V${gy + 2.6}`,
      stroke: '#c9451f', 'stroke-width': 0.9,
    }));
  }

  // HOME + observation stations
  const statusOf = {};
  ((s.mission && s.mission.stations) || []).forEach((st) => { statusOf[st.station] = st.status; });
  if (route) {
    const home = (route.home && route.home.map) || [0, 0];
    const [hx, hy] = mapPoint(s, home[0], home[1]);
    gSt.appendChild(svgNode('rect', {
      x: hx - 2.6, y: hy - 2.6, width: 5.2, height: 5.2, rx: 0.8,
      fill: '#fff6e9', stroke: '#b98b2d', 'stroke-width': 0.9,
    }));
    gSt.appendChild(svgNode('text', { x: hx + 4, y: hy + 1.6 }, 'HOME'));
    (route.stations || []).forEach((st) => {
      const [sx, sy] = mapPoint(s, st.map[0], st.map[1]);
      const done = statusOf[st.name] === 4;
      gSt.appendChild(svgNode('circle', {
        cx: sx, cy: sy, r: 3.4,
        fill: done ? '#087f78' : '#fff', stroke: '#3768b9', 'stroke-width': 0.9,
      }));
      gSt.appendChild(svgNode('text', { x: sx + 4.2, y: sy - 2.2 }, st.name));
      (st.slots || []).slice(0, 1).forEach(() => {});
    });
  }

  // robot + heading
  if (s.robot && s.robot.map) {
    const [rx, ry] = mapPoint(s, s.robot.map.x, s.robot.map.y);
    const deg = -(s.robot.map.yaw || 0) * 180 / Math.PI;
    const g = svgNode('g', { transform: `translate(${rx.toFixed(2)},${ry.toFixed(2)}) rotate(${deg.toFixed(1)})` });
    g.appendChild(svgNode('polygon', {
      points: '5.6,0 -3.8,3.3 -2.0,0 -3.8,-3.3',
      fill: '#e4572e', stroke: '#8d3418', 'stroke-width': 0.5, 'stroke-linejoin': 'round',
    }));
    g.appendChild(svgNode('circle', { cx: 0, cy: 0, r: 5.6, fill: 'none', stroke: '#e4572e', 'stroke-width': 0.45, opacity: 0.55 }));
    gRobot.appendChild(g);
    el.mapPos.textContent = `map (${num(s.robot.map.x)}, ${num(s.robot.map.y)}) · yaw ${num(s.robot.map.yaw * 180 / Math.PI, 1)}°`;
  } else {
    el.mapPos.textContent = '机器人位置：—';
  }
}

/* ------------------------------------------------------------------ camera */
function camTick() {
  const now = Date.now();
  if (camBusy && now - camReqAt < 3000) return;   // previous request still pending
  camBusy = true;
  camReqAt = now;
  el.cam.src = '/api/camera/latest.jpg?t=' + now;
}

function renderCamera(s) {
  const v = s.vision || { connected: false };
  const on = !!v.connected;
  el.camState.textContent = on ? '视觉 LIVE' : '视觉未连接';
  el.camState.dataset.s = on ? 'RUNNING' : 'OFF';
  el.camOverlay.hidden = on;
  el.camOverlay.textContent = on ? '' : '视觉未连接（Gazebo 相机 / 视觉节点未运行）';

  if (on) {
    // Poll the vision node's latest processed JPEG (real Gazebo frame with the
    // ArUco overlay).  A short-poll keeps the view live without holding a
    // long-lived MJPEG connection, which proved fragile across the WSL proxy.
    if (!camTimer) {
      camTimer = setInterval(camTick, 300);
      camTick();
    }
  } else if (camTimer) {
    clearInterval(camTimer);
    camTimer = null;
    el.cam.removeAttribute('src');
    camBusy = false;
  }

  const fr = v.frames || {};
  el.fFrames.textContent = fr.processed != null
    ? `接收 ${fr.received != null ? fr.received : '—'} · 处理 ${fr.processed}`
    : (on ? '等待状态' : '—');
  if (on && fr.processed != null) {
    if (lastProcessed != null && fr.processed > lastProcessed) lastVisionText = '实时处理中';
    else if (lastProcessed != null) lastVisionText = '等待新帧';
    else lastVisionText = '已连接';
    lastProcessed = fr.processed;
  } else {
    lastProcessed = null;
    lastVisionText = '未连接';
  }
  el.fVproc.textContent = lastVisionText + (v.sim_stamp != null ? ` · sim ${num(v.sim_stamp, 1)} s` : '');
  el.camSim.textContent = v.sim_stamp != null ? `sim ${num(v.sim_stamp, 1)} s` : 'sim —';
  el.camCounts.textContent = on
    ? `标记 ${v.markers != null ? v.markers : 0} · 货箱框 ${v.detections != null ? v.detections : 0} · 可判定 ${v.decidable != null ? v.decidable : 0}`
    : '—';
  el.fDetect.textContent = on
    ? `ArUco 标记 ${v.markers != null ? v.markers : 0} 个 · 检测框 ${v.detections != null ? v.detections : 0} 个 · 可判定货位 ${v.decidable != null ? v.decidable : 0}`
    : '—';
  const m = s.mission || {};
  el.fStation.textContent = m.current || '—';
}

/* --------------------------------------------------- mission manager (W2.60) */
const MGR_PHASE_S = {
  IDLE: 'OFF', RUNNING: 'RUNNING', PAUSED: 'PAUSED', RETURNING_HOME: 'RUNNING',
  COMPLETED: 'COMPLETED', INCOMPLETE: 'STOPPED', ABORTED_SAFE_HOME: 'FAILED',
  STOPPED: 'STOPPED', FAILED: 'FAILED',
};
const MGR_STATION_CLS = {
  DONE: 'OCCUPIED', SKIPPED_DONE: 'OCCUPIED', FAILED_NAV: 'UNKNOWN',
  OBS_DEGRADED: 'UNKNOWN', CANCELED: 'STOPPED', FAILED: 'UNKNOWN',
};

function renderManager(s) {
  const m = s.manager;
  if (!m) {
    el.mgrPhase.textContent = '无管理器数据';
    el.mgrPhase.dataset.s = 'OFF';
    el.mgrRetries.textContent = '—';
    el.mgrConsec.textContent = '—';
    el.mgrVrestart.textContent = '—';
    el.mgrRecovery.textContent = '—';
    el.mgrStations.innerHTML = '<p class="empty">该运行没有任务管理器检查点（W2.57 历史运行或尚未开始）</p>';
    el.mgrFaults.hidden = true;
    el.mgrCkpt.textContent = '检查点 —';
    el.mgrResumeHint.textContent = '';
    el.pause.disabled = true;
    el.resume.disabled = true;
    return;
  }
  el.mgrPhase.textContent = m.phase_zh || m.phase || '—';
  el.mgrPhase.dataset.s = MGR_PHASE_S[m.phase] || 'OFF';
  el.mgrPhase.title = m.journal_recent && m.journal_recent.length
    ? `最近事件：${m.journal_recent[m.journal_recent.length - 1].event}` : '';

  el.mgrRetries.textContent = m.retries_total != null ? m.retries_total : '—';
  el.mgrConsec.textContent = m.max_consecutive != null
    ? `${m.consecutive_failures != null ? m.consecutive_failures : 0} / ${m.max_consecutive}`
    : '—';
  el.mgrConsec.title = m.breaker_tripped ? '已触发熔断：停止巡检并安全返回 HOME' : '';
  el.mgrVrestart.textContent = m.vision_restart_requests != null ? m.vision_restart_requests : '—';
  const rec = m.recovery || {};
  el.mgrRecovery.textContent = rec.state && rec.state !== 'NONE'
    ? (rec.state_zh || rec.state) + (rec.station ? ` · ${rec.station}` : '')
    : '正常';
  el.mgrRecovery.title = rec.note || '';

  el.mgrStations.innerHTML = (m.stations || []).map((st) => {
    const cls = MGR_STATION_CLS[st.state] || (st.completed ? 'OCCUPIED' : 'UNKNOWN');
    const nav = st.nav_attempts || 0;
    const obs = st.obs_attempts || 0;
    const retryBits = [];
    if (nav > 1) retryBits.push(`导航重试 ${nav - 1}`);
    if (obs > 1) retryBits.push(`观察重试 ${obs - 1}`);
    return `<div class="mgr-station ${esc(cls)}">
      <div class="mgr-station-top"><span class="mgr-station-id">${esc(st.station)}</span>
        <span class="state ${esc(cls)}">${esc(st.state_zh || st.state || '—')}</span></div>
      <div class="mgr-station-mid">
        <span>导航 <b>${nav}</b> 次</span><span>观察 <b>${obs}</b> 次</span>
        ${retryBits.length ? `<span class="warn">${esc(retryBits.join(' · '))}</span>` : ''}
      </div>
      ${st.last_fault ? `<div class="slot-note alert">最近故障：${esc(st.last_fault.kind)} ${esc(st.last_fault.reason)}</div>` : ''}
    </div>`;
  }).join('') || '<p class="empty">暂无观察位记录</p>';

  const faults = (m.faults || []).slice(-6).reverse();
  if (faults.length) {
    el.mgrFaults.hidden = false;
    el.mgrFaults.innerHTML = '<div class="mgr-fault-head">故障与恢复记录（最近 6 条）</div>'
      + faults.map((f) => `<div class="mgr-fault">
        <span class="mgr-fault-kind">${esc(f.kind_zh || f.kind)}</span>
        <span class="mgr-fault-station">${esc(f.station || '—')}</span>
        <span class="mgr-fault-reason">${esc(f.reason_zh || f.reason || '')}</span>
        <span class="mgr-fault-att">第 ${f.attempt != null ? f.attempt : '—'} 次</span>
      </div>`).join('');
  } else {
    el.mgrFaults.hidden = true;
  }

  el.mgrCkpt.textContent = '检查点 ' + (m.checkpoint_updated_at
    ? hhmmss(m.checkpoint_updated_at) : '—')
    + ` · 已完成 ${(m.completed || []).length}/${(m.stations || []).length}`;
  const missing = (m.stations || []).filter((x) => !x.completed).map((x) => x.station);
  el.mgrResumeHint.textContent = (!m.stop_flag && m.resumable && missing.length)
    ? `可续跑：未完成 ${missing.join(' / ')}` : '';

  const busy = actionBusy || !(s.run && s.run.active);
  el.pause.disabled = busy || !!(s.run && s.run.stop_requested);
  el.pause.textContent = m.pause_flag ? '恢复巡检' : '暂停巡检';
  el.pause.dataset.paused = m.pause_flag ? '1' : '';
  el.resume.disabled = actionBusy || !!(s.run && s.run.active) || !m.resumable;
}

async function togglePause() {
  const paused = !!(state && state.manager && state.manager.pause_flag);
  actionBusy = true;
  renderStatus(state || { process: {}, run: {} });
  try {
    const r = await postJSON('/api/mission/pause', { paused: !paused });
    notify(!paused ? '已请求暂停巡检（当前 Nav2 目标将取消）' : '已请求恢复巡检', 'ok');
    setTimeout(tick, 800);
  } catch (e) {
    notify('暂停/恢复失败：' + e.message, 'err');
  } finally {
    actionBusy = false;
  }
}

async function resumeMission() {
  const rid = state && state.run && state.run.id;
  if (!rid) { notify('没有可续跑的运行', 'err'); return; }
  if (!window.confirm(`确认续跑 ${rid}？\n已完成（DONE）的观察位会跳过，只执行未完成的站点。`)) return;
  actionBusy = true;
  try {
    const r = await postJSON('/api/mission/resume', { run_id: rid });
    notify(`已请求续跑：${r.run_id}`, 'ok');
    logRunId = null; logSince = 0;
    setTimeout(tick, 1500);
  } catch (e) {
    notify('续跑失败：' + e.message, 'err');
  } finally {
    actionBusy = false;
  }
}

/* --------------------------------------------------------------- inventory */
function anomalySlots(inv) {
  const ids = new Set();
  (inv.anomalies || []).forEach((a) => {
    if (a.slot_id) ids.add(a.slot_id);
    if (a.observed_slot) ids.add(a.observed_slot);
    if (a.plan_slot) ids.add(a.plan_slot);
  });
  return ids;
}
function anomalyText(a) {
  const t = ANOMALY_ZH[a.type] || a.type;
  if (a.type === 'WRONG_LOCATION') {
    return `<b>${esc(t)}</b> ${esc(a.object_id)}：应在 ${esc(a.plan_slot)}，实际在 ${esc(a.observed_slot)}`;
  }
  if (a.type === 'OCCUPANCY_MISMATCH') {
    return `<b>${esc(t)}</b> ${esc(a.slot_id)}：计划 ${esc(a.plan_state)}，观测 ${esc(a.observed_state)}` +
      (a.observed_object_id ? `（${esc(a.observed_object_id)}）` : '');
  }
  if (a.type === 'UNEXPECTED_ITEM') {
    return `<b>${esc(t)}</b> ${esc(a.object_id)} @ ${esc(a.slot_id)}（不在计划中）`;
  }
  if (a.type === 'MISSING_ITEM') {
    return `<b>${esc(t)}</b> ${esc(a.object_id)}：计划在 ${esc(a.plan_slot)}，未观测到`;
  }
  return `<b>${esc(t)}</b> ${esc(JSON.stringify(a))}`;
}

function renderInventory(s) {
  const inv = s.inventory;
  if (!inv || !inv.slots || !inv.slots.length) {
    el.invCounts.innerHTML = '<div><span>数据</span><strong>—</strong></div>';
    el.invSlots.innerHTML = s.run && s.run.active
      ? '<p class="empty">巡检进行中，库存结果将在任务结束后自动生成（可随时点“刷新库存”按当前视觉记录重算）</p>'
      : '<p class="empty">暂无库存数据（完成一次巡检后自动生成）</p>';
    el.invAnomalies.hidden = true;
    return;
  }
  const c = inv.counts || {};
  el.invCounts.innerHTML = [
    ['占用 OCCUPIED', c.OCCUPIED, 'good'],
    ['空位 EMPTY', c.EMPTY, ''],
    ['未知 UNKNOWN', c.UNKNOWN, (c.UNKNOWN ? 'warn' : '')],
    ['证据帧', inv.frames_used, ''],
  ].map(([label, val, cls]) =>
    `<div><span>${label}</span><strong class="${cls}">${val == null ? '—' : val}</strong></div>`).join('');

  const flagged = anomalySlots(inv);
  el.invSlots.innerHTML = inv.slots.map((sl) => {
    const st = sl.state || 'UNKNOWN';
    const alert = flagged.has(sl.slot_id);
    const bits = [];
    if (sl.object_id) bits.push(`<span>货物 <b>${esc(sl.object_id)}</b>${sl.sku_id ? ` · ${esc(sl.sku_id)}` : ''}</span>`);
    else if (sl.sku_id) bits.push(`<span>SKU <b>${esc(sl.sku_id)}</b></span>`);
    bits.push(`<span>最近观测 <b>${sim(sl.last_seen_sim)}</b></span>`);
    bits.push(`<span>证据 <b>${sl.frames_decidable != null ? sl.frames_decidable : '—'}</b> 帧</span>`);
    let note = '';
    if (st === 'UNKNOWN' && sl.unknown_reason) {
      note = `<div class="slot-note">UNKNOWN：${esc(REASON_ZH[sl.unknown_reason] || sl.unknown_reason)}</div>`;
    }
    if (alert) {
      const mine = (inv.anomalies || []).filter((a) =>
        a.slot_id === sl.slot_id || a.observed_slot === sl.slot_id || a.plan_slot === sl.slot_id);
      note += mine.map((a) => `<div class="slot-note alert">${anomalyText(a)}</div>`).join('');
    }
    return `<div class="slot ${esc(st)} ${alert ? 'alert' : ''}">
      <div class="slot-top"><span class="slot-id">${esc(sl.slot_id)}</span>
        <span class="state ${esc(st)}">${esc(st)}</span></div>
      <div class="slot-mid">${bits.join('')}</div>${note}</div>`;
  }).join('');

  const an = inv.anomalies || [];
  if (an.length) {
    el.invAnomalies.hidden = false;
    el.invAnomalies.innerHTML = an.map((a) => `<div class="anomaly">${anomalyText(a)}</div>`).join('');
  } else if (inv.counts) {
    el.invAnomalies.hidden = false;
    el.invAnomalies.innerHTML = '<div class="anomaly-ok">未发现异常（观测结果与参考计划一致）</div>';
  } else {
    el.invAnomalies.hidden = true;
  }
  el.invCounts.title = `来源：${inv.source === 'refresh' ? '控制台刷新的真实视觉记录' : '运行目录 inventory.json'} · run ${inv.run_id}`;
}

const RUN_STATE_ZH = { COMPLETED: 'COMPLETED', STOPPED: 'STOPPED（操作员停止）', ERROR: 'ERROR', FAILED: 'FAILED' };
function stateCls(st) {
  return st === 'COMPLETED' ? 'OCCUPIED' : st === 'STOPPED' ? 'STOPPED' : 'UNKNOWN';
}

function renderLastRun(s) {
  const r = s.last_run;
  if (!r) {
    el.lastRun.innerHTML = '<p class="empty">暂无运行记录</p>';
    return;
  }
  const ev = r.eval || {};
  const c = r.counts || {};
  el.lastRun.innerHTML = `
    <div class="lr-head"><span class="state ${stateCls(r.state)}">${esc(RUN_STATE_ZH[r.state] || r.state || '—')}</span>
      <span class="small">${esc(r.scenario || '')}</span></div>
    <div class="lr-id">${esc(r.id)}</div>
    <div class="lr-line"><span>用时</span><b>${num(r.duration_sim_s, 1)} s（sim）</b></div>
    <div class="lr-line"><span>库存</span><b>占用 ${c.OCCUPIED != null ? c.OCCUPIED : '—'} · 空 ${c.EMPTY != null ? c.EMPTY : '—'} · 未知 ${c.UNKNOWN != null ? c.UNKNOWN : '—'}</b></div>
    <div class="lr-line"><span>状态 / 身份</span><b>${ev.states_correct_vs_gt != null ? ev.states_correct_vs_gt : '—'}/${(c.OCCUPIED || 0) + (c.EMPTY || 0) + (c.UNKNOWN || 0)} · ${ev.identity_correct != null ? ev.identity_correct : '—'}/${ev.gt_occupied != null ? ev.gt_occupied : '—'}</b></div>
    <div class="lr-line"><span>异常</span><b class="${(r.anomalies || []).length ? 'bad' : 'good'}">${(r.anomalies || []).length} 项</b></div>
    <div class="lr-line"><span>AMCL vs GT</span><b>平均 ${r.amcl && r.amcl.mean_xy_m != null ? (r.amcl.mean_xy_m * 100).toFixed(1) + ' cm' : '—'}</b></div>
    ${s.run && s.run.id === r.id && s.run.stop_requested
      ? '<div class="lr-line"><span>停止</span><b class="warn">本次由控制台安全停止</b></div>' : ''}`;
}

/* -------------------------------------------------------------------- log */
function appendLog(items) {
  if (!items.length) return;
  const nearBottom = el.log.scrollHeight - el.log.scrollTop - el.log.clientHeight < 40;
  if (el.log.querySelector('.empty')) el.log.innerHTML = '';
  const frag = document.createDocumentFragment();
  items.forEach((it) => {
    const row = document.createElement('div');
    row.className = 'entry ' + (it.kind || '');
    const t = document.createElement('time'); t.textContent = it.t || '';
    const k = document.createElement('span'); k.className = 'kind';
    k.textContent = it.kind === 'console' ? '控制台' : it.kind === 'system' ? '系统'
      : it.kind === 'mission-bad' ? '任务!' : it.kind === 'mission-ok' ? '任务✓' : '任务';
    const x = document.createElement('span'); x.className = 'text'; x.textContent = it.text;
    row.append(t, k, x);
    frag.appendChild(row);
  });
  el.log.appendChild(frag);
  while (el.log.childElementCount > 350) el.log.removeChild(el.log.firstElementChild);
  if (nearBottom) el.log.scrollTop = el.log.scrollHeight;
}

async function pollLog(runId) {
  el.logRun.textContent = runId ? ('run ' + runId) : '无活动运行';
  if (!runId) {
    if (logRunId !== null) { logRunId = null; logSince = 0; el.log.innerHTML = '<p class="empty">等待任务…</p>'; }
    return;
  }
  if (runId !== logRunId) {
    logRunId = runId;
    logSince = 0;
    el.log.innerHTML = '<p class="empty">加载任务日志…</p>';
  }
  const r = await getJSON(`/api/log?run=${encodeURIComponent(runId)}&since=${logSince}`);
  appendLog(r.items || []);
  logSince = r.next || logSince;
}

/* ------------------------------------------------------------------ modal */
async function openRuns() {
  el.modal.hidden = false;
  el.runDetail.innerHTML = '<p class="empty">加载中…</p>';
  try {
    const data = await getJSON('/api/runs');
    lastRuns = data.runs || [];
    if (!lastRuns.length) {
      el.runSelect.innerHTML = '<option>无运行记录</option>';
      el.runDetail.innerHTML = '<p class="empty">尚无运行记录</p>';
      return;
    }
    el.runSelect.innerHTML = lastRuns.map((r, i) =>
      `<option value="${i}">${esc(r.id)} · ${esc(r.state || '?')} · ${esc(r.scenario || '')}</option>`).join('');
    await loadRunDetail(0);
  } catch (e) {
    el.runDetail.innerHTML = `<p class="empty">加载失败：${esc(e.message)}</p>`;
  }
}
async function loadRunDetail(i) {
  const r = lastRuns[i];
  if (!r) return;
  el.runDetail.innerHTML = '<p class="empty">加载中…</p>';
  try {
    const d = await getJSON('/api/run?id=' + encodeURIComponent(r.id));
    renderRunDetail(d);
  } catch (e) {
    el.runDetail.innerHTML = `<p class="empty">加载失败：${esc(e.message)}</p>`;
  }
}
function renderRunDetail(d) {
  const s = d.summary || {};
  const p = d.patrol || {};
  const inv = d.inventory || {};
  const ev = (d.evaluation && d.evaluation.summary) || {};
  const ae = (d.amcl && d.amcl.summary) || {};
  const xy = ae.xy_m || {};
  const fit = (d.amcl && d.amcl.path_fit) || {};
  const t = fit.t || [null, null];
  const st = p.stations || [];
  const rows = st.map((x) => {
    const n = x.nav || {};
    return `<tr><td>${esc(x.station)}</td><td>${esc(NAV_STATUS_ZH[n.status] || n.status || '—')}</td>
      <td>${num(n.dur_sim_s, 1)} s</td><td>${n.recoveries != null ? n.recoveries : '—'}</td></tr>`;
  }).join('');
  const hl = (p.home_leg || {}).nav || {};
  const slotRows = (inv.slots || []).map((x) => `<tr><td>${esc(x.slot_id)}</td>
    <td>${esc(x.state)}</td><td>${esc(x.object_id || '—')}</td>
    <td>${x.frames_decidable != null ? x.frames_decidable : '—'}</td>
    <td>${esc(x.unknown_reason ? (REASON_ZH[x.unknown_reason] || x.unknown_reason) : '')}</td></tr>`).join('');
  const anomalies = (inv.anomalies || []).length
    ? inv.anomalies.map((a) => `<div class="anomaly">${anomalyText(a)}</div>`).join('')
    : '<div class="anomaly-ok">未发现异常</div>';
  el.runDetail.innerHTML = `<div class="rd">
    <h3>运行概况</h3>
    <dl class="kv">
      <dt>运行 ID</dt><dd>${esc(s.id)}</dd>
      <dt>场景</dt><dd>${esc(s.scenario || '—')}</dd>
      <dt>状态</dt><dd class="${s.state === 'COMPLETED' ? 'good' : s.state === 'STOPPED' ? 'warn' : 'bad'}">${esc(RUN_STATE_ZH[s.state] || s.state || '—')}${s.error ? ' · ' + esc(s.error) : ''}</dd>
      <dt>用时</dt><dd>${num(s.duration_sim_s, 1)} s（sim）</dd>
      <dt>结束时间</dt><dd>${hhmmss(s.ended_at)}</dd>
      <dt>运行目录</dt><dd>${esc(d.dir || s.id)}</dd>
    </dl>
    <h3>巡检站点</h3>
    <table><thead><tr><th>站点</th><th>Nav2 结果</th><th>用时</th><th>恢复次数</th></tr></thead>
      <tbody>${rows}<tr><td>HOME</td><td>${esc(NAV_STATUS_ZH[hl.status] || hl.status || '—')}</td>
      <td>${num(hl.dur_sim_s, 1)} s</td><td>${hl.recoveries != null ? hl.recoveries : '—'}</td></tr></tbody></table>
    <h3>库存观测结果</h3>
    <table><thead><tr><th>货位</th><th>状态</th><th>货物</th><th>可判定帧</th><th>备注</th></tr></thead>
      <tbody>${slotRows}</tbody></table>
    <h3>异常</h3>${anomalies}
    <h3>GT 对照</h3>
    <dl class="kv">
      <dt>状态正确</dt><dd>${ev.states_correct_vs_gt != null ? ev.states_correct_vs_gt : '—'} / ${(inv.slots || []).length}（准确率 ${ev.state_accuracy_vs_gt != null ? (ev.state_accuracy_vs_gt * 100).toFixed(1) + '%' : '—'}）</dd>
      <dt>其中弃权</dt><dd>${ev.abstain != null ? ev.abstain : '—'} 项（场景预期弃权 ${ev.abstain_as_expected != null ? ev.abstain_as_expected : '—'} 项；已判定准确率 ${ev.state_accuracy_vs_gt_core != null ? (ev.state_accuracy_vs_gt_core * 100).toFixed(1) + '%' : '—'}）</dd>
      <dt>身份正确</dt><dd>${ev.identity_correct != null ? ev.identity_correct : '—'} / ${ev.gt_occupied != null ? ev.gt_occupied : (inv.slots || []).filter((x) => x.state === 'OCCUPIED').length}（准确率 ${ev.identity_accuracy != null ? (ev.identity_accuracy * 100).toFixed(1) + '%' : '—'}）</dd>
      <dt>误判为空</dt><dd class="${ev.false_empty_critical ? 'bad' : 'good'}">${ev.false_empty_critical != null ? ev.false_empty_critical : '—'}</dd>
      <dt>异常符合预期</dt><dd>${ev.anomalies_as_expected == null ? '—' : (ev.anomalies_as_expected ? '是' : '否')}</dd>
    </dl>
    <h3>定位（AMCL vs Gazebo GT）</h3>
    <dl class="kv">
      <dt>位置误差 平均</dt><dd>${xy.mean != null ? (xy.mean * 100).toFixed(1) + ' cm' : '—'}</dd>
      <dt>中位 / p95 / 最大</dt><dd>${xy.median != null ? (xy.median * 100).toFixed(1) : '—'} / ${xy.p95 != null ? (xy.p95 * 100).toFixed(1) : '—'} / ${xy.max != null ? (xy.max * 100).toFixed(1) : '—'} cm</dd>
      <dt>全路径拟合平移</dt><dd>t = (${t[0] != null ? t[0].toFixed(3) : '—'}, ${t[1] != null ? t[1].toFixed(3) : '—'}) m · θ ${fit.theta_deg != null ? fit.theta_deg.toFixed(2) + '°' : '—'}</dd>
      <dt>样本</dt><dd>${ae.xy_m && xy.n != null ? xy.n : '—'} 对</dd>
    </dl>
    <p class="path">数据来源：运行目录中的 patrol/summary.json、inventory.json、evaluation.json、amcl_eval.json（GT 独立记录，不参与识别）。</p>
  </div>`;
}

/* ------------------------------------------------------------------ actions */
async function startMission() {
  const scn = el.scenario.value;
  actionBusy = true; renderStatus(state || { process: {}, run: {} });
  try {
    const r = await postJSON('/api/mission/start', { scenario: scn });
    logRunId = null; logSince = 0;
    notify(`已启动 ${scn} 自主巡检：${r.run_id}`, 'ok');
    setTimeout(tick, 1500);
  } catch (e) {
    notify('启动失败：' + e.message, 'err');
  } finally {
    actionBusy = false;
  }
}
async function stopMission() {
  if (!window.confirm('确认安全停止当前巡检？将使用现有分级清理（SIGINT → SIGTERM → SIGKILL）。')) return;
  actionBusy = true;
  try {
    await postJSON('/api/mission/stop', {});
    notify('已请求安全停止，等待分级收栈…', 'ok');
  } catch (e) {
    notify('停止失败：' + e.message, 'err');
  } finally {
    actionBusy = false;
  }
}
async function refreshInventory() {
  actionBusy = true;
  el.refresh.disabled = true;
  try {
    const r = await postJSON('/api/inventory/refresh', {});
    const c = (r.inventory && r.inventory.counts) || {};
    const n = (r.inventory && r.inventory.anomalies || []).length;
    notify(`库存已按真实视觉记录重算：占用 ${c.OCCUPIED} / 空 ${c.EMPTY} / 未知 ${c.UNKNOWN}，异常 ${n} 项`, 'ok');
    tick();
  } catch (e) {
    notify('刷新失败：' + e.message, 'err');
  } finally {
    actionBusy = false;
  }
}

/* -------------------------------------------------------------------- loop */
async function tick() {
  try {
    const s = await getJSON('/api/state');
    state = s;
    renderStatus(s);
    renderMap(s);
    renderCamera(s);
    renderManager(s);
    renderInventory(s);
    renderLastRun(s);
    await pollLog(s.run && s.run.id);
  } catch (e) {
    el.stSystem.textContent = '控制台连接中断';
    el.stSystem.dataset.s = 'FAILED';
  }
}

async function init() {
  try { route = await getJSON('/api/route'); } catch (e) { route = null; }
  el.mapImg.addEventListener('error', () => { el.mapError.hidden = false; });
  el.mapImg.addEventListener('load', () => { el.mapError.hidden = true; });
  if (el.mapImg.complete && el.mapImg.naturalWidth === 0) el.mapError.hidden = false;

  el.cam.addEventListener('load', () => { camBusy = false; });
  el.cam.addEventListener('error', () => { camBusy = false; });

  el.scenario.addEventListener('change', () => {
    el.start.textContent = `启动 ${el.scenario.value} 自主巡检`;
  });
  el.start.addEventListener('click', startMission);
  el.stop.addEventListener('click', stopMission);
  el.pause.addEventListener('click', togglePause);
  el.resume.addEventListener('click', resumeMission);
  el.refresh.addEventListener('click', refreshInventory);
  el.lastBtn.addEventListener('click', openRuns);
  el.modalClose.addEventListener('click', () => { el.modal.hidden = true; });
  el.modal.addEventListener('click', (e) => { if (e.target === el.modal) el.modal.hidden = true; });
  el.runSelect.addEventListener('change', () => loadRunDetail(Number(el.runSelect.value)));

  await tick();
  setInterval(tick, 1200);
}

init();
