import { describeSlot, rackLabel } from "./static/rack-labels.js";

document.title = "仓储巡检工作台 · 单码候选";
const embedded = Boolean(document.getElementById("stop-button"));
const panel = document.getElementById("round-session") || document.createElement("section");
panel.id = "round-session";

function add(tag, text, parent = panel) {
  const node = document.createElement(tag);
  if (text) node.textContent = text;
  parent.append(node);
  return node;
}

if (embedded) {
  const top = document.getElementById("stop-button").closest("header");
  if (top) top.after(panel);
  else document.body.prepend(panel);
}
Object.assign(panel.style, {padding: "10px 16px", background: "#e8f3f2", color: "#102c35", borderBottom: "1px solid #a9ceca", zIndex: "1000"});
panel.setAttribute("aria-label", "巡检轮次");
void import("/defense-panel.js");
const controls = add("div");
Object.assign(controls.style, {display: "flex", gap: "10px", alignItems: "center", flexWrap: "wrap"});
const message = add("strong", "", controls);
message.setAttribute("role", "status");
const select = add("select", "", controls);
select.setAttribute("aria-label", "下一轮场景");
const scenes = {"qr": "标准正确摆放", "qr-anomaly": "错色预设", "qr-backup": "视野遮挡预设", "qr-random": "轻量随机", "stock": "编辑下一轮货位"};
for (const [id, label] of Object.entries(scenes)) add("option", label, select).value = id;
const seed = add("input", "", controls);
Object.assign(seed, {type: "number", min: "0", max: "4294967295", step: "1", placeholder: "种子（可选）", hidden: true});
seed.setAttribute("aria-label", "随机种子");
const stockControls = add("span", "", controls);
stockControls.hidden = true;
const stockSlot = add("select", "", stockControls);
stockSlot.setAttribute("aria-label", "要编辑的货位");
const stockBox = add("select", "", stockControls);
stockBox.setAttribute("aria-label", "移入或移出货箱");
let stockLoaded = false;
async function updateSceneOptions() {
  seed.hidden = select.hidden || select.value !== "qr-random";
  stockControls.hidden = select.hidden || select.value !== "stock";
  if (stockControls.hidden || stockLoaded) return;
  stockLoaded = true;
  let catalog;
  try { catalog = await request("/api/round/catalog"); }
  catch (error) { stockLoaded = false; throw error; }
  const unknownSlots = [];
  for (const slot of catalog.slots) {
    const label = describeSlot(slot);
    if (label) add("option", label, stockSlot).value = slot;
    else unknownSlots.push(slot);
  }
  if (unknownSlots.length) technicalDetails(stockControls, [["未识别的货位编号", unknownSlots.join("、")]]);
  add("option", "移出货箱", stockBox).value = "";
  for (const [id, row] of Object.entries(catalog.bins)) {
    add("option", `移入或替换为 ${id} ${row.name}`, stockBox).value = id;
  }
  add("small", "只改下一轮实际摆放，预期台账保留。", stockControls);
}
select.onchange = () => updateSceneOptions().catch(error => { priorMessage = error.message; });
const next = add("button", "开启下一轮", controls);
next.id = "next-round";
next.className = "btn-primary";
const stop = add("button", "STOP · 安全收栈", controls);
stop.className = "btn-stop";
const history = add("details");
add("summary", "观测台账与历史报告", history);
const stock = document.getElementById("rail-page-stock");
if (stock) {
  const historyShortcut = add("button", "查看历史轮次与报告", stock);
  historyShortcut.type = "button";
  historyShortcut.onclick = () => {
    history.open = true;
    history.scrollIntoView({block: "nearest"});
    history.querySelector("summary").focus();
  };
}
const ledger = add("div", "", history);
ledger.className = "defense-ledger";
const summary = add("div");
summary.className = "round-metrics";
summary.hidden = true;
let view, pageRun, liveStatus, receiptKey, lastHistory = 0, pending = false, priorMessage = "";
window.addEventListener("warehouse-status", event => { liveStatus = event.detail; });
const done = new Set(["COMPLETED", "INCOMPLETE", "FAILED", "STOPPED", "ABORTED_SAFE_HOME"]);

async function request(path, payload) {
  const response = await fetch(path, {cache: "no-store", signal: AbortSignal.timeout(path.includes("/slots/") ? 35000 : 5000),
    ...(payload && {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(payload)})});
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
  return data;
}

function link(parent, text, href) {
  const node = add("a", text, parent);
  node.href = href;
  node.target = "_blank";
  node.rel = "noopener";
  node.style.color = "#086360";
  node.style.marginRight = "12px";
}

const localTime = new Intl.DateTimeFormat("zh-CN", {
  timeZone: "Asia/Shanghai", dateStyle: "short", timeStyle: "medium"
});
const safety = {
  RESTFUL_WITHOUT_OWNER: "已停稳并释放控制权", STOPPED_SETTLED: "STOP 已确认停稳",
  CONFIRMED: "已确认停稳", STOP_FAILED: "STOP 失败"
};
const taskStates = {COMPLETED: "正常完成", INCOMPLETE: "部分完成", FAILED: "失败", STOPPED: "已停止",
  ABORTED_SAFE_HOME: "中止后安全返航"};
const stationLabel = id => typeof id === "string" && id.startsWith("obs_") ? rackLabel(id.slice(4)) : null;
const publicStation = id => stationLabel(id) || "观察站未识别";
const publicSlot = id => describeSlot(id) || "位置未识别";
const dateLabel = value => {
  const date = new Date(value ?? NaN);
  return Number.isFinite(date.getTime()) ? localTime.format(date) : "时间未记录";
};
function resultText(task, closed) {
  const c = task.counts;
  const skipped = Object.entries(task.skipped || {}).map(([station, reason]) => `${publicStation(station)}（${reason}）`);
  return [
    taskStates[task.task_state] || task.task_state,
    `正确 ${c.correct} · 错误 ${c.wrong}${Number.isInteger(task.misplaced) ? `（错放 ${task.misplaced}）` : ""} · 空置 ${c.empty} · 待复核 ${c.abnormal} · 未观测 ${c.unobserved}`,
    `成功观察 ${task.arrived.map(publicStation).join("、") || "无"} · 跳过 ${skipped.join("、") || "无"}`,
    `HOME ${({HOME_REACHED: "已到达", HOME_UNREACHED: "未到达"})[task.home] || "未确认"}`,
    safety[task.safety] || "停稳未确认",
    closed === null ? "收栈待执行" : closed ? "已正常收栈" : "收栈未确认"
  ].join(" ｜ ");
}

function details(parent, label, populate) {
  const node = add("details", "", parent);
  add("summary", label, node);
  if (populate) node.addEventListener("toggle", async () => {
    if (!node.open || node.dataset.loaded) return;
    node.dataset.loaded = "true";
    const loading = add("p", "正在读取观测证据…", node);
    try { await populate(node); }
    catch (error) { add("p", error.message, node); delete node.dataset.loaded; }
    finally { loading.remove(); }
  });
  return node;
}

function technicalDetails(parent, fields) {
  const list = add("dl", "", details(parent, "技术详情"));
  list.className = "defense-slot-info";
  for (const [key, value] of fields) {
    if (value == null || value === "") continue;
    add("dt", key, list);
    add("dd", String(value), list);
  }
}

async function fillSlots(node, rid, task) {
  const prefix = `/api/round/${rid}`;
  const snapshot = await request(`${prefix}/slots/${task}`);
  if (!snapshot.slots.length) add("p", "任务没有可读取的货位观测。", node);
  for (const row of snapshot.slots) {
    const stamp = row.observation?.sim_time_s;
    const states = {OCCUPIED: "有货", EMPTY: "空置", UNKNOWN: "待确认", UNOBSERVED: "未观测"};
    const colors = {blue: "蓝色", yellow: "黄色", purple: "紫色", green: "绿色"};
    const reasons = {WRONG_COLOR: "箱体颜色与台账不一致", WRONG_SLOT: "货箱放错货位",
      WRONG_RACK: "货箱放错区域", QR_OCCLUDED: "二维码被遮挡", QR_UNREADABLE: "二维码未读出",
      QR_MISSING: "缺少二维码读数", QR_ARUCO_CONFLICT: "二维码与 ArUco 身份不一致",
      NOT_OBSERVED: "本任务未取得有效观测", DUPLICATE_QR: "发现重复二维码", DUPLICATE_MARKER: "同一货箱出现在多个货位", MARKER_CONFLICT: "同一货位出现不同货箱标记", MARKER_UNREADABLE: "未确认货箱标记"};
    const slot = details(node, `${publicSlot(row.slot_id)} · ${states[row.status] || row.status}${Number.isFinite(stamp) ? ` · 仿真 ${stamp.toFixed(1)} 秒` : ""}`, card => {
      const info = add("dl", "", card);
      info.className = "defense-slot-info";
      const checks = row.verification || {};
      const failure = [...new Set([...(checks.flags || []), row.reason].filter(Boolean))];
      const observedColor = checks.color || row.color?.name;
      for (const [key, value] of [
        ["货箱", checks.details?.name],
        ["实测颜色", colors[observedColor] || observedColor],
        ["预期颜色", checks.details?.expected_label],
        ["核验备注", failure.length ? failure.map(reason => reasons[reason] || reason).join("、")
          : checks.state === "MATCHED" ? "与台账一致" : null],
      ]) {
        if (!value) continue;
        add("dt", key, info);
        add("dd", value, info);
      }
      if (row.photo?.capture_id) {
        const image = add("img", "", card);
        image.alt = `${publicSlot(row.slot_id)}的现场照片`;
        image.style.maxWidth = "min(520px, 100%)";
        image.src = `${prefix}/photo/${task}?${new URLSearchParams({slot: row.slot_id, capture: row.photo.capture_id})}`;
      }
      technicalDetails(card, [
        ["货位编号", row.slot_id],
        ["货箱编号", row.recognition?.object_id],
        ["货箱身份", checks.identity],
        ["二维码", checks.qr_id],
        ["拍摄编号", row.photo?.capture_id],
      ]);
    });
    slot.dataset.slot = row.slot_id;
  }
}

function showHistory(records) {
  const key = JSON.stringify(records);
  if (key === receiptKey) return;
  receiptKey = key;
  const open = new Set([...ledger.querySelectorAll("details[open]")].map(node => node.dataset.key));
  ledger.replaceChildren();
  if (!records.length) add("p", "当前没有已保存的任务。", ledger);
  for (const round of records) {
    const prefix = `/api/round/${round.run_id}`;
    const scene = scenes[round.scene] || "场景未识别";
    const latestTask = round.tasks[0];
    const group = details(ledger, [round.archived ? "历史轮次" : "当前轮次", scene,
      latestTask ? dateLabel(latestTask.generated_at) : ""].filter(Boolean).join(" · "));
    group.dataset.key = round.run_id;
    group.open = open.has(round.run_id);
    if (round.report) link(group, "查看轮次报告", `${prefix}/report`);
    const sceneResult = round.scene_result;
    const edit = sceneResult?.edit;
    if (edit) add("p", `${publicSlot(edit.slot)} · ${edit.identity ? "放入货箱" : "移出货箱"}`, group);
    if (sceneResult?.seed != null) add("p", `随机种子 ${sceneResult.seed}`, group);
    technicalDetails(group, [
      ["运行编号", round.run_id],
      ["轮次编号", round.round_id],
      ["编辑货位编号", edit?.slot],
      ["移入货箱编号", edit?.identity],
      ["随机摆放变更", sceneResult?.changes?.length ? JSON.stringify(sceneResult.changes) : null],
    ]);
    for (const task of round.tasks) {
      const item = details(group, `${taskStates[task.task_state] || task.task_state} · ${dateLabel(task.generated_at)}`,
        node => fillSlots(node, round.run_id, task.task_id));
      item.dataset.key = task.task_id;
      item.open = open.has(task.task_id);
      add("p", resultText(task, round.clean_shutdown), item);
      link(item, "查看任务简报", `${prefix}/brief/${task.task_id}`);
      const unknownStations = [...new Set([...task.arrived, ...Object.keys(task.skipped || {})])]
        .filter(station => !stationLabel(station));
      technicalDetails(item, [
        ["任务编号", task.task_id],
        ["未识别的观察站编号", unknownStations.join("、")],
      ]);
    }
  }
}

// 换轮请求带当前 round_id。按钮防连点，后端仍核对轮次和任务终态。
next.onclick = async () => {
  if (pending || !view) return;
  if (!seed.hidden && !seed.reportValidity()) return;
  pending = next.disabled = true;
  try {
    const data = {round_id: view.round_id, scene: select.value};
    if (!seed.hidden && seed.value !== "") data.seed = Number(seed.value);
    if (select.value === "stock") {
      if (!stockLoaded || !describeSlot(stockSlot.value)) throw new Error("请先选择要调整的货位");
      data.edit = {slot: stockSlot.value, identity: stockBox.value || null};
    }
    await request("/api/round/next", data);
    priorMessage = "已提交换轮";
  } catch (error) {
    priorMessage = error.message;
  } finally {
    pending = next.disabled = false;
  }
};

stop.onclick = async () => {
  try {
    await request("/api/round/stop", {});
    stop.disabled = true;
    priorMessage = "STOP 已提交，等待安全收栈";
  } catch (error) {
    priorMessage = error.message;
  }
};

async function refresh() {
  try {
    view = await request("/api/round/session");
    if (embedded && !pageRun && view.state === "READY") pageRun = view.run_id;
    // 等新 run_id 已通过预检再刷新页面，地图和相机随新运行重新绑定。
    if (view.state === "READY" && (!embedded || (pageRun && pageRun !== view.run_id))) {
      location.reload();
      return;
    }
    const transitioning = view.state !== "READY";
    if (embedded) {
      Object.assign(panel.style, transitioning
        ? {position: "fixed", inset: "0", overflow: "auto"}
        : {position: "", inset: "", overflow: ""});
      for (const node of document.body.children) {
        if (node !== panel && !node.contains(panel) && node.tagName !== "SCRIPT") node.inert = transitioning;
      }
      if (transitioning) globalThis.speechSynthesis?.cancel();
    }
    const phase = view.state === "READY" ? (liveStatus?.patrol?.task_id ? "当前轮次" : "工作台已连接") : view.state;
    const description = phase === "当前轮次" ? (done.has(liveStatus.patrol.state) ? "任务已结束" : "任务进行中") : view.message;
    message.textContent = phase === "工作台已连接" && !priorMessage ? phase : `${phase} · ${description}${priorMessage ? " · " + priorMessage : ""}`;
    stop.hidden = embedded && !transitioning;
    if (Date.now() - lastHistory > 2200) {
      lastHistory = Date.now();
      const rounds = await request("/api/round/history");
      showHistory(rounds);
      // 简报只绑定当前轮次的任务，其他轮次仍能从历史列表展开。
      const latest = rounds.find(round => round.run_id === view.run_id)?.tasks[0];
      const patrol = liveStatus?.patrol;
      const ended = Boolean(latest && liveStatus?.run_id === view.run_id && patrol?.task_id === latest.task_id
        && done.has(patrol.state) && !patrol.engine_alive && !patrol.home_paused);
      summary.hidden = transitioning || !ended;
      if (!summary.hidden) {
        summary.replaceChildren();
        for (const text of resultText(latest, null).split(" ｜ ")) add("span", text, summary);
      }
      next.hidden = select.hidden = !(view.state === "READY" && ended
        || view.state === "FAILED" && view.recovery_allowed);
      await updateSceneOptions();
    }
  } catch (error) {
    message.textContent = priorMessage || `工作台连接中断 · ${error.message}`;
  }
  setTimeout(refresh, 750);
}
next.hidden = select.hidden = true;
void refresh();

