// Read-only observed inventory and task reports. No scene inventory assertions.
import { describeSlot, rackLabel } from "/static/rack-labels.js";
const esc = (v) => String(v ?? "").replace(/[&<>"']/g, (c) => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
const publicRack = id => rackLabel(id) || "未识别";
const publicSlot = id => describeSlot(id) || "位置未识别";
const STATE = {OCCUPIED: "有货", EMPTY: "空置", UNOBSERVED: "未观察", PENDING: "待确认", REVIEW_REQUIRED: "需复核", UNAVAILABLE: "数据不可用"};
const COLOR_TEXT = {red: "红色", orange: "橙色", yellow: "黄色", green: "绿色", cyan: "青色",
  blue: "蓝色", purple: "紫色", pink: "粉色", white: "白色", gray: "灰色", black: "黑色", brown: "棕色"};
const COLOR_NAMES = new Set(Object.keys(COLOR_TEXT));
const colorName = (record) => {
  const color = record?.color || {};
  return color.state === "KNOWN" && COLOR_NAMES.has(color.name) ? color.name : null;
};
const END = {COMPLETED:"已完成", INCOMPLETE:"部分完成", CANCELED:"已取消", STOPPED:"已停止", FAILED:"失败", ABORTED_SAFE_HOME:"异常后返航"};
const REASON = {NOT_OBSERVED:"尚未取得观测", NOT_DETECTED:"未解出标记", NO_MARKER:"未检出状态标记", LOW_QUALITY:"标记证据不足", OCCLUDED:"货位被遮挡", CONTRADICTORY_MARKERS:"标记相互矛盾", MULTIPLE_OBJECTS:"多个货箱归属同一货位", WRONG_SLOT_PLACARD:"看到其他货位标牌", UNKNOWN_OBJECT:"货箱身份未登记"};
const sim = (v) => Number.isFinite(v) ? `${v.toFixed(2)} s（仿真）` : "暂无观测时间";
const source = (v) => v === "MOCK" ? "MOCK 交互样例" : v === "LIVE_ARUCO" || v === "LIVE" ? "实际相机 · ArUco 规则检测" : "尚未观测";

export class TaskResults {
  constructor(get) {
    this.get = get;
    this.run = "";
    this.inventorySignature = "";
    this.reportSignature = "";
    this.host = document.createElement("section");
    this.host.className = "card task-results";
    this.host.setAttribute("aria-label", "任务结果");
    this.host.innerHTML = '<div class="card-head"><h2>任务结果</h2><span class="subtext">自动保存</span></div><p class="hint">导航、采集与货位判定分别记录。未判定项不计为识别成功。</p><div class="report-list"></div>';
    document.getElementById("rail-page-drive").prepend(this.host);
    this.meta = document.createElement("p");
    this.meta.id = "inventory-source";
    this.meta.className = "observation-source";
    document.getElementById("inventory-racks").before(this.meta);
  }

  render(status, context, inspect, {snapshot, error, selected, onSelect} = {}) {
    this.run = status?.run_id || "";
    const origin = status?.evidence_origin;
    const signature = JSON.stringify([this.run, snapshot, origin, error, context?.slots]);
    if (signature !== this.inventorySignature) {
      this.inventorySignature = signature;
      this.renderLedger(snapshot, context, error, onSelect, origin);
    }
    this.selectSlot(selected);
    const reports = status?.reports || [];
    const reportSignature = JSON.stringify([this.run, reports, origin]);
    if (this.reportSignature !== reportSignature) {
      this.reportSignature = reportSignature;
      this.renderReports(reports, origin);
    }
  }

  selectSlot(slotId) {
    document.querySelectorAll("[data-ledger-slot-id]").forEach((row) => {
      row.setAttribute("aria-pressed", String(row.dataset.ledgerSlotId === slotId));
    });
  }

  renderLedger(snapshot, context, error, onSelect, origin) {
    const box = document.getElementById("inventory-racks");
    const counts = document.getElementById("inventory-counts");
    const byId = new Map((snapshot?.slots || []).map((row) => [row.slot_id, row]));
    const groupByRack = new Map();
    box.replaceChildren();
    counts.replaceChildren();
    this.meta.textContent = snapshot
      ? (origin === "ARCHIVE" ? "历史巡检归档" : source(snapshot.source)) + " · 与地图同步"
      : error || "暂无观测快照";
    for (const [status, label] of Object.entries(STATE)) {
      if (status === "UNAVAILABLE") continue;
      const chip = document.createElement("span");
      chip.className = "count-chip";
      chip.dataset.observationStatus = status;
      chip.textContent = `${label} ${snapshot ? snapshot.slots.filter((row) => row.status === status).length : "—"}`;
      counts.append(chip);
    }
    for (const slot of context?.slots || []) {
      if (!groupByRack.has(slot.rack_id)) {
        const group = document.createElement("section");
        group.className = "observed-rack";
        const heading = document.createElement("h3");
        heading.textContent = `${publicRack(slot.rack_id)} 货架`;
        group.append(heading);
        groupByRack.set(slot.rack_id, group);
        box.append(group);
      }
      const record = byId.get(slot.slot_id);
      const status = snapshot ? record?.status || "UNOBSERVED" : "UNAVAILABLE";
      const row = document.createElement("button");
      row.type = "button";
      row.className = "slot-ledger-row";
      row.dataset.ledgerSlotId = slot.slot_id;
      row.dataset.observationStatus = status;
      row.disabled = !record;
      const name = document.createElement("b");
      name.textContent = publicSlot(slot.slot_id);
      const tag = document.createElement("span");
      tag.className = "slot-ledger-status";
      tag.textContent = STATE[status] || STATE.UNAVAILABLE;
      const color = colorName(record);
      const goods = document.createElement("span");
      goods.className = "slot-ledger-goods";
      if (color) {
        const swatch = document.createElement("i");
        swatch.className = "slot-color-swatch";
        swatch.dataset.color = color;
        const label = document.createElement("span");
        label.textContent = `${COLOR_TEXT[color]}货物`;
        goods.append(swatch, label);
      } else if (status === "EMPTY") {
        goods.textContent = "无货物";
      } else {
        goods.textContent = "颜色暂未识别";
      }
      row.append(name, tag, goods);
      row.setAttribute("aria-label",
        `${publicSlot(slot.slot_id)}，${STATE[status] || STATE.UNAVAILABLE}，${goods.textContent}`);
      row.title = `${publicSlot(slot.slot_id)} · ${STATE[status] || STATE.UNAVAILABLE} · ${goods.textContent}`;
      row.onclick = () => onSelect?.(slot.slot_id);
      groupByRack.get(slot.rack_id).append(row);
    }
    document.getElementById("anomaly-box").textContent = snapshot
      ? origin === "ARCHIVE" ? "点货位查看归档观测和对应照片。" : "点货位查看本次观测和对应照片。"
      : "";
  }

  renderInventory(inv, context, inspect) {
    const valid = inv.run_id === this.run && Boolean(inv.task_id);
    const counts = document.getElementById("inventory-counts");
    counts.replaceChildren();
    for (const [key, label] of Object.entries(STATE)) {
      const chip = document.createElement("span");
      chip.className = "count-chip";
      chip.dataset.state = key;
      chip.textContent = `${label} ${valid ? (inv.counts?.[key] ?? 0) : "—"}`;
      counts.append(chip);
    }
    const coverage = inv.coverage;
    this.meta.textContent = valid
      ? `${source(inv.source)}；任务 ${inv.task_id.slice(0, 8)}；更新 ${inv.generated_at || "—"}。${coverage ? `任务目标 ${coverage.target_slots} 个货位，可判定 ${coverage.decided_slots}，未知 ${coverage.unknown_slots}。` : ""}`
      : "本次运行尚无已提交观测。地图货位仅用于选点，不代表已识别到货物。";
    this.meta.title = `Run: ${this.run}\nTask: ${inv.task_id || "—"}`;
    const records = new Map((valid ? inv.slots || [] : []).map((r) => [r.slot_id, r]));
    const groups = new Map();
    for (const slot of context?.slots || []) {
      if (!groups.has(slot.rack_id)) groups.set(slot.rack_id, []);
      groups.get(slot.rack_id).push(slot);
    }
    const racks = document.getElementById("inventory-racks");
    racks.replaceChildren();
    for (const [rackId, slots] of groups) {
      const group = document.createElement("section");
      group.className = "rack-group observed-rack";
      const heading = document.createElement("div");
      heading.className = "rack-heading";
      heading.innerHTML = `<h3>${esc(publicRack(rackId))} 货架</h3>`;
      const add = document.createElement("button");
      add.type = "button";
      add.className = "btn-small";
      add.textContent = "加入巡检草稿";
      add.onclick = () => inspect(rackId);
      heading.append(add);
      group.append(heading);
      for (const slot of slots) {
        const row = records.get(slot.slot_id);
        const observed = Boolean(row && (row.evidence?.frames_decidable > 0 || row.stations?.length));
        const details = document.createElement("details");
        details.className = "observed-slot";
        details.dataset.slot = slot.slot_id;
        details.dataset.state = row?.state || "UNKNOWN";
        const label = row?.object_id ? `${row.object_id}${row.sku_id ? ` / ${row.sku_id}` : ""}`
          : row?.state === "EMPTY" ? "已见空位标牌" : "未取得货物身份";
        details.innerHTML = `<summary><b>${esc(publicSlot(slot.slot_id))}</b><span>${observed ? STATE[row.state] || "未判定" : "未观测"}</span></summary>
          <p>${esc(label)}</p><dl class="observation-detail">
          <div><dt>观测时间</dt><dd>${esc(sim(row?.last_decidable_sim ?? row?.last_seen_sim))}</dd></div>
          <div><dt>观察站</dt><dd>${esc(row?.stations?.join("、") || "—")}</dd></div>
          <div><dt>可判定帧</dt><dd>${row?.evidence?.frames_decidable ?? 0}</dd></div>
          <div><dt>状态标记</dt><dd>${esc(row?.marker_id ?? "—")}</dd></div>
          <div><dt>未知原因</dt><dd>${esc(row?.state && row.state !== "UNKNOWN" ? "—" : REASON[row?.unknown_reason] || row?.unknown_reason || "尚未取得可靠观测")}</dd></div>
          <div><dt>身份来源</dt><dd>${row?.object_id ? "实际标记解码后查身份表" : "—"}</dd></div></dl>`;
        if (valid && observed) {
          const evidence = document.createElement("a");
          evidence.href = `/api/w2/evidence/${inv.task_id}/patrol/accepted_frames.jsonl`;
          evidence.textContent = "查看接受帧证据";
          evidence.target = "_blank";
          evidence.rel = "noopener";
          details.append(evidence);
        }
        group.append(details);
      }
      racks.append(group);
    }
    const anomalies = Object.entries(valid ? inv.anomaly_counts || {} : {});
    document.getElementById("anomaly-box").textContent = !valid ? "尚无实际观测，不能判断是否存在异常。"
      : anomalies.length ? anomalies.map(([type, count]) => `${type} ×${count}`).join(" · ")
      : "当前已观测货位未记录确认异常；未判定货位仍需补充观测。";
  }

  renderReports(reports, origin) {
    const list = this.host.querySelector(".report-list");
    list.replaceChildren();
    if (!reports.length) {
      list.innerHTML = '<p class="empty-note">任务结束后，报告会自动出现在这里。取消与失败任务也保留实际结果。</p>';
      return;
    }
    for (const report of reports) {
      if (report.run_id !== this.run || !/^[a-f0-9]{32}$/.test(report.task_id || "")) continue;
      const card = document.createElement("article");
      card.className = "task-report";
      const id = report.task_id;
      card.innerHTML = `<h3>${report.mode === "PATROL" ? "自动巡检" : "AI 任务"} · ${esc(END[report.state] || report.state)}</h3>
        <p>${esc(origin === "ARCHIVE" ? "历史巡检归档" : source(report.source))} · ${esc(report.generated_at)}</p>
        <p>采集窗口 ${report.observation?.completed_windows ?? 0}/${report.observation?.attempted_windows ?? 0}${report.observation?.coverage ? `；可判定货位 ${report.observation.coverage.decided_slots}/${report.observation.coverage.target_slots}` : "；暂无已提交观测"}</p>
        ${report.error ? `<p class="notice">${esc(report.error)}</p>` : ""}
        ${report.report_error ? `<p class="notice">完整报告生成失败：${esc(report.report_error)}</p>` : ""}
        <div class="report-actions">${report.brief_available ? `<a download="${id}-brief.md" href="/api/w2/reports/${id}.md?kind=brief">下载验收简报</a>` : ""}
        ${report.detailed_available === false ? "" : `<a download="${id}.md" href="/api/w2/reports/${id}.md">下载报告</a><a download="${id}.json" href="/api/w2/reports/${id}.json">JSON</a><button type="button">查看实际结果</button>`}</div><div class="report-detail" hidden></div>`;
      const button = card.querySelector("button");
      if (button) button.onclick = async () => {
        const detail = card.querySelector(".report-detail");
        if (!detail.hidden) { detail.hidden = true; button.textContent = "查看实际结果"; return; }
        button.disabled = true;
        try {
          const value = await this.get(`/api/w2/reports/${id}.json`);
          if (value.run_id !== this.run || value.task_id !== id) throw new Error("任务已变更，请重新选择报告。");
          const nav = value.navigation;
          detail.innerHTML = `<p>已到达航段 ${nav.arrived_legs}；已记录 ${nav.legs.length}；任务目标 ${nav.requested_visits}。</p>`;
          for (const window of value.observation?.windows || []) {
            const file = window.raw_files?.find((name) =>
              typeof name === "string" && name.startsWith(id + "_") && /^[a-zA-Z0-9_]+[.]jpg$/.test(name));
            if (!file) continue;
            const photo = document.createElement("a");
            photo.href = `/api/w2/evidence/${id}/patrol/raw/${encodeURIComponent(file)}`;
            photo.target = "_blank";
            photo.rel = "noopener";
            photo.textContent = `查看观察照片（${window.station}）`;
            detail.append(photo, document.createElement("br"));
          }
          const rows = value.inventory?.slots || [];
          if (rows.length) {
            const table = document.createElement("table");
            table.innerHTML = '<thead><tr><th>货位</th><th>状态</th><th>观测货箱 / 未知原因</th></tr></thead><tbody>'
              + rows.map((r) => `<tr><td>${esc(publicSlot(r.slot_id))}</td><td>${esc(STATE[r.state] || r.state)}</td><td>${esc(r.object_id || REASON[r.unknown_reason] || r.unknown_reason || "—")}</td></tr>`).join("") + '</tbody>';
            detail.append(table);
          } else {
            const note = document.createElement("p");
            note.textContent = "本任务没有已提交的实际观测；导航到达不代表完成识别。";
            detail.append(note);
          }
          const note = document.createElement("p");
          note.className = "hint";
          note.textContent = "GT 精度、标记检出率、货位状态准确率未在此报告中对照评分。";
          detail.append(note);
          detail.hidden = false;
          button.textContent = "收起实际结果";
        } catch (error) { button.textContent = `读取失败：${error.message}`; }
        finally { button.disabled = false; }
      };
      list.append(card);
    }
  }
}
