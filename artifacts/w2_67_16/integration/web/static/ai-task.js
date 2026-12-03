// C5 AI task module — task panel (natural language + region + sampling + order).
//
// The panel only *asks the planner*; it never plans, orders, or drives anything
// itself.  Every request goes through the injected `api.post`, so the host page
// decides which route is used, and the panel never fetches `/cmd_vel`, never
// posts `start`, and never claims a plan is safe to run.
//
// Mount contract (no changes to app.js required):
//
//   import { AITaskPanel } from "/static/ai-task.js";
//   import { RegionSelection } from "/static/region-selection.js";
//
//   const region = new RegionSelection({ svg: mapOverlay, context: () => state.context });
//   const panel = new AITaskPanel({
//     host: document.querySelector("#ai-task-host"),
//     region,
//     context: () => state.context,
//     runId: () => state.runId,
//     api: { post: (payload) => apiPost("/api/w2/ai", payload) },
//     onConfirm: (plan) => { state.aiGoals = plan.goals; state.aiReturnHome = plan.return_home; },
//   });
//
// `onConfirm` is the human gate: it fires only after the operator ticks the
// acknowledgement box, and the payload carries the plan's `confirm_token` so a
// stale confirmation cannot be replayed against an edited goal list.

const DEFAULT_ENDPOINT = "/api/w2/ai";
const EXAMPLES = [
  "巡检 A 货架。",
  "检查 A1 货位。",
  "巡检 A1、B1 观察站。",
  "检查仓库左侧区域。",
  "随机抽查 5 个货位。",
  "巡检完成后返回 HOME。",
];
const TASK_LABEL = {
  PATROL: "巡检",
  INSPECT: "检查",
  REGION: "区域巡检",
  RANDOM: "随机抽检",
  RETURN_HOME: "返回 HOME",
};
const ORDER_LABEL = {
  NAV2_MEASURED: "Nav2 实测代价序",
  REFERENCE: "直线参考序（已降级）",
};

function el(tag, attrs = {}, text = "") {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs)) {
    if (value === undefined || value === null) continue;
    if (key === "class") node.className = String(value);
    else if (key === "dataset") Object.assign(node.dataset, value);
    else if (key in node) node[key] = value;
    else node.setAttribute(key, String(value));
  }
  if (text) node.textContent = String(text);
  return node;
}

function defaultApi(runId) {
  return {
    async post(payload) {
      const body = { run_id: runId(), ...payload };
      const response = await fetch(DEFAULT_ENDPOINT, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const text = await response.text();
      let parsed = null;
      try {
        parsed = text ? JSON.parse(text) : null;
      } catch (error) {
        throw new Error(`响应不是 JSON（HTTP ${response.status}）`);
      }
      if (!response.ok && parsed && typeof parsed === "object") return parsed;
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      return parsed;
    },
  };
}

export class AITaskPanel {
  constructor({ host, region = null, context = () => null, api = null, runId = null,
                onConfirm = null, onError = null } = {}) {
    this.host = host;
    this.region = region;
    this.getContext = typeof context === "function" ? context : () => context;
    this.runId = typeof runId === "function" ? runId : () => (typeof runId === "string" ? runId : "");
    this.api = api || defaultApi(this.runId);
    this.onConfirm = onConfirm;
    this.onError = onError;
    this.state = { request: null, plan: null, busy: false, message: "", error: "" };
    this.nodes = {};
    this._build();
    this._bindRegion();
  }

  // ----------------------------------------------------------------- build --
  _build() {
    const root = el("section", { class: "c5-ai" });
    root.setAttribute("aria-label", "AI 任务生成");

    const head = el("header", { class: "c5-ai-head" });
    head.append(el("h3", {}, "AI 任务生成"));
    this.nodes.badge = el("span", { class: "c5-badge", dataset: { state: "IDLE" } }, "空闲");
    head.append(this.nodes.badge);
    root.append(head);

    // 1. natural language
    const nlBlock = el("div", { class: "c5-block" });
    nlBlock.append(el("label", { class: "c5-label", for: "c5-nl" }, "自然语言指令"));
    const nlRow = el("div", { class: "c5-row" });
    this.nodes.text = el("input", { id: "c5-nl", type: "text", class: "c5-input",
      placeholder: "例如：巡检 A1、B1 观察站，完成后返回 HOME", autocomplete: "off" });
    this.nodes.parse = el("button", { type: "button", class: "c5-btn c5-btn-primary" }, "解析");
    nlRow.append(this.nodes.text, this.nodes.parse);
    nlBlock.append(nlRow);

    const chips = el("div", { class: "c5-chips" });
    for (const example of EXAMPLES) {
      const chip = el("button", { type: "button", class: "c5-chip" }, example);
      chip.addEventListener("click", () => {
        this.nodes.text.value = example;
        this.parse();
      });
      chips.append(chip);
    }
    nlBlock.append(chips);
    this.nodes.request = el("div", { class: "c5-request", hidden: true });
    nlBlock.append(this.nodes.request);
    root.append(nlBlock);

    // 2. region
    const regionBlock = el("div", { class: "c5-block" });
    regionBlock.append(el("div", { class: "c5-label" }, "地图选区"));
    const regionRow = el("div", { class: "c5-row c5-row-wrap" });
    this.nodes.rect = el("button", { type: "button", class: "c5-btn", dataset: { mode: "rect" } }, "矩形选区");
    this.nodes.polygon = el("button", { type: "button", class: "c5-btn", dataset: { mode: "polygon" } }, "多边形选区");
    this.nodes.regionClear = el("button", { type: "button", class: "c5-btn" }, "清空选区");
    this.nodes.regionBuild = el("button", { type: "button", class: "c5-btn c5-btn-primary" }, "生成区域任务");
    regionRow.append(this.nodes.rect, this.nodes.polygon, this.nodes.regionClear, this.nodes.regionBuild);
    regionBlock.append(regionRow);
    this.nodes.regionMeta = el("p", { class: "c5-meta" }, "未绘制选区。");
    regionBlock.append(this.nodes.regionMeta);
    root.append(regionBlock);

    // 3. sampling
    const sampleBlock = el("div", { class: "c5-block" });
    sampleBlock.append(el("div", { class: "c5-label" }, "随机抽检"));
    const sampleRow = el("div", { class: "c5-row c5-row-wrap" });
    this.nodes.count = el("input", { type: "number", min: "1", max: "99", value: "5",
      class: "c5-input c5-input-num", "aria-label": "抽检数量" });
    this.nodes.empty = el("input", { type: "checkbox" });
    const emptyLabel = el("label", { class: "c5-check" });
    emptyLabel.append(this.nodes.empty, el("span", {}, "含空货位"));
    this.nodes.seed = el("input", { type: "text", class: "c5-input c5-input-num",
      placeholder: "种子（留空则生成）", "aria-label": "随机种子" });
    this.nodes.random = el("button", { type: "button", class: "c5-btn c5-btn-primary" }, "开始抽检");
    sampleRow.append(this.nodes.count, emptyLabel, this.nodes.seed, this.nodes.random);
    sampleBlock.append(sampleRow);
    root.append(sampleBlock);

    // 4. plan
    this.nodes.plan = el("div", { class: "c5-block c5-plan", hidden: true });
    const planHead = el("div", { class: "c5-plan-head" });
    this.nodes.planTitle = el("strong", {}, "任务");
    this.nodes.orderBadge = el("span", { class: "c5-badge", dataset: { state: "REFERENCE" } }, "—");
    planHead.append(this.nodes.planTitle, this.nodes.orderBadge);
    this.nodes.plan.append(planHead);
    this.nodes.goals = el("ol", { class: "c5-goals" });
    this.nodes.plan.append(this.nodes.goals);
    this.nodes.picked = el("div", { class: "c5-picked", hidden: true });
    this.nodes.plan.append(this.nodes.picked);
    this.nodes.legs = el("details", { class: "c5-legs" });
    this.nodes.legs.append(el("summary", {}, "路径与证据"));
    this.nodes.legsBody = el("div", { class: "c5-legs-body" });
    this.nodes.legs.append(this.nodes.legsBody);
    this.nodes.plan.append(this.nodes.legs);
    this.nodes.notes = el("ul", { class: "c5-notes" });
    this.nodes.plan.append(this.nodes.notes);
    root.append(this.nodes.plan);

    // 5. gate
    const gate = el("footer", { class: "c5-gate" });
    this.nodes.ack = el("input", { type: "checkbox" });
    const ackLabel = el("label", { class: "c5-check" });
    ackLabel.append(this.nodes.ack, el("span", {}, "我已核对目标、顺序与返航设置"));
    this.nodes.home = el("input", { type: "checkbox" });
    const homeLabel = el("label", { class: "c5-check" });
    homeLabel.append(this.nodes.home, el("span", {}, "完成后返回 HOME"));
    this.nodes.confirm = el("button", { type: "button", class: "c5-btn c5-btn-primary",
      disabled: true }, "确认目标");
    gate.append(ackLabel, homeLabel, this.nodes.confirm);
    root.append(gate);

    this.nodes.status = el("p", { class: "c5-status", hidden: true });
    root.append(this.nodes.status);

    if (this.host) {
      this.host.replaceChildren(root);
      this.root = root;
    } else {
      this.root = root;
    }
    this._bind();
    this._renderRegionMeta(this.region ? this.region.snapshot() : null);
    this._refresh();
  }

  _bind() {
    this.nodes.parse.addEventListener("click", () => this.parse());
    this.nodes.text.addEventListener("keydown", (event) => {
      if (event.key === "Enter") {
        event.preventDefault();
        this.parse();
      }
    });
    for (const [mode, button] of [["rect", this.nodes.rect], ["polygon", this.nodes.polygon]]) {
      button.addEventListener("click", () => {
        const next = this.state.regionMode === mode ? "idle" : mode;
        this.state.regionMode = next;
        this.region?.setMode(next);
        this._renderRegionMode(next);
        if (next !== "idle") this._say("在地图上" + (next === "rect" ? "拖拽画矩形" : "逐点点击，双击或回车闭合"), "info");
      });
    }
    this.nodes.regionClear.addEventListener("click", () => {
      this.region?.clear();
      this.state.regionMode = "idle";
      this._renderRegionMode("idle");
      this._renderRegionMeta(this.region ? this.region.snapshot() : null);
    });
    this.nodes.regionBuild.addEventListener("click", () => this.buildRegion());
    this.nodes.random.addEventListener("click", () => this.random());
    this.nodes.ack.addEventListener("change", () => this._refresh());
    this.nodes.home.addEventListener("change", () => {
      if (this.state.plan) {
        this.state.plan.return_home = this.nodes.home.checked;
        this._renderPlan();
      }
      this._refresh();
    });
    this.nodes.confirm.addEventListener("click", () => this._confirm());
  }

  _bindRegion() {
    if (!this.region) return;
    const previous = this.region.onChange;
    this.region.onChange = (snapshot, meta) => {
      if (typeof previous === "function") previous(snapshot, meta);
      this._renderRegionMeta(snapshot);
    };
  }

  // ---------------------------------------------------------------- request --
  setRegion(snapshot) {
    this._renderRegionMeta(snapshot);
  }

  async parse() {
    const text = (this.nodes.text.value || "").trim();
    if (!text) {
      this._say("请先输入中文指令。", "error");
      return null;
    }
    return this._call({ op: "plan", text }, (answer) => {
      this.state.request = answer.request || null;
      this._renderRequest();
      if (answer.ok) {
        this._acceptPlan(answer);
      } else {
        this.state.plan = null;
        this._renderPlan();
        this._say(answer.error_message || "解析失败。", "error");
      }
    });
  }

  async buildRegion() {
    if (!this.region) {
      this._say("未挂载地图选区组件。", "error");
      return null;
    }
    const snapshot = this.region.snapshot();
    if (!snapshot.validation.ok) {
      this._say(snapshot.validation.message, "error");
      return null;
    }
    return this._call({ op: "region", polygon_mm: snapshot.polygon_mm.map((pair) => ({ x_mm: pair[0], y_mm: pair[1] })),
      return_home: this.nodes.home.checked }, (answer) => {
      if (answer.ok) {
        this._acceptPlan(answer);
      } else {
        this.state.plan = null;
        this._renderPlan();
        this._say(answer.error_message || "区域任务生成失败。", "error");
      }
    });
  }

  async random() {
    const count = Number(this.nodes.count.value || 0);
    const rawSeed = (this.nodes.seed.value || "").trim();
    const payload = {
      op: "random",
      count,
      include_empty: this.nodes.empty.checked,
      return_home: this.nodes.home.checked,
    };
    if (rawSeed) {
      const seed = Number(rawSeed);
      if (!Number.isInteger(seed)) {
        this._say("随机种子必须是整数。", "error");
        return null;
      }
      payload.seed = seed;
    }
    return this._call(payload, (answer) => {
      if (answer.ok) {
        this._acceptPlan(answer);
        const seed = answer.task?.seed;
        if (seed !== undefined) this.nodes.seed.value = String(seed);
      } else {
        this.state.plan = null;
        this._renderPlan();
        this._say(answer.error_message || "抽检失败。", "error");
      }
    });
  }

  async _call(payload, apply) {
    if (this.state.busy) return null;
    this.state.busy = true;
    this._refresh();
    this._say("正在计算…", "info");
    try {
      const answer = await this.api.post(payload);
      if (!answer || typeof answer !== "object") throw new Error("空响应");
      apply(answer);
      return answer;
    } catch (error) {
      this.state.error = String(error.message || error);
      this._say(`请求失败：${this.state.error}`, "error");
      if (typeof this.onError === "function") this.onError(error);
      return null;
    } finally {
      this.state.busy = false;
      this._refresh();
    }
  }

  _acceptPlan(answer) {
    this.state.plan = answer;
    this.nodes.home.checked = Boolean(answer.return_home);
    this.nodes.ack.checked = false;
    this._renderPlan();
    this._say(`已生成 ${answer.goals?.length ?? 0} 个目标，等待确认。`, "info");
    if (answer.order?.degraded) {
      this._say("缺少可信 Nav2 代价证据，顺序为直线参考，不是最优序。", "warn");
    }
  }

  _confirm() {
    const plan = this.state.plan;
    if (!plan || !plan.ok) return;
    if (!this.nodes.ack.checked) {
      this._say("请先勾选“我已核对目标、顺序与返航设置”。", "error");
      return;
    }
    if (plan.require_confirmation === false) {
      this._say("该计划未声明确认门禁，已拒绝下发。", "error");
      return;
    }
    const payload = {
      goals: (plan.goals || []).map((goal) => ({ ...goal })),
      return_home: this.nodes.home.checked,
      confirm_token: plan.confirm_token,
      may_execute: false,
      source: plan.source || "",
    };
    this.state.badge = "CONFIRMED";
    this._refresh();
    this._say(`已确认 ${payload.goals.length} 个目标；执行仍由主工作台预览并下发。`, "info");
    if (typeof this.onConfirm === "function") this.onConfirm(payload);
  }

  // ----------------------------------------------------------------- render --
  _renderRequest() {
    const request = this.state.request;
    const box = this.nodes.request;
    if (!request) {
      box.hidden = true;
      return;
    }
    box.hidden = false;
    box.replaceChildren();
    if (!request.ok) {
      box.append(el("p", { class: "c5-req-error" }, request.error_message || request.error || "解析失败"));
      return;
    }
    const rows = [
      ["任务类型", TASK_LABEL[request.task_type] || request.task_type],
      ["目标", request.targets?.length ? request.targets.map((t) => t.id).join("、") : "—"],
      ["返回 HOME", request.return_home ? "是" : "否"],
      ["需要确认", request.require_confirmation ? "是" : "否"],
      ["解析器", request.parser || "RULES"],
    ];
    if (request.count !== null && request.count !== undefined) {
      rows.push(["抽检数量", String(request.count)]);
    }
    const dl = el("dl", { class: "c5-req" });
    for (const [key, value] of rows) {
      dl.append(el("dt", {}, key), el("dd", {}, value));
    }
    box.append(dl);
    const notes = (request.notes || []).filter((row) => row.code !== "EMPTY_INSTRUCTION");
    if (notes.length) {
      const list = el("ul", { class: "c5-notes" });
      for (const note of notes) list.append(el("li", {}, note.message || note.code));
      box.append(list);
    }
  }

  _renderRegionMeta(snapshot) {
    if (!this.nodes.regionMeta) return;
    if (!snapshot || !snapshot.vertex_count) {
      this.nodes.regionMeta.textContent = "未绘制选区。";
      this.nodes.regionMeta.dataset.state = "EMPTY";
      return;
    }
    const kind = snapshot.kind === "RECT" ? "矩形" : "多边形";
    this.nodes.regionMeta.textContent =
      `${kind}选区 · ${snapshot.vertex_count} 顶点 · 约 ${snapshot.area_m2} m²`
      + (snapshot.mode === "idle" ? "" : " · 绘制中");
    this.nodes.regionMeta.dataset.state = snapshot.validation.ok ? "READY" : "INCOMPLETE";
  }

  _renderRegionMode(mode) {
    this.nodes.rect.dataset.active = String(mode === "rect");
    this.nodes.polygon.dataset.active = String(mode === "polygon");
  }

  _renderPlan() {
    const plan = this.state.plan;
    const box = this.nodes.plan;
    if (!plan || !plan.ok) {
      box.hidden = true;
      this._refresh();
      return;
    }
    box.hidden = false;
    const task = plan.task || {};
    const label = TASK_LABEL[task.task_type] || "任务";
    this.nodes.planTitle.textContent =
      `${label} · ${plan.goals.length} 个目标`
      + (task.seed !== undefined ? ` · seed ${task.seed}` : "");

    const method = plan.order?.method || "NONE";
    this.nodes.orderBadge.textContent = ORDER_LABEL[method] || "未排序";
    this.nodes.orderBadge.dataset.state = method === "NAV2_MEASURED" ? "MEASURED" : "REFERENCE";

    this.nodes.goals.replaceChildren();
    plan.goals.forEach((goal, index) => {
      const text = goal.kind === "point"
        ? `点位 (${goal.x_mm}, ${goal.y_mm})`
        : goal.kind === "station" ? `观察站 ${goal.id}` : `货位 ${goal.id}`;
      this.nodes.goals.append(el("li", {}, `${index + 1}. ${text}`));
    });

    const picked = task.picked || [];
    this.nodes.picked.hidden = !picked.length;
    if (picked.length) {
      const table = el("table", { class: "c5-table" });
      const head = el("tr");
      for (const title of ["货位", "货架", "观察站", "库存", "SKU"]) head.append(el("th", {}, title));
      table.append(head);
      for (const row of picked) {
        const tr = el("tr");
        tr.append(el("td", {}, row.slot_id), el("td", {}, row.rack_id || "—"),
          el("td", {}, row.station_id || "—"), el("td", {}, row.state || "UNKNOWN"),
          el("td", {}, row.sku_name || row.sku_id || "—"));
        table.append(tr);
      }
      const caption = el("caption", {}, "抽检清单（seed 固定即可复现）");
      table.prepend(caption);
      this.nodes.picked.replaceChildren(table);
    }

    this.nodes.legsBody.replaceChildren();
    if (plan.order) {
      const order = plan.order;
      const summary = el("p", { class: "c5-meta" });
      const total = order.total_mm === null || order.total_mm === undefined
        ? "—" : `${(order.total_mm / 1000).toFixed(2)} m`;
      summary.textContent =
        `${ORDER_LABEL[order.method] || order.method} · 合计 ${total}`
        + (order.navigation_cost ? " · 实测路径长度" : " · 直线参考，非导航代价");
      this.nodes.legsBody.append(summary);
      const list = el("ol", { class: "c5-legs-list" });
      for (const leg of order.legs || []) {
        const cost = leg.cost_mm === null || leg.cost_mm === undefined
          ? `${leg.straight_line_mm} mm（参考）` : `${leg.cost_mm} mm`;
        list.append(el("li", {}, `${leg.from} → ${leg.to}：${cost}`));
      }
      this.nodes.legsBody.append(list);
      if (order.degraded_reason?.length) {
        this.nodes.legsBody.append(el("p", { class: "c5-warn" },
          `降级原因：${order.degraded_reason.join(", ")}`));
      }
      const evidence = plan.evidence || {};
      const lines = [];
      if (evidence.compile_id) lines.push(`compile_id：${evidence.compile_id}`);
      if (order.evidence?.cost_epoch) lines.push(`cost_epoch：${order.evidence.cost_epoch}`);
      if (order.evidence?.matrix_digest) lines.push(`matrix：${order.evidence.matrix_digest}`);
      if (evidence.map?.map_digest) lines.push(`map：${evidence.map.map_digest}`);
      if (lines.length) {
        const pre = el("pre", { class: "c5-evidence" }, lines.join("\n"));
        this.nodes.legsBody.append(pre);
      }
    } else {
      this.nodes.legsBody.append(el("p", { class: "c5-meta" }, "未提供代价矩阵，未排序。"));
    }

    this.nodes.notes.replaceChildren();
    for (const note of plan.notes || []) {
      if (!note.message) continue;
      const li = el("li", { dataset: { code: note.code || "" } }, note.message);
      if (["COST_EVIDENCE_UNAVAILABLE", "HOME_TAIL", "ORDER_IS_REFERENCE_ONLY",
        "RACK_FAMILY_EXPANDED", "UNKNOWN_KEPT"].includes(note.code)) {
        li.dataset.level = "warn";
      }
      this.nodes.notes.append(li);
    }
    this._refresh();
  }

  _refresh() {
    const plan = this.state.plan;
    const ready = Boolean(plan && plan.ok && this.nodes.ack.checked) && !this.state.busy;
    this.nodes.confirm.disabled = !ready;
    this.nodes.badge.textContent = this.state.busy ? "计算中"
      : this.state.badge === "CONFIRMED" ? "已确认"
        : plan && plan.ok ? "待确认" : "空闲";
    this.nodes.badge.dataset.state = this.state.busy ? "BUSY"
      : this.state.badge === "CONFIRMED" ? "CONFIRMED"
        : plan && plan.ok ? "READY" : "IDLE";
    for (const button of [this.nodes.parse, this.nodes.random, this.nodes.regionBuild]) {
      button.disabled = this.state.busy;
    }
  }

  requireReconfirm() {
    // Contract 6.4: the retained plan may stay visible after leaving AI, but
    // its acknowledgement is stale.  Unchecking the box makes the operator
    // explicitly acknowledge and confirm the plan again before execution.
    this.nodes.ack.checked = false;
    this.state.badge = this.state.plan && this.state.plan.ok ? "READY" : "IDLE";
    this._say("模式切换后旧确认已失效，请重新勾选并确认计划。", "warn");
    this._refresh();
  }

  _say(message, level = "info") {
    const node = this.nodes.status;
    if (!node) return;
    node.hidden = !message;
    node.textContent = message || "";
    node.dataset.level = level;
  }

  /** Current goal list as C4 expects it, plus the confirmation token. */
  toGoals() {
    const plan = this.state.plan;
    if (!plan || !plan.ok) return { goals: [], return_home: false, confirm_token: null };
    return {
      goals: plan.goals.map((goal) => ({ ...goal })),
      return_home: Boolean(this.nodes.home.checked),
      confirm_token: plan.confirm_token,
      source: plan.source || "",
    };
  }

  destroy() {
    this.root?.remove();
    this.nodes = {};
  }
}

export default AITaskPanel;
