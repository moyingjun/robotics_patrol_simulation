/* W2.67 UI prototype — frontend adapter layer.
 *
 * The prototype never talks to ROS, Nav2 or the W2.66 gateway by itself.
 * Everything below is either:
 *   - a contract for an endpoint that already exists in W2.66, or
 *   - a contract that is still 待对齐 (to be aligned with Codex B/C APIs),
 *   - a local MockAdapter that implements the contract with demo data.
 *
 * No mock payload may claim to be a real robot/gamepad reading.  Every
 * response carries source:"mock" and mock:true; the UI shows a permanent
 * “模拟数据” badge, and the camera is labelled 演示画面.
 */
(function () {
  "use strict";

  class AdapterError extends Error {
    constructor(code, message, detail) {
      super(message);
      this.name = "AdapterError";
      this.code = code;
      this.detail = detail || null;
    }
  }

  /* ------------------------------------------------------------------ */
  /* Endpoint registry — shown verbatim in 高级诊断                      */
  /* ------------------------------------------------------------------ */
  const ENDPOINTS = [
    {
      id: "health", method: "GET", path: "/api/health", status: "existing",
      purpose: "网关健康与地图版本", note: "W2.66 网关已实现（A2/A4 报告）"
    },
    {
      id: "state", method: "GET", path: "/api/state", status: "existing",
      purpose: "机器人 / 任务只读状态", note: "W2.66 网关已实现"
    },
    {
      id: "map_meta", method: "GET", path: "/api/map/meta", status: "existing",
      purpose: "OccupancyGrid 元数据与 map_id", note: "W2.66 网关已实现"
    },
    {
      id: "map_png", method: "GET", path: "/api/map.png", status: "existing",
      purpose: "地图栅格图片", note: "W2.66 网关已实现；原型改读离线栅格"
    },
    {
      id: "ack_degraded", method: "POST", path: "/api/operator/ack_degraded", status: "existing",
      purpose: "确认降级状态", note: "W2.66 网关已实现"
    },
    {
      id: "reset_fault", method: "POST", path: "/api/operator/reset_fault", status: "existing",
      purpose: "复位故障", note: "W2.66 网关已实现"
    },
    {
      id: "telemetry", method: "WS", path: "/api/live/telemetry", status: "pending",
      purpose: "位姿 / 速度 / 电量 / 控制权 / 导航状态推送",
      note: "B 阶段待对齐：字段、频率、断线语义未冻结"
    },
    {
      id: "nav_state", method: "GET", path: "/api/nav/state", status: "pending",
      purpose: "导航状态机与当前目标", note: "B 阶段待对齐"
    },
    {
      id: "nav_preview", method: "POST", path: "/api/nav/preview", status: "pending",
      purpose: "基于 OccupancyGrid 校验目标并返回预览路径",
      note: "待对齐：请求 {x,y,yaw?}；非法目标建议 422，忙建议 409；预览不得下发 Action"
    },
    {
      id: "nav_goal", method: "POST", path: "/api/nav/goal", status: "pending",
      purpose: "下发导航目标", note: "待对齐：需幂等键与并发拒绝语义"
    },
    {
      id: "nav_cancel", method: "POST", path: "/api/nav/cancel", status: "pending",
      purpose: "取消当前导航", note: "待对齐：需返回最终状态"
    },
    {
      id: "teleop_claim", method: "POST", path: "/api/teleop/claim", status: "pending",
      purpose: "申请人工控制权", note: "待对齐：source/device_id；导航中应拒绝"
    },
    {
      id: "teleop_release", method: "POST", path: "/api/teleop/release", status: "pending",
      purpose: "交还人工控制权", note: "待对齐"
    },
    {
      id: "teleop_velocity", method: "POST", path: "/api/teleop/velocity", status: "pending",
      purpose: "手柄 / 键盘速度指令", note: "待对齐：deadman、超时归零、限速由后端二次约束"
    },
    {
      id: "motion_stop", method: "POST", path: "/api/motion/stop", status: "pending",
      purpose: "安全停止", note: "待对齐：需广播最终控制权归属"
    },
    {
      id: "gamepad_state", method: "GET", path: "/api/gamepad/state", status: "pending",
      purpose: "真实手柄设备与原始按键索引", note: "待对齐：以 Codex 真实设备测试为准，浏览器 API 不能代替"
    },
    {
      id: "perception", method: "GET", path: "/api/perception/latest", status: "pending",
      purpose: "当前观察位标记识别结果", note: "待对齐：不得把未检出写成空置"
    },
    {
      id: "inventory", method: "GET", path: "/api/inventory/current", status: "pending",
      purpose: "16 货位库存与异常", note: "待对齐：复用 W2.64 数据口径"
    },
    {
      id: "history", method: "GET", path: "/api/history", status: "pending",
      purpose: "巡检历史与报告", note: "待对齐：复用 W2.64 归档"
    }
  ];

  const STATUS_LABEL = { existing: "已存在", pending: "待对齐", missing: "未提供" };

  /* ------------------------------------------------------------------ */
  /* Mock fixtures (explicitly demo data)                                */
  /* ------------------------------------------------------------------ */
  const SLOT_SEED = [
    ["A1-L1-C1", "A1", "BIN-101", 20, "occupied"],
    ["A1-L1-C2", "A1", null, null, "empty"],
    ["A1-L2-C1", "A1", "BIN-102", 21, "occupied"],
    ["A1-L2-C2", "A1", "BIN-103", 22, "occupied"],
    ["A2-L1-C1", "A2", "BIN-104", 23, "occupied"],
    ["A2-L1-C2", "A2", "BIN-105", 24, "occupied"],
    ["A2-L2-C1", "A2", null, null, "empty"],
    ["A2-L2-C2", "A2", "BIN-106", 25, "occupied"],
    ["B1-L1-C1", "B1", null, null, "empty"],
    ["B1-L1-C2", "B1", "BIN-107", 26, "occupied"],
    ["B1-L2-C1", "B1", "BIN-108", 27, "occupied"],
    ["B1-L2-C2", "B1", null, null, "empty"],
    ["B2-L1-C1", "B2", "BIN-109", 28, "occupied"],
    ["B2-L1-C2", "B2", null, null, "empty"],
    ["B2-L2-C1", "B2", "BIN-110", 29, "occupied"],
    ["B2-L2-C2", "B2", null, null, "empty"]
  ];

  function slotsFromSeed() {
    return SLOT_SEED.map(([id, bay, bin, marker, state]) => ({
      id, bay, bin, marker, state,
      anomalies: []
    }));
  }

  const SCENARIOS = {
    "SCN-A": {
      label: "正常巡检",
      summary: "10 占用 · 6 空置 · 0 未知",
      states: {},
      anomalies: []
    },
    "SCN-B": {
      label: "货箱错位",
      summary: "10 占用 · 6 空置 · 0 未知 · 3 异常",
      states: {},
      anomalies: [
        { id: "AN-B-01", type: "错位", slot: "A2-L1-C1", bin: "BIN-104", severity: "warn",
          detail: "货箱相对标线偏移 0.18 m，前沿标记仍可解出。", evidence: "offset 0.18 m · yaw +7.4°" },
        { id: "AN-B-02", type: "错位", slot: "B1-L1-C2", bin: "BIN-107", severity: "warn",
          detail: "货箱横向偏移 0.11 m，接近通道侧。", evidence: "offset 0.11 m · yaw -3.1°" },
        { id: "AN-B-03", type: "错位", slot: "B2-L1-C1", bin: "BIN-109", severity: "warn",
          detail: "货箱旋转 12°，条码面朝向通道。", evidence: "yaw +12.0° · side 58 px" }
      ]
    },
    "SCN-C": {
      label: "货箱缺失",
      summary: "9 占用 · 7 空置 · 0 未知 · 2 异常",
      states: {
        "A2-L2-C2": { state: "empty", bin: null, marker: null },
        "B1-L2-C1": { state: "occupied", bin: "BIN-108", marker: 27 }
      },
      anomalies: [
        { id: "AN-C-01", type: "缺失", slot: "A2-L2-C2", bin: "BIN-106", severity: "bad",
          detail: "应存 BIN-106 的货位为空，空位标牌可读。", evidence: "slot sign 2 · side 51 px" },
        { id: "AN-C-02", type: "错位", slot: "B1-L2-C1", bin: "BIN-108", severity: "warn",
          detail: "货箱偏移 0.09 m，仍可确认占用。", evidence: "offset 0.09 m · yaw +2.8°" }
      ]
    },
    "SCN-D": {
      label: "标记遮挡",
      summary: "8 占用 · 6 空置 · 2 未知 · 2 异常",
      states: {
        "A1-L1-C1": { state: "unknown", bin: "BIN-101", marker: 20 },
        "B2-L2-C2": { state: "unknown", bin: null, marker: null }
      },
      anomalies: [
        { id: "AN-D-01", type: "遮挡", slot: "A1-L1-C1", bin: "BIN-101", severity: "warn",
          detail: "前沿标记被遮挡，状态无法确认，不推断为空置。", evidence: "decode failed · 0 px" },
        { id: "AN-D-02", type: "遮挡", slot: "B2-L2-C2", bin: null, severity: "warn",
          detail: "空位标牌被遮挡，状态无法确认。", evidence: "decode failed · 0 px" }
      ]
    }
  };

  function inventoryFor(scenarioId) {
    const scenario = SCENARIOS[scenarioId] || SCENARIOS["SCN-A"];
    const slots = slotsFromSeed().map((slot) => {
      const override = scenario.states[slot.id];
      if (override) Object.assign(slot, override);
      slot.anomalies = scenario.anomalies.filter((a) => a.slot === slot.id).map((a) => a.id);
      return slot;
    });
    const counts = { occupied: 0, empty: 0, unknown: 0 };
    slots.forEach((s) => { counts[s.state] += 1; });
    return {
      source: "mock",
      mock: true,
      scenario: scenarioId,
      scenarioLabel: scenario.label,
      slots,
      counts,
      anomalies: scenario.anomalies.slice()
    };
  }

  const MISSION_HISTORY = [
    {
      id: "mock-20261123-1821", date: "2026-11-23 18:21", duration: "05:18",
      stations: "4 / 4", slots: "16 / 16", occupied: 10, empty: 6, unknown: 0,
      anomalies: 0, scenario: "正常巡检", result: "完成",
      note: "对齐 W2.64 真实运行时间口径；此处为演示复刻"
    },
    {
      id: "mock-20261122-1005", date: "2026-11-22 10:05", duration: "05:42",
      stations: "4 / 4", slots: "16 / 16", occupied: 10, empty: 6, unknown: 0,
      anomalies: 3, scenario: "货箱错位", result: "完成",
      note: "演示数据"
    },
    {
      id: "mock-20261121-1640", date: "2026-11-21 16:40", duration: "04:57",
      stations: "4 / 4", slots: "16 / 16", occupied: 8, empty: 6, unknown: 2,
      anomalies: 2, scenario: "标记遮挡", result: "完成",
      note: "演示数据"
    }
  ];

  const DEMO_PAD = {
    source: "mock",
    mock: true,
    connected: true,
    id: "W2.67-DEMO-PAD",
    name: "演示手柄（非真实设备）",
    mapping: "standard",
    note: "由页面按钮模拟，不代表任何真实手柄输入"
  };

  /* ------------------------------------------------------------------ */
  /* MockAdapter                                                         */
  /* ------------------------------------------------------------------ */
  class MockAdapter {
    constructor(options) {
      const opts = options || {};
      this.name = "MockAdapter";
      this.isMock = true;
      this.connected = false;
      this.grid = opts.grid || null;
      this.planner = opts.planner || null;
      this.mapVersion = 1;
      this.mapUpdatedAt = Date.now();
      this.slots = null;
      this.scenarioId = "SCN-A";
      this._latency = opts.latency == null ? 120 : opts.latency;
    }

    attach(grid, planner) {
      this.grid = grid;
      this.planner = planner;
    }

    _delay(value) {
      return new Promise((resolve) => setTimeout(() => resolve(value), this._latency));
    }

    _guard() {
      if (!this.grid || !this.planner) {
        throw new AdapterError("NOT_READY", "地图尚未就绪，请稍后再试。");
      }
    }

    async getHealth() {
      return this._delay({
        source: "mock", mock: true, ok: true,
        mode: "online_slam", adapter: this.name,
        note: "演示适配器，未连接 ROS 2 / Nav2"
      });
    }

    async getState() {
      return this._delay({
        source: "mock", mock: true,
        pose: this.grid ? this.grid.pose || null : null,
        navState: "IDLE",
        controlOwner: "NONE"
      });
    }

    getMapMeta() {
      const meta = window.W267_MAP.meta;
      return {
        ...meta,
        source: "mock",
        mock: true,
        live_version: "demo:live-0" + this.mapVersion,
        live_updated_at: this.mapUpdatedAt,
        note: "W2.57 SLAM 历史地图离线副本；动态版本号为演示"
      };
    }

    bumpMapVersion() {
      this.mapVersion += 1;
      this.mapUpdatedAt = Date.now();
      return this.getMapMeta();
    }

    previewGoal(x, y) {
      this._guard();
      try {
        const validation = this.grid.validateGoal(x, y, { clearance: 0.30 });
        if (!validation.ok) {
          return Promise.resolve({
            source: "mock", mock: true, accepted: false,
            code: validation.code, reason: validation.reason,
            target: { x, y }
          });
        }
        const start = this.grid.robotPose();
        const plan = this.planner.plan(start.x, start.y, validation.target.x, validation.target.y);
        if (!plan.ok) {
          return Promise.resolve({
            source: "mock", mock: true, accepted: false,
            code: plan.code || "NO_PATH",
            reason: plan.reason || "当前地图上没有可行路径，请选择其他区域。",
            target: { x, y }
          });
        }
        return this._delay({
          source: "mock", mock: true, accepted: true,
          target: validation.target,
          snapped: validation.snapped,
          path: plan.path,
          distance: plan.distance,
          eta: plan.eta,
          map_version: this.mapVersion
        });
      } catch (err) {
        return Promise.resolve({
          source: "mock", mock: true, accepted: false,
          code: err.code || "PREVIEW_FAILED",
          reason: err.message || "路径预览失败，请重新选择。",
          target: { x, y }
        });
      }
    }

    async startGoal(goal) {
      if (!goal || goal.accepted !== true) {
        throw new AdapterError("INVALID_GOAL", "目标尚未通过校验，不能开始导航。");
      }
      return this._delay({
        source: "mock", mock: true, accepted: true,
        goal_id: "demo-goal-" + Date.now().toString(36),
        state: "NAVIGATING"
      });
    }

    async cancelGoal() {
      return this._delay({ source: "mock", mock: true, state: "CANCELED" });
    }

    async stopMotion() {
      return this._delay({ source: "mock", mock: true, state: "STOPPED" });
    }

    async resetStop() {
      return this._delay({ source: "mock", mock: true, state: "IDLE" });
    }

    async claimTeleop(source, deviceId) {
      return this._delay({
        source: "mock", mock: true, granted: true,
        owner: "TELEOP", input: source || "demo", device_id: deviceId || "W2.67-DEMO-PAD"
      });
    }

    async releaseTeleop() {
      return this._delay({ source: "mock", mock: true, released: true, owner: "NONE" });
    }

    async setVelocity(linear, angular, deadman) {
      return this._delay({
        source: "mock", mock: true,
        linear: linear || 0, angular: angular || 0,
        deadman: !!deadman, applied: false,
        note: "原型不发送真实速度指令"
      });
    }

    async getInventory(scenarioId) {
      if (scenarioId) this.scenarioId = scenarioId;
      if (!this.slots || this.slots.scenario !== this.scenarioId) {
        this.slots = inventoryFor(this.scenarioId);
      }
      return this._delay(JSON.parse(JSON.stringify(this.slots)));
    }

    async getHistory() {
      return this._delay({ source: "mock", mock: true, missions: MISSION_HISTORY.slice() });
    }

    async getGamepad() {
      return this._delay(DEMO_PAD);
    }

    async getPerception(slot) {
      const inventory = inventoryFor(this.scenarioId);
      const found = inventory.slots.find((s) => s.id === slot) || null;
      return this._delay({
        source: "mock", mock: true, slot: found,
        note: "ArUco 规则检测演示；confidence 恒为 null"
      });
    }

    endpoints() {
      return ENDPOINTS.map((e) => ({ ...e, statusLabel: STATUS_LABEL[e.status] }));
    }
  }

  /* ------------------------------------------------------------------ */
  /* RestAdapter — skeleton only, never silently used                    */
  /* ------------------------------------------------------------------ */
  class RestAdapter {
    constructor(baseUrl) {
      this.name = "RestAdapter";
      this.baseUrl = baseUrl || "";
      this.isMock = false;
      this.connected = false;
      this.pending = new Set(
        ENDPOINTS.filter((e) => e.status !== "existing").map((e) => e.id)
      );
    }

    async _fetchJson(path, options) {
      const res = await fetch(this.baseUrl + path, {
        headers: { "Accept": "application/json" },
        ...options
      });
      if (!res.ok) {
        throw new AdapterError("HTTP_" + res.status, "后端返回 " + res.status + "：" + path);
      }
      return res.json();
    }

    _pending(id) {
      throw new AdapterError(
        "NOT_ALIGNED",
        "接口尚未对齐：" + (ENDPOINTS.find((e) => e.id === id) || {}).path,
        "原型不伪造该接口；请先与 Codex B/C 阶段契约对齐。"
      );
    }

    async getHealth() { return this._fetchJson("/api/health"); }
    async getState() { return this._fetchJson("/api/state"); }
    async getMapMeta() { return this._fetchJson("/api/map/meta"); }

    previewGoal() { return this._pending("nav_preview"); }
    startGoal() { return this._pending("nav_goal"); }
    cancelGoal() { return this._pending("nav_cancel"); }
    stopMotion() { return this._pending("motion_stop"); }
    claimTeleop() { return this._pending("teleop_claim"); }
    releaseTeleop() { return this._pending("teleop_release"); }
    setVelocity() { return this._pending("teleop_velocity"); }
    getInventory() { return this._pending("inventory"); }
    getHistory() { return this._pending("history"); }
    getGamepad() { return this._pending("gamepad_state"); }
    getPerception() { return this._pending("perception"); }

    endpoints() {
      return ENDPOINTS.map((e) => ({
        ...e,
        statusLabel: STATUS_LABEL[e.status],
        status: e.status === "existing" && !this.connected ? "pending" : e.status
      }));
    }
  }

  window.W267_ADAPTERS = {
    AdapterError,
    ENDPOINTS,
    STATUS_LABEL,
    SCENARIOS,
    MISSION_HISTORY,
    DEMO_PAD,
    inventoryFor,
    MockAdapter,
    RestAdapter,
    createDefault(options) {
      return new MockAdapter(options);
    }
  };
})();
