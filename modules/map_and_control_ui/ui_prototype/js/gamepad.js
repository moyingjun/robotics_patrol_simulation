/* W2.67 UI prototype — gamepad input layer.
 *
 * Two clearly separated sources:
 *   - browser: a real gamepad exposed by the W3C Gamepad API.  The raw device
 *     id, mapping and button indices are shown.  This is still NOT a ROS
 *     device test and never sends robot commands.
 *   - demo: a synthetic input source driven by the 演示输入 dialog.  It is
 *     labelled 非真实设备 everywhere and is only used for UI review.
 *
 * The first-round mapping is the one specified for W2.67-02:
 *   left stick = move/steer, LB = deadman, LT = low speed, RB = high speed,
 *   A = claim, B = release, X = cancel navigation, Y = switch camera.
 * The final mapping still needs Codex's real ROS device test and API contract.
 */
(function () {
  "use strict";

  const MAPPING = [
    {
      id: "stick", control: "左摇杆", xbox: "左摇杆", playstation: "左摇杆",
      action: "前后移动 / 左右转向", raw: "axes[0], axes[1]", status: "首轮映射"
    },
    {
      id: "deadman", control: "LB", xbox: "LB", playstation: "L1",
      action: "安全使能（Deadman），松开立即停车", raw: "buttons[4]", status: "首轮映射"
    },
    {
      id: "low", control: "LT", xbox: "LT", playstation: "L2",
      action: "低速档（与 RB 同按取低速）", raw: "buttons[6]", status: "首轮映射"
    },
    {
      id: "high", control: "RB", xbox: "RB", playstation: "R1",
      action: "高速档", raw: "buttons[5]", status: "首轮映射"
    },
    {
      id: "claim", control: "A", xbox: "A", playstation: "×",
      action: "申请人工控制权", raw: "buttons[0]", status: "首轮映射"
    },
    {
      id: "release", control: "B", xbox: "B", playstation: "○",
      action: "交还控制权", raw: "buttons[1]", status: "首轮映射"
    },
    {
      id: "cancelNav", control: "X", xbox: "X", playstation: "□",
      action: "取消当前导航", raw: "buttons[2]", status: "首轮映射"
    },
    {
      id: "switchCamera", control: "Y", xbox: "Y", playstation: "△",
      action: "切换相机视角", raw: "buttons[3]", status: "首轮映射"
    },
    {
      id: "stop", control: "安全停止", xbox: "界面按钮", playstation: "界面按钮",
      action: "安全停止只由界面按钮触发；手柄紧急停止键待对齐", raw: "—", status: "待对齐"
    }
  ];

  const SPEED_TIERS = {
    low: { key: "low", label: "低速", linear: 0.10, angular: 0.45 },
    medium: { key: "medium", label: "中速", linear: 0.20, angular: 0.85 },
    high: { key: "high", label: "高速", linear: 0.32, angular: 1.30 }
  };

  const DEADZONE = 0.12;
  const LT_THRESHOLD = 0.38;

  function identify(id) {
    const raw = id || "";
    const lower = raw.toLowerCase();
    if (lower.indexOf("xbox") >= 0 || lower.indexOf("045e") >= 0) {
      return { family: "xbox", label: "Xbox 手柄" };
    }
    if (lower.indexOf("dualsense") >= 0 || lower.indexOf("dualshock") >= 0 ||
        lower.indexOf("playstation") >= 0 || lower.indexOf("054c") >= 0) {
      return { family: "playstation", label: "PlayStation 手柄" };
    }
    if (lower.indexOf("8bitdo") >= 0 || lower.indexOf("8BitDo") >= 0) {
      return { family: "8bitdo", label: "8BitDo 手柄" };
    }
    if (!raw) return { family: "unknown", label: "未知手柄" };
    return { family: "generic", label: "通用手柄" };
  }

  function axesOf(pad) {
    const axes = pad && pad.axes ? pad.axes : [];
    return [Number(axes[0] || 0), Number(axes[1] || 0)];
  }

  function pressed(pad, index) {
    const b = pad && pad.buttons ? pad.buttons[index] : null;
    if (!b) return false;
    return typeof b === "object" ? !!b.pressed : Number(b) > 0.5;
  }

  function triggerValue(pad, index) {
    const b = pad && pad.buttons ? pad.buttons[index] : null;
    if (!b) return 0;
    if (typeof b === "object") return Number(b.value || 0);
    return Number(b) || 0;
  }

  function applyDeadzone(v) {
    if (Math.abs(v) < DEADZONE) return 0;
    const sign = v < 0 ? -1 : 1;
    return sign * (Math.abs(v) - DEADZONE) / (1 - DEADZONE);
  }

  class GamepadController {
    constructor(options) {
      const opts = options || {};
      this.onState = opts.onState || function () {};
      this.onMotion = opts.onMotion || function () {};
      this.onAction = opts.onAction || function () {};
      this.source = "none";
      this.locked = false;
      this.demo = {
        connected: false,
        deadman: false,
        tier: "medium",
        axes: [0, 0],
        label: "演示手柄"
      };
      this.realPad = null;
      this.last = null;
      this.previousButtons = {};
      this.previousDeadman = false;
      this.timer = null;
      this._onConnected = this._onConnected.bind(this);
      this._onDisconnected = this._onDisconnected.bind(this);
      this._poll = this._poll.bind(this);
      if (typeof window !== "undefined" && navigator.getGamepads) {
        window.addEventListener("gamepadconnected", this._onConnected);
        window.addEventListener("gamepaddisconnected", this._onDisconnected);
        this.timer = setInterval(this._poll, 50);
      }
    }

    setLocked(locked) {
      this.locked = !!locked;
      if (this.locked) {
        this._emitMotion(0, 0);
      }
    }

    _onConnected() { this._poll(); }
    _onDisconnected() { this._poll(); }

    _realPads() {
      if (!navigator.getGamepads) return [];
      try {
        return Array.from(navigator.getGamepads()).filter(Boolean);
      } catch (err) {
        return [];
      }
    }

    _poll() {
      // A demo session owns the UI until it is explicitly disconnected, so a
      // physically connected pad cannot silently replace the demo source.
      if (this.demo.connected) return;
      const pads = this._realPads();
      if (pads.length === 0) {
        if (this.source === "browser") {
          this.realPad = null;
          this.source = "none";
          this._emitMotion(0, 0);
          this._emitState({ disconnected: true });
        } else if (this.source === "none") {
          this._emitState({});
        }
        return;
      }
      const pad = pads[0];
      const firstSeen = this.realPad !== pad;
      this.realPad = pad;
      this.source = "browser";
      const info = identify(pad.id);
      const axes = axesOf(pad);
      const deadman = pressed(pad, 4) && !this.locked;
      const lt = triggerValue(pad, 6) > LT_THRESHOLD;
      const rb = pressed(pad, 5);
      let tier = "medium";
      if (lt && rb) tier = "low";
      else if (rb) tier = "high";
      else if (lt) tier = "low";
      const speed = SPEED_TIERS[tier];
      const ax = applyDeadzone(axes[0]);
      const ay = applyDeadzone(axes[1]);
      const linear = deadman ? -ay * speed.linear : 0;
      const angular = deadman ? -ax * speed.angular : 0;

      const buttonMap = {
        claim: pressed(pad, 0),
        release: pressed(pad, 1),
        cancelNav: pressed(pad, 2),
        switchCamera: pressed(pad, 3)
      };
      Object.keys(buttonMap).forEach((name) => {
        const now = buttonMap[name];
        const before = !!this.previousButtons[name];
        if (now && !before && !this.locked) {
          this._emitAction(name, { source: "browser", rawIndex: this._rawIndexFor(name) });
        }
        this.previousButtons[name] = now;
      });
      if (this.previousDeadman && !deadman) this._emitMotion(0, 0);
      this.previousDeadman = deadman;

      this._emitMotion(linear, angular, deadman);
      this._emitState({
        source: "browser",
        connected: true,
        firstSeen,
        deviceId: pad.id,
        deviceName: info.label,
        family: info.family,
        mapping: pad.mapping || "non-standard",
        axes: [ax, ay],
        deadman,
        tier,
        tierLabel: speed.label,
        linear,
        angular,
        note: "浏览器 Gamepad API · 未经过 ROS 真实手柄测试"
      });
    }

    _rawIndexFor(name) {
      return { claim: 0, release: 1, cancelNav: 2, switchCamera: 3 }[name];
    }

    _demoState(extra) {
      const speed = SPEED_TIERS[this.demo.tier] || SPEED_TIERS.medium;
      const deadman = this.demo.connected && this.demo.deadman && !this.locked;
      const ax = applyDeadzone(this.demo.axes[0]);
      const ay = applyDeadzone(this.demo.axes[1]);
      const linear = deadman ? -ay * speed.linear : 0;
      const angular = deadman ? -ax * speed.angular : 0;
      const base = {
        source: this.demo.connected ? "demo" : "none",
        connected: this.demo.connected,
        deviceId: "W2.67-DEMO-PAD",
        deviceName: this.demo.connected ? "演示手柄" : "未检测到手柄",
        family: "demo",
        mapping: "demo",
        axes: [ax, ay],
        deadman,
        tier: speed.key,
        tierLabel: speed.label,
        linear,
        angular,
        note: this.demo.connected
          ? "演示输入 · 非真实设备 · 不发送 ROS 指令"
          : "未检测到手柄"
      };
      return Object.assign(base, extra || {});
    }

    enterDemo() {
      this.demo.connected = true;
      this.source = "demo";
      this._emitState(this._demoState({ firstSeen: true }));
      this._emitMotion(0, 0, false);
    }

    exitDemo() {
      this.demo.connected = false;
      this.demo.deadman = false;
      this.demo.axes = [0, 0];
      this.source = "none";
      this._emitMotion(0, 0);
      this._emitState(this._demoState({ disconnected: true }));
    }

    setDemoInput(patch) {
      if (!this.demo.connected) this.enterDemo();
      if (patch.deadman != null) this.demo.deadman = !!patch.deadman;
      if (patch.tier) this.demo.tier = patch.tier;
      if (patch.axes) this.demo.axes = [Number(patch.axes[0]) || 0, Number(patch.axes[1]) || 0];
      const deadman = this.demo.deadman && !this.locked;
      const speed = SPEED_TIERS[this.demo.tier] || SPEED_TIERS.medium;
      const ax = applyDeadzone(this.demo.axes[0]);
      const ay = applyDeadzone(this.demo.axes[1]);
      this._emitMotion(
        deadman ? -ay * speed.linear : 0,
        deadman ? -ax * speed.angular : 0,
        deadman
      );
      this._emitState(this._demoState({}));
    }

    pressDemo(name) {
      if (!this.demo.connected) this.enterDemo();
      if (this.locked) return;
      if (name === "claim" || name === "release" || name === "cancelNav" || name === "switchCamera") {
        this._emitAction(name, { source: "demo", rawIndex: this._rawIndexFor(name) });
      }
    }

    _emitMotion(linear, angular, deadman) {
      this.onMotion({
        linear: Number(linear.toFixed(3)),
        angular: Number(angular.toFixed(3)),
        deadman: !!deadman,
        source: this.source
      });
    }

    _emitAction(name, meta) {
      this.onAction(name, {
        source: meta.source,
        rawIndex: meta.rawIndex,
        deviceId: meta.source === "demo" ? "W2.67-DEMO-PAD" : (this.realPad ? this.realPad.id : "")
      });
    }

    _emitState(next) {
      const state = next.source ? next : this._currentState(next);
      if (state == null) return;
      const signature = JSON.stringify([
        state.source, state.connected, state.deviceId, state.deadman,
        state.tier, state.linear, state.angular, state.note
      ]);
      if (signature === this.last) return;
      this.last = signature;
      this.onState(state);
    }

    _currentState(extra) {
      if (this.source === "demo") return this._demoState(extra);
      if (this.source === "browser" && this.realPad) {
        return {
          source: "browser",
          connected: true,
          deviceId: this.realPad.id,
          deviceName: identify(this.realPad.id).label,
          family: identify(this.realPad.id).family,
          mapping: this.realPad.mapping || "non-standard",
          deadman: false,
          tier: "medium",
          tierLabel: "中速",
          linear: 0,
          angular: 0,
          note: "浏览器 Gamepad API"
        };
      }
      return {
        source: "none", connected: false, deviceId: "", deviceName: "未检测到手柄",
        family: "none", mapping: "none", deadman: false, tier: "medium",
        tierLabel: "中速", linear: 0, angular: 0,
        note: "连接后自动识别；演示输入不代表真实设备"
      };
    }

    destroy() {
      if (this.timer) clearInterval(this.timer);
      window.removeEventListener("gamepadconnected", this._onConnected);
      window.removeEventListener("gamepaddisconnected", this._onDisconnected);
    }
  }

  window.W267Gamepad = {
    GamepadController,
    MAPPING,
    SPEED_TIERS,
    identify
  };
})();
