/* W2.67 UI prototype — keyboard manual-driving input.
 *
 * WASD and the arrow keys drive the simulated robot only while:
 *   - mode B is visible,
 *   - 人工遥控 owns control, and
 *   - the keyboard input source is selected.
 *
 * Holding a movement key is the keyboard equivalent of the gamepad Deadman:
 * releasing every key emits zero velocity on the next 50 ms poll.  Blur,
 * hidden tab, an open modal or a stop lock also clears the keys.  This is a
 * browser-level demo only; it never sends ROS commands.
 */
(function () {
  "use strict";

  const DRIVE_CODES = {
    KeyW: "forward", ArrowUp: "forward",
    KeyS: "back", ArrowDown: "back",
    KeyA: "left", ArrowLeft: "left",
    KeyD: "right", ArrowRight: "right"
  };
  const KEY_LABEL = {
    KeyW: "W", ArrowUp: "↑", KeyS: "S", ArrowDown: "↓",
    KeyA: "A", ArrowLeft: "←", KeyD: "D", ArrowRight: "→"
  };
  const SPEEDS = {
    medium: { key: "medium", label: "中速", linear: 0.18, angular: 0.80 },
    high: { key: "high", label: "高速", linear: 0.30, angular: 1.20 }
  };

  function isFormTarget(target) {
    if (!target) return false;
    const tag = (target.tagName || "").toLowerCase();
    return tag === "input" || tag === "select" || tag === "textarea" || target.isContentEditable;
  }

  class KeyboardController {
    constructor(options) {
      const opts = options || {};
      this.onMotion = opts.onMotion || function () {};
      this.onState = opts.onState || function () {};
      this.isBlocked = opts.isBlocked || function () { return false; };
      this.armed = false;
      this.locked = false;
      this.keys = new Set();
      this.highSpeed = false;
      this.lastSignature = "";
      this._onKeyDown = this._onKeyDown.bind(this);
      this._onKeyUp = this._onKeyUp.bind(this);
      this._onBlur = this._onBlur.bind(this);
      this._onVisibility = this._onVisibility.bind(this);
      window.addEventListener("keydown", this._onKeyDown);
      window.addEventListener("keyup", this._onKeyUp);
      window.addEventListener("blur", this._onBlur);
      document.addEventListener("visibilitychange", this._onVisibility);
      this.timer = setInterval(() => this._poll(), 50);
    }

    setArmed(armed) {
      const next = !!armed;
      if (next === this.armed) {
        this._emitState();
        return;
      }
      this.armed = next;
      if (!this.armed) this._clear(true);
      else this._emitState();
    }

    setLocked(locked) {
      this.locked = !!locked;
      if (this.locked) this._clear(true);
      else this._emitState();
    }

    getState() {
      const speed = SPEEDS[this.highSpeed ? "high" : "medium"];
      const enabled = this._enabled();
      const active = enabled && this.keys.size > 0;
      const linear = enabled ? this._linear(speed) : 0;
      const angular = enabled ? this._angular(speed) : 0;
      return {
        source: "keyboard",
        connected: true,
        active,
        armed: this.armed,
        locked: this.locked,
        keys: Array.from(this.keys).map((code) => KEY_LABEL[code] || code),
        deadman: active,
        tier: speed.key,
        tierLabel: speed.label,
        linear,
        angular,
        note: "键盘输入 · 浏览器事件 · 未经 ROS 真实设备测试"
      };
    }

    _enabled() {
      return this.armed && !this.locked && !this.isBlocked();
    }

    _linear(speed) {
      let value = 0;
      this.keys.forEach((code) => {
        if (DRIVE_CODES[code] === "forward") value += 1;
        if (DRIVE_CODES[code] === "back") value -= 1;
      });
      return Math.max(-1, Math.min(1, value)) * speed.linear;
    }

    _angular(speed) {
      let value = 0;
      this.keys.forEach((code) => {
        if (DRIVE_CODES[code] === "left") value += 1;
        if (DRIVE_CODES[code] === "right") value -= 1;
      });
      return Math.max(-1, Math.min(1, value)) * speed.angular;
    }

    _onKeyDown(event) {
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      if (isFormTarget(event.target)) return;
      if (event.code === "ShiftLeft" || event.code === "ShiftRight") {
        if (this.highSpeed) return;
        this.highSpeed = true;
        if (this._enabled()) this._emitMotion();
        return;
      }
      if (!DRIVE_CODES[event.code]) return;
      if (!this._enabled()) return;
      event.preventDefault();
      if (!this.keys.has(event.code)) {
        this.keys.add(event.code);
        this._emitMotion();
      }
    }

    _onKeyUp(event) {
      if (event.code === "ShiftLeft" || event.code === "ShiftRight") {
        if (!this.highSpeed) return;
        this.highSpeed = false;
        if (this._enabled()) this._emitMotion();
        return;
      }
      if (!DRIVE_CODES[event.code]) return;
      if (!this.keys.has(event.code)) return;
      this.keys.delete(event.code);
      this._emitMotion();
    }

    _onBlur() {
      this._clear(true);
    }

    _onVisibility() {
      if (document.hidden) this._clear(true);
    }

    _clear(emit) {
      const had = this.keys.size > 0;
      this.keys.clear();
      if (emit && (had || this.armed)) {
        this._emitMotion(0, 0, false);
        this._emitState();
      }
    }

    _poll() {
      if (!this._enabled() && this.keys.size > 0) {
        this._clear(true);
        return;
      }
      if (this._enabled()) this._emitState();
    }

    _emitMotion(linear, angular, deadman) {
      const speed = SPEEDS[this.highSpeed ? "high" : "medium"];
      const enabled = this._enabled();
      const lin = linear == null ? (enabled ? this._linear(speed) : 0) : linear;
      const ang = angular == null ? (enabled ? this._angular(speed) : 0) : angular;
      const dead = deadman == null ? (enabled && this.keys.size > 0) : deadman;
      this.onMotion({
        linear: Number(lin.toFixed(3)),
        angular: Number(ang.toFixed(3)),
        deadman: !!dead,
        source: "keyboard"
      });
      this._emitState();
    }

    _emitState() {
      const state = this.getState();
      const signature = JSON.stringify([
        state.active, state.armed, state.locked, state.keys,
        state.tier, state.linear, state.angular
      ]);
      if (signature === this.lastSignature) return;
      this.lastSignature = signature;
      this.onState(state);
    }

    destroy() {
      if (this.timer) clearInterval(this.timer);
      window.removeEventListener("keydown", this._onKeyDown);
      window.removeEventListener("keyup", this._onKeyUp);
      window.removeEventListener("blur", this._onBlur);
      document.removeEventListener("visibilitychange", this._onVisibility);
    }
  }

  window.W267Keyboard = {
    KeyboardController,
    DRIVE_CODES,
    SPEEDS
  };
})();
