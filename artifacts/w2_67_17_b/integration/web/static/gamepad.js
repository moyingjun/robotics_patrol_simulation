const BUTTON_INDEX = { A: 0, B: 1, X: 2, Y: 3, LB: 4, RB: 5, LT: 6 };
const ACTIONS = ["A", "B", "X", "Y"];
const FRAME_INTERVAL_MS = 50;
const INPUT_TIMEOUT_MS = 250;
const SWITCHING = new Set(["SWITCH_REQUESTED", "QUIESCING", "SETTLING", "AUTHORITY_TRANSFER"]);

function axis(value) {
  return Number.isFinite(value) ? Math.max(-1, Math.min(1, value)) : 0;
}

function decode(pad) {
  const axes = Array.from(pad.axes || [], axis);
  const buttons = Object.fromEntries(Object.entries(BUTTON_INDEX).map(([name, index]) => {
    const button = pad.buttons?.[index];
    return [name, name === "LT" ? button?.value > 0.5 : button?.pressed === true];
  }));
  return {
    name: pad.id || "浏览器手柄", index: pad.index, axes, buttons,
    mapped: pad.mapping === "standard" && Number.isFinite(pad.axes?.[0]) &&
      Number.isFinite(pad.axes?.[1]) && pad.buttons?.length >= 7,
    deadman: buttons.LB,
    gear: buttons.LT ? "LOW" : buttons.RB ? "HIGH" : "MEDIUM",
  };
}

async function postTeleop(payload, options) {
  const response = await fetch("/api/w2/teleop", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
    ...options,
  });
  if (response.status >= 500) throw new Error("驾驶服务不可用");
  return response.json();
}

export function mountGamepad({
  root,
  cameraElement,
  onCancelNavigation,
  onToggleCamera,
  onState,
  request = postTeleop,
  win = window,
  doc = document,
  nav = win.navigator,
  clientId = "c5-" + (win.crypto?.randomUUID?.() || Math.random().toString(36).slice(2)),
} = {}) {
  let status = null;
  let runId = null;
  let statusAt = -Infinity;
  let stopped = false;
  let networkFailed = false;
  let destroyed = false;
  let focused = doc.hasFocus();
  let pad = null;
  let usb = null;
  let usbBaseline = null;
  let lease = null;
  let claiming = null;
  let releasing = null;
  let flight = null;
  let epoch = 0;
  let lastState = "";
  let notice = "";
  let raf = null;
  let pageActive = true;
  const now = () => win.performance.now();
  const view = root && createView(root);

  function active() {
    return !destroyed && pageActive && focused && !doc.hidden && doc.hasFocus() &&
      nav.onLine !== false && !networkFailed && !!status && !stopped;
  }

  function available() {
    return active() && status.mode?.current === "TELEOP" &&
      !status.mode?.switch?.busy && !SWITCHING.has(status.mode?.switch?.phase);
  }

  function state() {
    const online = nav.onLine !== false && !networkFailed && !!status;
    const remaining = lease ?
      Math.max(0, (lease.source === "ros_joy" ? 350 : INPUT_TIMEOUT_MS) - (now() - lease.lastInputAt)) : 0;
    return {
      browser: pad, usb, source: lease?.source ?? null,
      owner: lease ? lease.source + "/" + clientId : status?.teleop?.lease_client ?? null,
      claiming: claiming?.source ?? null, online,
      focused: pageActive && focused && !doc.hidden && doc.hasFocus(),
      stopped, remainingMs: Math.ceil(remaining / 50) * 50,
      twist: (lease?.source === "ros_joy" ? usb?.twist : lease?.twist) || [0, 0], notice,
    };
  }

  function render() {
    const value = state();
    const encoded = JSON.stringify(value);
    if (encoded === lastState) return;
    lastState = encoded;
    view?.render(value);
    onState?.(value);
  }

  function send(payload, { timeout = 600, keepalive = false, controller = new AbortController() } = {}) {
    const timer = win.setTimeout(() => controller.abort(), timeout);
    return Promise.resolve().then(() => request(payload, { signal: controller.signal, keepalive }))
      .finally(() => win.clearTimeout(timer));
  }

  function releaseRemote(oldLease, reason) {
    const completion = send({
      run_id: oldLease.runId, op: "release", session: oldLease.session, reason,
    }, { keepalive: true }).catch(() => {});
    releasing = completion;
    return completion.finally(() => {
      if (releasing === completion) releasing = null;
    });
  }

  function release(reason = "operator", message = "") {
    epoch += 1;
    const previous = lease;
    lease = null;
    flight?.abort();
    flight = null;
    if (message) notice = message;
    render();
    return previous ? releaseRemote(previous, reason) : Promise.resolve();
  }

  function inputAvailable(source) {
    return source === "browser_gamepad" ? pad?.mapped :
      source === "ros_joy" && usb?.connected && usb?.deadman;
  }

  async function claim(source = "browser_gamepad") {
    if (!available() || lease || claiming || releasing || !inputAvailable(source)) return false;
    const attempt = { source, runId, epoch, started: now() };
    claiming = attempt;
    notice = "";
    render();
    try {
      const answer = await send({ run_id: attempt.runId, op: "claim", source, client: clientId });
      if (!answer?.ok || typeof answer.session !== "string" || !answer.session) {
        if (attempt.epoch === epoch) notice = answer?.error || "接管被拒绝";
        return false;
      }
      // The lease starts when the host answers, not when the request was sent:
      // a slow claim must not hand us an already-expired input window.
      const acquired = { ...attempt, session: answer.session, lastInputAt: now(), nextAt: 0 };
      if (attempt.epoch !== epoch || !available() || !inputAvailable(source)) {
        await releaseRemote(acquired, "claim_invalidated");
        return false;
      }
      lease = acquired;
      sendFrame(now());
      return true;
    } catch {
      if (attempt.epoch === epoch) {
        networkFailed = true;
        await release("network_error", "驾驶服务连接中断");
      }
      return false;
    } finally {
      claiming = null;
      render();
    }
  }

  function sendFrame(at) {
    if (!lease || flight || at < lease.nextAt) return;
    const current = lease;
    const payload = { run_id: current.runId, session: current.session };
    if (current.source === "browser_gamepad") {
      if (!pad?.mapped) return;
      const { axes, buttons, deadman } = pad;
      Object.assign(payload, {
        op: "gamepad", forward: deadman ? -axes[1] : 0, left: deadman ? -axes[0] : 0,
        buttons: ["LB", "RB", "LT"].filter(name => buttons[name]),
        low: buttons.LT, connected: true, focused: true,
      });
    } else {
      payload.op = "usb_heartbeat";
    }
    current.nextAt = at + FRAME_INTERVAL_MS;
    const controller = new AbortController();
    flight = controller;
    void send(payload, { timeout: 200, controller }).then(answer => {
      if (lease !== current) return;
      if (!answer?.ok) {
        void release("input_rejected", answer?.error || "驾驶租约已回收");
        return;
      }
      current.lastInputAt = at;
      if (Array.isArray(answer.twist)) current.twist = answer.twist;
      render();
    }).catch(() => {
      if (lease !== current) return;
      networkFailed = true;
      void release("network_error", "驾驶服务连接中断");
    }).finally(() => {
      if (flight === controller) flight = null;
    });
  }

  function ownership(source) {
    return lease?.source === source || (claiming?.source === source && claiming.epoch === epoch);
  }

  function action(callback) {
    const origin = runId;
    void Promise.resolve().then(() => {
      if (active() && runId === origin) return callback({ runId, status });
    }).then(answer => {
      if (answer?.ok === false) {
        notice = answer.error || "操作被拒绝";
        render();
      }
    }).catch(error => {
      notice = error.message || "操作失败";
      render();
    });
  }

  function handleButtons(source, edges, held) {
    if (!active()) return;
    if (edges.B || held.B) {
      if (ownership(source)) void release("gamepad_b", "已交还控制权");
      return;
    }
    if (edges.X) action(onCancelNavigation || (({ runId }) => send({
      run_id: runId, op: "cancel_navigation",
    }, { timeout: 1000 })));
    else if (edges.A) void claim(source);
    if (edges.Y) {
      if (onToggleCamera) action(onToggleCamera);
      else if (cameraElement) cameraElement.hidden = !cameraElement.hidden;
      else notice = "相机切换尚未接线";
    }
  }

  function step() {
    const previous = pad;
    try {
      const pads = Array.from(nav.getGamepads?.() || []).filter(item => item?.connected);
      const selected = pads.find(item => item.index === previous?.index && item.id === previous.name) ||
        pads.find(item => item.mapping === "standard") || pads[0];
      pad = selected ? decode(selected) : null;
    } catch {
      pad = null;
    }
    const same = previous && pad && previous.index === pad.index && previous.name === pad.name;
    if (ownership("browser_gamepad")) {
      if (!same || !pad?.mapped) void release("gamepad_disconnected", "浏览器手柄已断开");
      else if (previous.deadman && !pad.deadman) void release("deadman_released", "LB 已松开");
    }
    if (lease && !available()) void release("control_unavailable");
    if (pad?.mapped) {
      // The first sample after a reload is also the button press that lets
      // Chrome expose the pad at all; treat it as an edge so a single A press
      // can claim instead of being swallowed as the wake-up gesture.
      const before = same ? previous.buttons : {};
      const edges = Object.fromEntries(ACTIONS.map(name => [name, pad.buttons[name] && !before[name]]));
      handleButtons("browser_gamepad", edges, pad.buttons);
    }
    if (lease) {
      const limit = lease.source === "ros_joy" ? 350 : INPUT_TIMEOUT_MS;
      if (now() - lease.lastInputAt >= limit) void release("input_timeout", "驾驶输入已超时");
      else sendFrame(now());
    }
    render();
  }

  function updateStatus(snapshot) {
    if (destroyed) return;
    if (!snapshot?.run_id) {
      status = null;
      usb = null;
      usbBaseline = null;
      void release("status_unavailable", "驾驶状态连接中断");
      return;
    }
    if (runId !== snapshot.run_id) {
      if (runId) void release("run_changed");
      runId = snapshot.run_id;
      statusAt = -Infinity;
      stopped = false;
      usbBaseline = null;
    }
    if (Number.isFinite(snapshot.now)) {
      if (snapshot.now <= statusAt) return;
      statusAt = snapshot.now;
    }
    status = snapshot;
    networkFailed = false;
    // A reload or a transient poll gap leaves this notice behind; a live
    // snapshot proves the driving path is back, so drop the stale warning.
    if (notice === "驾驶状态连接中断") notice = "";
    if (snapshot.system?.stop_latched) stop();
    if (!available() && (lease || claiming)) void release("control_unavailable");
    usb = snapshot.teleop?.usb || null;
    if (ownership("ros_joy") && (!usb?.connected || !usb.deadman)) {
      void release("usb_deadman_or_disconnect", "USB Deadman 已松开或手柄已断开");
    }
    const last = usbBaseline;
    usbBaseline = active() && usb?.connected ? usb : null;
    if (last && usbBaseline && last.stream_id === usb.stream_id) {
      const edges = Object.fromEntries(ACTIONS.map(name => [
        name, (usb.presses?.[name] || 0) > (last.presses?.[name] || 0),
      ]));
      handleButtons("ros_joy", edges, usb.buttons || {});
    }
    render();
  }

  function stop() {
    if (stopped) return;
    stopped = true;
    usbBaseline = null;
    void release("stop_latched", "STOP 已锁存");
  }

  function suspend(reason) {
    pad = null;
    usbBaseline = null;
    void release(reason);
  }

  const listeners = [
    [win, "gamepadconnected", step],
    [win, "gamepaddisconnected", event => {
      if (event.gamepad?.index === pad?.index) {
        pad = null;
        if (ownership("browser_gamepad")) void release("gamepad_disconnected", "浏览器手柄已断开");
      }
      step();
    }],
    [win, "blur", () => { focused = false; suspend("page_blur"); }],
    [win, "focus", () => { focused = true; usbBaseline = null; step(); }],
    [win, "offline", () => { networkFailed = true; suspend("network_offline"); }],
    [win, "pagehide", () => { pageActive = false; suspend("pagehide"); }],
    [win, "pageshow", () => { pageActive = true; suspend("pageshow"); step(); }],
    [doc, "visibilitychange", () => { if (doc.hidden) suspend("page_hidden"); else step(); }],
  ];
  for (const [target, event, callback] of listeners) target.addEventListener(event, callback);
  function loop() {
    step();
    if (!destroyed) raf = win.requestAnimationFrame(loop);
  }
  loop();

  return {
    claim, release, updateStatus, stop, getState: state,
    destroy() {
      if (destroyed) return;
      destroyed = true;
      win.cancelAnimationFrame(raf);
      for (const [target, event, callback] of listeners) target.removeEventListener(event, callback);
      void release("unmounted");
      view?.destroy();
    },
  };
}

function createView(root) {
  const doc = root.ownerDocument;
  const panel = doc.createElement("section");
  panel.className = "c5-gamepad";
  panel.setAttribute("aria-label", "手柄输入");
  root.append(panel);
  const summary = doc.createElement("p");
  summary.className = "c5-gamepad__summary";
  panel.append(summary);
  const rows = ["浏览器 Gamepad", "USB /joy"].map(label => {
    const row = doc.createElement("div");
    row.className = "c5-gamepad__device";
    const title = doc.createElement("strong");
    title.textContent = label;
    const detail = doc.createElement("span");
    const controls = doc.createElement("div");
    controls.className = "c5-gamepad__buttons";
    const keys = Object.keys(BUTTON_INDEX).map(name => {
      const key = doc.createElement("span");
      key.textContent = name;
      controls.append(key);
      return [name, key];
    });
    row.append(title, detail, controls);
    panel.append(row);
    return { row, detail, keys };
  });
  const message = doc.createElement("p");
  message.className = "c5-gamepad__message";
  message.setAttribute("role", "status");
  panel.append(message);
  const setText = (element, value) => {
    if (element.textContent !== value) element.textContent = value;
  };
  return {
    render(value) {
      const source = { browser_gamepad: "浏览器手柄", ros_joy: "USB 手柄" }[value.source];
      const text = value.stopped ? "STOP 已锁存" : !value.online ? "网络未连接" :
        source ? source + " · 租约约 " + value.remainingMs + " ms" :
          value.claiming ? "正在申请控制权" : value.owner ? "控制权 " + value.owner : "未接管";
      setText(summary, text + (value.focused ? " · 页面前台" : " · 页面失焦") +
        " · 速度请求 " + value.twist.map(number => Number(number).toFixed(2)).join(" / "));
      for (const [i, pad] of [value.browser, value.usb?.connected ? value.usb : null].entries()) {
        const { row, detail, keys } = rows[i];
        row.dataset.connected = String(!!pad);
        setText(detail, pad ? [
          pad.name, pad.simulated ? "软件注入" : "", pad.mapped === false ? "映射不受支持" : "",
          "摇杆 " + (pad.axes || []).map(number => Number(number).toFixed(2)).join(" / "),
          "LB " + (pad.deadman ? "已启用" : "已释放"),
          { LOW: "低速", MEDIUM: "中速", HIGH: "高速" }[pad.gear],
        ].filter(Boolean).join(" · ") : i === 0
          ? "未连接 · 点一下页面后按任意手柄键唤醒"
          : "未连接");
        for (const [name, key] of keys) {
          const pressed = pad?.buttons?.[name] === true;
          key.dataset.pressed = String(pressed);
          key.setAttribute("aria-label", name + (pressed ? " 按下" : " 松开"));
        }
      }
      const hint = !value.source && value.browser?.mapped
        ? "按 A 接管控制权；按住 LB 才可行驶，松开 LB 立即停车。"
        : "";
      setText(message, value.notice || hint);
      message.hidden = !(value.notice || hint);
    },
    destroy() { panel.remove(); },
  };
}
