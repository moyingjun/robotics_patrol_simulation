/* W2.67 UI prototype — application controller.
 *
 * Everything dynamic in this page is demonstration data produced by
 * W267_ADAPTERS.MockAdapter.  No ROS 2 node, Nav2 action, Gazebo process or
 * real gamepad-to-robot path is used.  The 3D view is synthetic, the map is
 * an offline copy of the real W2.57 SLAM grid, and every goal is validated
 * against that OccupancyGrid (occupied / unknown / clearance / path).
 */
(function () {
  "use strict";

  const M = window.W267MapEngine;
  const A = window.W267_ADAPTERS;
  const G = window.W267Gamepad;
  const K = window.W267Keyboard;
  const DATA = window.W267_MAP;
  const PARAMS = new URLSearchParams(window.location.search);

  const TRAVEL_SECONDS = 6;
  const OBSERVE_SECONDS = 3;

  const $ = (id) => document.getElementById(id);
  const el = (id) => document.getElementById(id);

  function pad2(n) { return String(n).padStart(2, "0"); }
  function timeNow() {
    const d = new Date();
    return pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
  }
  function fmtDuration(seconds) {
    const s = Math.max(0, Math.round(seconds));
    return pad2(Math.floor(s / 60)) + ":" + pad2(s % 60);
  }
  function fmtEta(seconds) {
    const s = Math.max(0, Math.round(seconds));
    if (s < 60) return s + " 秒";
    return Math.floor(s / 60) + " 分 " + (s % 60) + " 秒";
  }
  function stateLabel(state) {
    return state === "occupied" ? "占用" : state === "empty" ? "空置" :
      state === "unknown" ? "未知" : "待检";
  }

  const grid = new M.Grid(DATA);
  const planner = new M.Planner(grid);
  const adapter = new A.MockAdapter({ grid, planner, latency: 140 });
  adapter.attach(grid, planner);

  const ROUTE = [
    { x: DATA.home.x, y: DATA.home.y },
    ...DATA.stations.map((s) => ({ x: s.x, y: s.y })),
    { x: DATA.home.x, y: DATA.home.y }
  ];

  /* ------------------------------------------------------------------ */
  /* State                                                               */
  /* ------------------------------------------------------------------ */
  const a = {
    scenario: "SCN-A",
    phase: "idle",          // idle | travel | observe | paused | done
    running: false,
    progressT: 0,
    nextStop: 1,
    observeRemain: 0,
    activeStation: null,
    status: {},
    verified: new Set(),
    anomalies: [],
    inventory: A.inventoryFor("SCN-A"),
    elapsed: 0,
    voiceEnabled: true,
    lastVoice: "语音就绪，等待巡检事件",
    logs: [],
    tickAccum: 0
  };

  const b = {
    pose: { x: DATA.home.x, y: DATA.home.y, yaw: 0 },
    battery: 86,
    navState: "IDLE",       // IDLE PREVIEW PLANNING NAVIGATING REPLANNING ARRIVED CANCELED STOPPED BLOCKED FAULT
    owner: "NONE",          // NONE NAV2 TELEOP STOPPED FAULT
    pick: null,
    goal: null,
    lastReject: null,
    path: null,
    navDistance: 0,
    navDuration: 0,
    navStart: 0,
    pathFraction: 0,
    obstacle: null,
    stopped: false,
    fault: false,
    stopping: false,
    stopFailed: false,
    stopPhase: "idle",
    stopHasNav: false,
    stopFailNext: false,
    stopSeq: 0,
    stopTimers: [],
    inputSource: "none",
    keyboard: null,
    teleopMotion: { linear: 0, angular: 0, deadman: false },
    overlayLock: false,
    hiddenAt: null,
    mapVersion: 1,
    mappingState: "mapping",
    mapUpdatedAt: Date.now(),
    cameraView: "front",
    pad: null,
    padMotion: { linear: 0, angular: 0, deadman: false },
    velocity: { linear: 0, angular: 0 },
    teleopAccum: 0,
    logs: [],
    visionStation: null,
    replanTimer: null,
    mapTimer: null,
    starting: false,
    freeze: false
  };

  let currentMode = "b";
  let gamepad = null;
  let keyboard = null;
  let toastTimer = null;
  let drawerView = false;
  let modalMotionLock = false;
  let drawerMotionLock = false;

  function sleep(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  /* ------------------------------------------------------------------ */
  /* Log / toast / modal helpers                                         */
  /* ------------------------------------------------------------------ */
  function addLog(list, container, text, level) {
    list.push({ time: timeNow(), text, level: level || "" });
    if (list.length > 80) list.shift();
    renderLogs(list, container);
  }

  function renderLogs(list, container) {
    if (!container) return;
    container.innerHTML = list.slice(-10).map((row) =>
      '<div class="log-row ' + row.level + '"><span class="t">' + row.time +
      '</span><span>' + row.text + "</span></div>"
    ).join("");
    container.scrollTop = container.scrollHeight;
  }

  function toast(text, kind) {
    const box = $("toast");
    box.textContent = text;
    box.className = "toast" + (kind ? " " + kind : "");
    box.hidden = false;
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { box.hidden = true; }, 3800);
  }

  let modalCloseHandler = null;

  function lockOverlayMotion() {
    if (b.overlayLock) return;
    b.overlayLock = true;
    if (b.owner === "TELEOP") {
      b.teleopMotion = { linear: 0, angular: 0, deadman: false };
      b.velocity = { linear: 0, angular: 0 };
      if (keyboard) keyboard.setArmed(false);
      gamepad.setLocked(true);
      camB.setMotion(0, 0);
      renderB();
    }
  }

  function unlockOverlayMotion() {
    b.overlayLock = false;
    const locked = b.stopped || b.fault || b.stopping || b.stopFailed;
    if (gamepad) gamepad.setLocked(locked);
    if (keyboard) {
      keyboard.setLocked(locked);
      keyboard.setArmed(!locked && b.owner === "TELEOP" && b.inputSource === "keyboard");
    }
    if (b.owner === "TELEOP") {
      b.velocity = { linear: 0, angular: 0 };
      b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    }
    renderB();
  }

  function openModal(opts) {
    if (opts.allowDriving !== true) {
      lockOverlayMotion();
      modalMotionLock = true;
    }
    const modal = $("modal");
    modal.classList.toggle("wide", !!opts.wide);
    $("modalTitle").textContent = opts.title;
    $("modalBody").innerHTML = opts.body || "";
    const foot = $("modalFoot");
    foot.innerHTML = "";
    (opts.buttons || [{ label: "关闭" }]).forEach((spec) => {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.textContent = spec.label;
      if (spec.className) btn.className = spec.className;
      btn.addEventListener("click", () => {
        if (spec.onClick) spec.onClick();
        if (spec.close !== false) closeModal();
      });
      foot.appendChild(btn);
    });
    $("modalLayer").hidden = false;
    if (opts.onOpen) opts.onOpen();
    modalCloseHandler = opts.onClose || null;
  }

  function closeModal() {
    $("modalLayer").hidden = true;
    $("modalBody").innerHTML = "";
    if (modalCloseHandler) { modalCloseHandler(); modalCloseHandler = null; }
    if (modalMotionLock) {
      modalMotionLock = false;
      unlockOverlayMotion();
    }
  }

  /* ------------------------------------------------------------------ */
  /* Views / cameras                                                     */
  /* ------------------------------------------------------------------ */
  const viewA = new M.MapView($("mapA"), grid, {
    mode: "a",
    onPick: () => {}
  });
  viewA.setRoute(ROUTE);
  viewA.setPose(DATA.home.x, DATA.home.y, 0);
  viewA.setRouteProgress(0);
  viewA.setStationStatus({});

  const viewB = new M.MapView($("mapB"), grid, {
    mode: "b",
    onPick: (world) => pickGoal(world.x, world.y)
  });
  viewB.setPose(DATA.home.x, DATA.home.y, 0);
  viewB.setMapping(true);

  const camA = new W267Camera.CameraView($("camA"), { scene: "observation" });
  const camB = new W267Camera.CameraView($("camB"), { scene: "fpv" });
  camB.setView("front");

  grid.setRobotPose(DATA.home.x, DATA.home.y, 0);

  /* ------------------------------------------------------------------ */
  /* Mode A                                                              */
  /* ------------------------------------------------------------------ */
  function stationSlots(stationId, inventory) {
    return (inventory || a.inventory).slots.filter((slot) => slot.bay === stationId);
  }

  function activateStation(station) {
    a.activeStation = station.id;
    a.status[station.id] = "active";
    const slots = stationSlots(station.id);
    camA.setObservation(station.id, slots, a.inventory.scenarioLabel);
    $("aCamHud").textContent = "CAM 01 · " + station.id;
    $("aCamCaption").textContent = station.id + " 观察位 · 正在识别货位标记（演示）";
  }

  function renderA() {
    const doneCount = Object.values(a.status).filter((s) => s === "done").length;
    const paused = a.phase === "paused";
    const running = a.running && !paused;
    const badge = $("aMissionBadge");
    const stateText = $("aStateText");
    const dot = $("aStateDot");

    let badgeText = "待机";
    let badgeClass = "pill muted";
    let dotClass = "dot muted";
    let text = "待机 · 等待开始巡检";
    if (paused) {
      badgeText = "已暂停"; badgeClass = "pill amber"; dotClass = "dot amber";
      text = "已暂停 · 观察 " + (a.activeStation || "—");
    } else if (a.phase === "done") {
      badgeText = "已完成"; badgeClass = "pill ok"; dotClass = "dot ok";
      text = "巡检完成 · 4 个观察位";
    } else if (a.running) {
      badgeText = "巡检中"; badgeClass = "pill ok"; dotClass = "dot ok";
      if (a.phase === "observe" && a.activeStation) {
        text = "巡检中 · 观察 " + a.activeStation;
      } else if (a.activeStation) {
        text = "巡检中 · 前往 " + a.activeStation;
      } else {
        text = "巡检中 · 前往下一观察位";
      }
    } else if (a.progressT > 0) {
      badgeText = "已停止"; badgeClass = "pill muted"; dotClass = "dot muted";
      text = "巡检已停止";
    }
    badge.textContent = badgeText;
    badge.className = badgeClass;
    dot.className = dotClass;
    stateText.textContent = text;

    $("aProgressBar").style.width = ((doneCount / DATA.stations.length) * 100).toFixed(1) + "%";
    $("aProgressText").textContent = doneCount + " / " + DATA.stations.length;
    $("aDoneText").textContent = doneCount + " 个观察位";
    $("aVerifiedText").textContent = a.verified.size + " / 16 货位";
    $("aElapsedText").textContent = fmtDuration(a.elapsed);

    let remaining = 0;
    if (a.running) {
      if (a.phase === "observe") remaining += a.observeRemain;
      const stopsLeft = 5 - a.nextStop + 1;
      remaining += Math.max(0, stopsLeft) * TRAVEL_SECONDS;
      remaining += Math.max(0, DATA.stations.length - doneCount - (a.phase === "observe" ? 1 : 0)) * OBSERVE_SECONDS;
    }
    $("aEtaText").textContent = a.running ? fmtEta(remaining) : "—";

    const stationRows = DATA.stations.map((station, index) => {
      const status = a.status[station.id] || "pending";
      const active = status === "active";
      const done = status === "done";
      return '<div class="station-row ' + (active ? "active " : "") + (done ? "done" : "") + '">' +
        '<span class="st-no">' + (done ? "✓" : index + 1) + "</span>" +
        '<span class="st-name">观察位 ' + station.id + "</span>" +
        '<span class="st-state">' + (done ? "已完成" : active ? (paused ? "已暂停" : "进行中") : "未开始") + "</span>" +
        "</div>";
    }).join("");
    $("aStationList").innerHTML = stationRows;

    // Inventory: unverified slots stay visibly pending rather than claiming a state.
    const counts = { occupied: 0, empty: 0, unknown: 0, pending: 0 };
    $("aInventoryGrid").innerHTML = a.inventory.slots.map((slot) => {
      const verified = a.verified.has(slot.id);
      const state = verified ? slot.state : "pending";
      counts[state] += 1;
      const anomaly = verified && slot.anomalies.length > 0;
      const cls = state === "occupied" ? "occ" : state === "empty" ? "emp" :
        state === "unknown" ? "unk" : "pending";
      const label = state === "pending" ? "待检" : (state === "unknown" ? "未知" : stateLabel(state));
      const title = (slot.bin || "无货箱") + " · 标记 " + (slot.marker == null ? "—" : slot.marker);
      return '<div class="inv-item ' + cls + (anomaly ? " anomaly" : "") + '" title="' + title + '">' +
        '<span class="inv-id">' + slot.id + "</span>" +
        '<span class="inv-state">' + label + "</span></div>";
    }).join("");
    let summary = counts.occupied + " 占用 · " + counts.empty + " 空置";
    if (counts.unknown) summary += " · " + counts.unknown + " 未知";
    if (counts.pending) summary += " · " + counts.pending + " 待检";
    $("aInvSummary").textContent = summary;

    const anomalyBox = $("aAnomalyList");
    if (a.anomalies.length === 0) {
      anomalyBox.innerHTML = '<div class="anomaly-empty"><b>' +
        (a.phase === "done" ? "本次未发现异常" : "暂无异常") + "</b>" +
        (a.running ? "巡检进行中，异常会在此汇总。" : "开始巡检后，识别到的异常会显示在这里。") +
        "</div>";
    } else {
      anomalyBox.innerHTML = a.anomalies.map((an) =>
        '<div class="anomaly-item ' + (an.severity === "bad" ? "bad" : "") + '">' +
        '<div class="anomaly-top"><b>' + an.slot + " · " + (an.bin || "无货箱") + "</b>" +
        '<span class="anomaly-type">' + an.type + "</span></div>" +
        '<div class="anomaly-detail">' + an.detail + "</div>" +
        '<div class="anomaly-evidence">' + an.evidence + "</div></div>"
      ).join("");
    }
    const badge2 = $("aAnomalyCount");
    badge2.textContent = String(a.anomalies.length);
    badge2.className = "badge" + (a.anomalies.length ? " has-anomaly" : "");

    $("aStart").disabled = a.running;
    $("aStart").textContent = a.phase === "done" ? "重新巡检" : "开始巡检";
    $("aPause").disabled = !a.running;
    $("aPause").textContent = paused ? "继续" : "暂停";
    $("aStop").disabled = !a.running;
    $("aVoiceText").textContent = a.lastVoice;

    if (a.activeStation) {
      const station = DATA.stations.find((s) => s.id === a.activeStation);
      if (station) {
        $("aCamHud").textContent = "CAM 01 · " + station.id;
        $("aCamCaption").textContent = station.id + " 观察位 · " +
          (paused ? "已暂停" : a.phase === "observe" ? "正在识别货位标记（演示）" : "前往中");
      }
    } else {
      $("aCamHud").textContent = "CAM 01 · 待机";
      $("aCamCaption").textContent = "观察相机 · 等待巡检开始（演示画面）";
    }

    viewA.setRouteProgress(a.progressT);
    viewA.setStationStatus(a.status);
    viewA.setActiveStation(a.activeStation);
    if (currentMode === "a") updateBChips(navStateView());
  }

  function resetA(scenarioId) {
    a.running = false;
    a.phase = "idle";
    a.progressT = 0;
    a.nextStop = 1;
    a.observeRemain = 0;
    a.activeStation = null;
    a.status = {};
    a.verified = new Set();
    a.anomalies = [];
    a.elapsed = 0;
    if (scenarioId) a.scenario = scenarioId;
    a.inventory = A.inventoryFor(a.scenario);
    a.lastVoice = "语音就绪，等待巡检事件";
    a.logs = [];
    camA.setObservation(DATA.stations[0].id, stationSlots(DATA.stations[0].id), a.inventory.scenarioLabel);
    viewA.setPose(DATA.home.x, DATA.home.y, 0);
    viewA.setRouteProgress(0);
    viewA.setStationStatus({});
    viewA.setActiveStation(null);
    renderA();
  }

  function startMission() {
    if (a.running) return;
    if (a.phase === "done" || a.phase === "idle" || a.phase === "stopped") {
      const wasDone = a.phase === "done";
      resetA(a.scenario);
      if (wasDone) a.logs = [];
    }
    a.running = true;
    a.phase = "travel";
    a.nextStop = 1;
    a.progressT = 0;
    a.activeStation = null;
    viewA.setPose(DATA.home.x, DATA.home.y, 0);
    addLog(a.logs, $("aLog"), "开始巡检 · 场景「" + a.inventory.scenarioLabel + "」", "ok");
    addLog(a.logs, $("aLog"), "共 4 个观察位，固定地图与路线", "");
    speak("开始巡检，共四个观察位。");
    toast("巡检已开始（演示）", "ok");
    renderA();
  }

  function pauseMission() {
    if (!a.running) return;
    if (a.phase === "paused") {
      a.phase = a._resumePhase || "travel";
      a.lastVoice = "巡检继续";
      addLog(a.logs, $("aLog"), "巡检继续", "");
      speak("巡检继续。");
    } else {
      a._resumePhase = a.phase;
      a.phase = "paused";
      a.lastVoice = "巡检已暂停";
      addLog(a.logs, $("aLog"), "巡检暂停", "warn");
      speak("巡检已暂停。");
    }
    renderA();
  }

  function stopMission() {
    if (!a.running) return;
    a.running = false;
    a.phase = a.progressT > 0 ? "stopped" : "idle";
    a.activeStation = null;
    Object.keys(a.status).forEach((id) => {
      if (a.status[id] === "active") a.status[id] = "pending";
    });
    a.lastVoice = "巡检已停止";
    addLog(a.logs, $("aLog"), "巡检已停止", "warn");
    speak("巡检已停止。");
    toast("巡检已停止（演示）", "bad");
    renderA();
  }

  function arriveAt(stop) {
    if (stop >= 5) {
      a.phase = "done";
      a.running = false;
      a.activeStation = null;
      addLog(a.logs, $("aLog"), "巡检完成 · 已返回起点", "ok");
      a.lastVoice = "巡检完成，共核验十六个货位。";
      speak("巡检完成，共核验十六个货位。");
      toast("巡检完成（演示）", "ok");
      renderA();
      return;
    }
    const station = DATA.stations[stop - 1];
    a.phase = "observe";
    a.observeRemain = OBSERVE_SECONDS;
    activateStation(station);
    addLog(a.logs, $("aLog"), "到达观察位 " + station.id + "，开始识别", "");
    a.lastVoice = "到达观察位 " + station.id + "，正在识别货位标记。";
    speak("到达观察位 " + station.id + "，正在识别货位标记。");
    renderA();
  }

  function finishObservation() {
    const station = DATA.stations[a.nextStop - 1];
    if (!station) return;
    a.status[station.id] = "done";
    const slots = stationSlots(station.id);
    slots.forEach((slot) => a.verified.add(slot.id));
    a.inventory.anomalies.filter((an) => an.slot.indexOf(station.id + "-") === 0).forEach((an) => {
      if (!a.anomalies.some((x) => x.id === an.id)) a.anomalies.push(an);
    });
    const found = a.anomalies.filter((an) => an.slot.indexOf(station.id + "-") === 0);
    addLog(a.logs, $("aLog"),
      station.id + " 核验完成 · 4 货位" + (found.length ? " · " + found.length + " 项异常" : " · 无异常"),
      found.length ? "warn" : "ok");
    a.lastVoice = found.length
      ? "观察位 " + station.id + " 核验完成，发现 " + found.length + " 项异常。"
      : "观察位 " + station.id + " 核验完成，未发现异常。";
    speak(a.lastVoice);
    a.activeStation = null;
    a.phase = "travel";
    a.nextStop += 1;
    renderA();
  }

  function tickA(dt) {
    if (!a.running || a.phase === "paused" || b.freeze) return;
    a.elapsed += dt;
    if (a.phase === "travel") {
      a.progressT += dt / TRAVEL_SECONDS;
      if (a.progressT >= a.nextStop) {
        a.progressT = a.nextStop;
        arriveAt(a.nextStop);
      }
    } else if (a.phase === "observe") {
      a.observeRemain -= dt;
      if (a.observeRemain <= 0) finishObservation();
    }
    const pose = M.interpolatePolyline(ROUTE, a.progressT);
    viewA.setPose(pose.x, pose.y, pose.yaw);
    a.tickAccum += dt;
    if (a.tickAccum >= 0.2) {
      a.tickAccum = 0;
      renderA();
    }
  }

  function speak(text) {
    a.lastVoice = text;
    if (!a.voiceEnabled || typeof window.speechSynthesis === "undefined") return;
    try {
      window.speechSynthesis.cancel();
      const utter = new SpeechSynthesisUtterance(text);
      utter.lang = "zh-CN";
      utter.rate = 1.02;
      utter.pitch = 1.0;
      window.speechSynthesis.speak(utter);
    } catch (err) {
      // Speech is optional in the prototype.
    }
  }

  function loadScenario(scenarioId) {
    if (a.running) {
      a.running = false;
      a.phase = "idle";
      a.activeStation = null;
    }
    resetA(scenarioId);
    const first = DATA.stations[0];
    camA.setObservation(first.id, stationSlots(first.id), a.inventory.scenarioLabel);
    addLog(a.logs, $("aLog"), "已载入演示场景「" + a.inventory.scenarioLabel + "」", "");
    a.lastVoice = "已切换演示场景：" + a.inventory.scenarioLabel;
    speak(a.lastVoice);
    renderA();
  }

  /* ------------------------------------------------------------------ */
  /* Mode B rendering                                                    */
  /* ------------------------------------------------------------------ */
  function yawLabel(yaw) {
    const deg = (yaw * 180 / Math.PI + 360) % 360;
    const names = ["正东", "东北", "正北", "西北", "正西", "西南", "正南", "东南"];
    return names[Math.round(deg / 45) % 8];
  }

  function navStateView() {
    if (b.stopFailed) return { text: "停止失败", hint: "未收到停止确认，本地输入保持锁定；请重试停止或使用现场急停。", dot: "bad", chip: "停止失败", chipDot: "bad" };
    if (b.stopping) {
      if (b.stopPhase === "canceling") {
        return { text: "正在取消导航", hint: "停止请求已发出；正在取消当前导航目标，等待最终确认。", dot: "amber", chip: "正在取消导航", chipDot: "amber" };
      }
      return { text: "正在请求停止", hint: "正在向运动控制端发送停止请求，本地输入已锁定。", dot: "amber", chip: "正在请求停止", chipDot: "amber" };
    }
    if (b.fault) return { text: "定位异常", hint: "定位异常，运动已禁止；可在高级诊断中清除演示故障。", dot: "bad", chip: "定位异常", chipDot: "bad" };
    if (b.stopped) return { text: "已确认停止", hint: "停止已由演示适配器确认；解除后才能再次导航或接管。", dot: "bad", chip: "停止已确认", chipDot: "bad" };
    if (b.owner === "TELEOP") {
      return { text: "人工控制中", hint: "人工遥控持有控制权；松开手柄 LB 或所有方向键立即停车。", dot: "amber", chip: "人工控制中", chipDot: "amber" };
    }
    switch (b.navState) {
      case "PLANNING":
        return { text: "正在规划路径", hint: "正在基于 OccupancyGrid 校验目标并计算路径。", dot: "amber", chip: "正在规划", chipDot: "amber" };
      case "PREVIEW":
        return { text: "路径已就绪", hint: "预览尚未下发；点击「开始导航」后才进入自主导航。", dot: "teal", chip: "路径预览", chipDot: "teal" };
      case "NAVIGATING":
        return { text: "正在自主导航", hint: "机器人正沿规划路径前往目标，点击地图可修改目标。", dot: "teal", chip: "自主导航中", chipDot: "teal" };
      case "REPLANNING":
        return { text: "遇到障碍，重新规划", hint: "检测到前方障碍，正在重新规划绕行路径。", dot: "amber", chip: "重新规划", chipDot: "amber" };
      case "ARRIVED":
        return { text: "已到达目标", hint: "可继续选择新目标，或切换到人工遥控。", dot: "ok", chip: "已到达目标", chipDot: "ok" };
      case "CANCELED":
        return { text: "已取消导航", hint: "目标已清除，可重新选择空闲区域。", dot: "muted", chip: "已取消", chipDot: "muted" };
      case "BLOCKED":
        return { text: "障碍阻挡，已停止", hint: "无法绕开障碍，机器人已停止；请清除障碍或重新选点。", dot: "bad", chip: "障碍阻挡", chipDot: "bad" };
      case "STOPPED":
        return { text: "安全停止", hint: "请先解除安全停止。", dot: "bad", chip: "安全停止", chipDot: "bad" };
      case "FAULT":
        return { text: "定位异常", hint: "定位异常，运动已禁止。", dot: "bad", chip: "定位异常", chipDot: "bad" };
      default:
        return { text: "等待操作", hint: "点击地图选择导航目标。", dot: "ok", chip: "等待操作", chipDot: "ok" };
    }
  }

  function ownerLabel() {
    if (b.stopFailed || b.owner === "STOPFAIL") return { text: "停止未确认", cls: "pill bad" };
    if (b.stopping || b.owner === "STOPPING") return { text: "停止请求中", cls: "pill amber" };
    if (b.fault || b.owner === "FAULT") return { text: "定位异常", cls: "pill bad" };
    if (b.stopped || b.owner === "STOPPED") return { text: "已停止", cls: "pill bad" };
    if (b.owner === "TELEOP") return { text: "人工控制", cls: "pill amber" };
    if (b.owner === "NAV2") return { text: "自主导航", cls: "pill teal" };
    return { text: "无控制权", cls: "pill muted" };
  }

  function inputLabel() {
    if (b.owner !== "TELEOP") return "未选择";
    if (b.inputSource === "keyboard") return "键盘";
    if (b.inputSource === "gamepad") {
      if (b.pad && b.pad.connected) return b.pad.source === "demo" ? "手柄（演示输入）" : "手柄（浏览器识别）";
      return "手柄（未连接）";
    }
    return "未选择输入方式";
  }

  function controlNote() {
    if (b.stopFailed) return "停止未确认 · 本地运动输入保持锁定，请重试停止。";
    if (b.stopping) return "正在请求安全停止，运动与接管输入均已锁定。";
    if (b.fault) return "定位异常，运动与接管均已锁定。";
    if (b.stopped) return "已确认停止，请先解除安全停止。";
    if (b.owner === "TELEOP") {
      if (b.inputSource === "keyboard") return "人工控制中 · 键盘 " + (b.keyboard && b.keyboard.active ? "正在驾驶" : "已就绪") + "；松开所有方向键立即停车。";
      return "人工控制中 · 手柄需按住 LB 才可运动，松开立即停止。";
    }
    if (b.owner === "NAV2" || ["NAVIGATING", "REPLANNING"].indexOf(b.navState) >= 0) {
      return "自主导航持有控制权；接管前需先取消当前导航。";
    }
    return "导航与人工控制互斥，同一时间只有一方拥有控制权。";
  }

  function goalPill() {
    if (b.stopFailed) return { text: "停止未确认", cls: "pill bad" };
    if (b.stopping) return { text: "停止中", cls: "pill amber" };
    if (b.fault) return { text: "运动锁定", cls: "pill bad" };
    if (b.stopped) return { text: "已停止", cls: "pill bad" };
    if (b.navState === "PLANNING") return { text: "校验中", cls: "pill amber" };
    if (b.navState === "NAVIGATING") return { text: "导航中", cls: "pill teal" };
    if (b.navState === "REPLANNING") return { text: "重新规划", cls: "pill amber" };
    if (b.navState === "ARRIVED") return { text: "已到达", cls: "pill ok" };
    if (b.navState === "CANCELED") return { text: "已取消", cls: "pill muted" };
    if (b.navState === "BLOCKED") return { text: "已停止", cls: "pill bad" };
    if (b.lastReject) return { text: "目标无效", cls: "pill bad" };
    if (b.goal) return { text: "已校验", cls: "pill ok" };
    return { text: "未选择", cls: "pill muted" };
  }

  function updateDeadmanDisplay() {
    const keyboardInput = b.owner === "TELEOP" && b.inputSource === "keyboard";
    const on = keyboardInput
      ? !!(b.keyboard && b.keyboard.active)
      : !!b.padMotion.deadman;
    $("bDeadmanLabel").textContent = keyboardInput ? "安全使能（键盘）" : "安全使能 LB";
    $("bDeadman").textContent = keyboardInput
      ? (on ? "按键按下" : "松开即停")
      : (on ? "已按下" : "未按下");
    $("bDeadman").className = "lamp " + (on ? "on" : "off");
  }

  function renderB() {
    const state = navStateView();
    $("bStateText").textContent = state.text;
    $("bStateHint").textContent = state.hint;
    $("bStateDot").className = "dot " + state.dot;

    $("bPose").textContent = b.pose.x.toFixed(2) + ", " + b.pose.y.toFixed(2);
    $("bYaw").textContent = yawLabel(b.pose.yaw);
    $("bBattery").textContent = b.battery.toFixed(0) + "%";
    $("bSpeed").textContent = Math.abs(b.velocity.linear).toFixed(2) + " m/s";

    let quality = { text: "定位良好", cls: "pill ok" };
    if (b.fault) quality = { text: "定位异常", cls: "pill bad" };
    else if (b.stopped) quality = { text: "已停止", cls: "pill amber" };
    else if (b.owner === "TELEOP") quality = { text: "人工控制", cls: "pill teal" };
    $("bQuality").textContent = quality.text;
    $("bQuality").className = quality.cls;

    const own = ownerLabel();
    $("bOwner").textContent = own.text;
    $("bOwner").className = own.cls;
    $("bControlNote").textContent = controlNote();
    const segBtns = $("bControlSeg").querySelectorAll("button");
    segBtns.forEach((btn) => {
      const ctl = btn.getAttribute("data-ctl");
      btn.classList.toggle("active", (ctl === "teleop" && b.owner === "TELEOP") ||
        (ctl === "nav" && b.owner !== "TELEOP"));
      btn.setAttribute("aria-disabled", String(b.stopping || b.stopFailed || b.stopped || b.fault));
    });
    $("bStop").disabled = b.stopped || b.fault || b.stopping;
    $("bStop").textContent = b.stopFailed ? "重试安全停止" : "安全停止";
    const resetBtn = $("bReset");
    resetBtn.hidden = !(b.stopped || b.fault);
    resetBtn.textContent = b.stopped ? "解除安全停止（演示）" : "解除定位异常（演示）";

    renderInput();
    renderPadPanel();

    updateDeadmanDisplay();
    $("bTier").textContent = b.owner === "TELEOP" && b.inputSource === "keyboard" && b.keyboard
      ? b.keyboard.tierLabel + "（键盘）"
      : ((b.pad && b.pad.tierLabel) || "中速");
    const showLinear = b.owner === "TELEOP" ? b.velocity.linear : 0;
    const showAngular = b.owner === "TELEOP" ? b.velocity.angular : 0;
    $("bLinear").textContent = showLinear.toFixed(2);
    $("bAngular").textContent = showAngular.toFixed(2);

    const gp = goalPill();
    $("bGoalState").textContent = gp.text;
    $("bGoalState").className = gp.cls;

    let goalText = "点击地图上的空闲区域";
    if (b.pick) {
      goalText = '<b>目标</b> ' + b.pick.x.toFixed(2) + ", " + b.pick.y.toFixed(2) + " m";
      if (b.goal && b.goal.distance != null) {
        goalText += ' · 路径 <b>' + b.goal.distance.toFixed(1) + " m</b>";
      }
    }
    $("bGoalText").innerHTML = goalText;

    const msg = $("bGoalMsg");
    msg.className = "fine";
    if (b.lastReject) {
      msg.textContent = b.lastReject.reason;
      msg.className = "fine bad";
    } else if (b.goal && b.navState === "PREVIEW") {
      msg.textContent = "目标已通过 OccupancyGrid 校验，预览未下发。";
      msg.className = "fine ok";
    } else if (b.navState === "NAVIGATING") {
      msg.textContent = "目标已下发（演示适配器），未发送 ROS Action。";
      msg.className = "fine";
    } else if (b.navState === "ARRIVED") {
      msg.textContent = "已到达目标，等待下一步操作。";
      msg.className = "fine ok";
    } else if (b.stopping) {
      msg.textContent = "正在请求停止，暂不能选点或导航。";
      msg.className = "fine bad";
    } else if (b.stopFailed) {
      msg.textContent = "停止未确认，本地输入锁定；请先重试停止。";
      msg.className = "fine bad";
    } else if (b.fault || b.stopped) {
      msg.textContent = "运动已锁定，当前不能选点或导航。";
      msg.className = "fine bad";
    } else if (b.navState === "PLANNING") {
      msg.textContent = "正在校验目标区域…";
      msg.className = "fine";
    } else {
      msg.textContent = "";
    }

    $("bStartNav").disabled = !(b.goal && b.navState === "PREVIEW" && !b.stopped && !b.fault &&
      !b.stopping && !b.stopFailed);
    $("bCancelNav").disabled = b.stopping || b.stopFailed ||
      !(b.pick || b.goal || ["NAVIGATING", "PREVIEW", "ARRIVED", "REPLANNING", "CANCELED"].indexOf(b.navState) >= 0);
    $("bCancelNav").textContent = b.navState === "NAVIGATING" ? "取消导航" : "取消目标";

    const hasPath = !!(b.path && b.path.length > 1);
    const remaining = hasPath ? Math.max(0, b.navDistance * (1 - b.pathFraction)) : 0;
    $("bDistance").textContent = hasPath ? remaining.toFixed(1) + " m" : "—";
    let etaSec = null;
    if (hasPath) {
      if (b.navState === "NAVIGATING") etaSec = Math.max(0, b.navDuration * (1 - b.pathFraction));
      else etaSec = b.navDistance / 0.22 + 1.6;
    }
    $("bEta").textContent = etaSec == null ? "—" : (etaSec < 1 ? "< 1 s" : Math.round(etaSec) + " s");
    const pct = hasPath ? Math.round(b.pathFraction * 100) : 0;
    $("bProgressPct").textContent = pct + "%";
    $("bProgressBar").style.width = pct + "%";

    let pathMsg = "等待目标";
    if (b.navState === "PLANNING") pathMsg = "正在规划路径";
    else if (b.navState === "PREVIEW") pathMsg = "预览路径 · 未下发";
    else if (b.navState === "NAVIGATING") pathMsg = "沿路径自主导航";
    else if (b.navState === "REPLANNING") pathMsg = "遇到障碍 · 重新规划";
    else if (b.navState === "ARRIVED") pathMsg = "已到达目标";
    else if (b.navState === "CANCELED") pathMsg = "目标已取消";
    else if (b.navState === "BLOCKED") pathMsg = "障碍阻挡 · 已停止";
    else if (b.stopped || b.fault) pathMsg = "运动已锁定";
    $("bPathMsg").textContent = pathMsg;
    $("bPathHint").textContent = hasPath
      ? "路径由演示栅格计算；正式版须由后端基于 /map 校验并下发。"
      : "路径预览由演示 OccupancyGrid 计算，正式版须由后端校验。";

    // Map header / footer
    $("bMapBadge").textContent = b.mappingState === "updated" ? "地图已更新" : "正在建图";
    $("bMapBadge").className = "pill " + (b.mappingState === "updated" ? "teal" : "ok");
    const age = Math.max(0, Math.round((Date.now() - b.mapUpdatedAt) / 1000));
    $("bMapAge").textContent = b.mappingState === "updated" ? "地图已更新" :
      (age < 5 ? "刚刚更新" : age + " 秒前更新");
    $("bMapVersion").textContent = "演示地图 · v" + b.mapVersion;
    $("bMapId").textContent = "demo:live-" + pad2(b.mapVersion);
    $("bMapFoot").textContent = b.mappingState === "updated"
      ? "地图已更新 · 原有目标已失效 · 目标校验仍使用 OccupancyGrid"
      : "W2.57 历史地图离线副本 · 目标校验使用 OccupancyGrid";

    $("bMapTip").textContent = b.stopping
      ? "正在请求停止 · 地图选点已暂停"
      : b.stopFailed
        ? "停止未确认 · 请先重试安全停止"
        : b.fault || b.stopped
          ? "运动已锁定 · 请先解除停止 / 异常"
          : b.navState === "NAVIGATING"
            ? "正在自主导航 · 点击地图可修改目标"
            : b.navState === "PREVIEW"
              ? "目标已校验 · 点击「开始导航」下发"
              : "点击地图选择导航目标 · 滚轮缩放 · 拖拽平移";

    updateBChips(state);
    updateDiagnostics();
    if (b.navState === "ARRIVED" || b.navState === "NAVIGATING") updateVision();
  }

  function updateBChips(state) {
    if (currentMode === "b") {
      $("chip1Label").textContent = "建图";
      $("chip1Value").textContent = b.mappingState === "updated" ? "地图已更新" : "正在建图";
      $("chip1Dot").className = "chip-dot " + (b.mappingState === "updated" ? "ok" : "ok pulse");
      $("chip2Label").textContent = b.owner === "TELEOP" ? "控制" : "导航";
      $("chip2Value").textContent = state.chip;
      $("chip2Dot").className = "chip-dot " + state.chipDot;
      $("chip3Label").textContent = "输入";
      const pad = b.pad;
      let inputValue = "未接管";
      let inputDot = "muted";
      if (b.owner === "TELEOP" && b.inputSource === "keyboard") {
        inputValue = "键盘 WASD";
        inputDot = "ok";
      } else if (pad && pad.source !== "none" && pad.connected) {
        inputValue = pad.source === "demo" ? "手柄演示" : "手柄已识别";
        inputDot = pad.source === "demo" ? "amber" : "ok";
      } else if (b.owner === "TELEOP" && b.inputSource === "gamepad") {
        inputValue = "手柄未连接";
        inputDot = "amber";
      }
      $("chip3Value").textContent = inputValue;
      $("chip3Dot").className = "chip-dot " + inputDot;
      $("chip4Label").textContent = "网络";
      $("chip4Value").textContent = "本地演示";
      $("chip4Dot").className = "chip-dot amber";
    } else {
      $("chip1Label").textContent = "巡检";
      $("chip1Value").textContent = a.phase === "done" ? "已完成" : a.running ? (a.phase === "paused" ? "已暂停" : "巡检中") : "待机";
      $("chip1Dot").className = "chip-dot " + (a.phase === "done" ? "ok" : a.running ? (a.phase === "paused" ? "amber" : "ok pulse") : "muted");
      $("chip2Label").textContent = "路线";
      $("chip2Value").textContent = "固定 57 航点基线";
      $("chip2Dot").className = "chip-dot muted";
      $("chip3Label").textContent = "手柄";
      const pad = b.pad;
      $("chip3Value").textContent = !pad || pad.source === "none" ? "未连接" : (pad.source === "demo" ? "演示输入" : "已识别");
      $("chip3Dot").className = "chip-dot " + (!pad || pad.source === "none" ? "muted" : pad.source === "demo" ? "amber" : "ok");
      $("chip4Label").textContent = "数据";
      $("chip4Value").textContent = "本地演示";
      $("chip4Dot").className = "chip-dot amber";
    }
  }

  function renderInput() {
    const label = $("bInputLabel");
    if (label) label.textContent = inputLabel();
    const switchBox = $("bInputSwitch");
    if (switchBox) {
      switchBox.querySelectorAll("button[data-input]").forEach((btn) => {
        btn.classList.toggle("active", b.owner === "TELEOP" &&
          btn.getAttribute("data-input") === b.inputSource);
        btn.disabled = b.stopping || b.stopFailed || b.stopped || b.fault;
      });
    }
    const hint = $("bKeyHint");
    if (hint) hint.classList.toggle("active", !!(b.keyboard && b.keyboard.active));
    const padMode = b.owner === "TELEOP" && b.inputSource === "gamepad";
    const keyKeys = $("bKeyKeys");
    const padKeys = $("bPadKeys");
    if (keyKeys) keyKeys.hidden = padMode;
    if (padKeys) padKeys.hidden = !padMode;
  }

  function renderPadPanel() {
    const pad = b.pad;
    const badge = $("bPadBadge");
    const name = $("bPadName");
    const hint = $("bPadHint");
    const keyboardInput = b.owner === "TELEOP" && b.inputSource === "keyboard";
    $("bPadTitle").textContent = keyboardInput ? "输入设备 · 键盘" : "游戏手柄";
    if (!pad || pad.source === "none" || !pad.connected) {
      badge.textContent = keyboardInput ? "键盘输入" : "未连接";
      badge.className = keyboardInput ? "pill teal" : "pill muted";
      name.textContent = keyboardInput ? "键盘 WASD 驾驶中" : "未检测到手柄";
      hint.textContent = keyboardInput
        ? "手柄未连接 · 当前由键盘输入控制"
        : "连接后自动识别；支持常见 Xbox / PS / 8BitDo 布局";
    } else if (pad.source === "demo") {
      badge.textContent = "演示输入";
      badge.className = "pill amber";
      name.textContent = "演示手柄（非真实设备）";
      hint.textContent = "由页面按钮模拟 · 仅界面演示";
    } else {
      badge.textContent = "浏览器识别";
      badge.className = "pill teal";
      name.textContent = pad.deviceName || "已识别手柄";
      hint.textContent = (pad.mapping === "standard" ? "标准映射" : "非标准映射，待设备验证") +
        " · 未经 ROS 真实手柄测试";
    }
    const stick = document.querySelector(".pad-mini circle");
    if (stick && pad) {
      const dx = (pad.axes ? pad.axes[0] : 0) * 4;
      const dy = (pad.axes ? pad.axes[1] : 0) * 4;
      stick.setAttribute("transform", "translate(" + dx.toFixed(1) + "," + dy.toFixed(1) + ")");
    }
  }

  function updateDiagnostics() {
    $("diagMode").textContent = currentMode === "b" ? "在线建图与导航" : "固定地图巡检";
    $("diagMapId").textContent = DATA.meta.map_id;
    $("diagMapSize").textContent = DATA.meta.width + " × " + DATA.meta.height + " @ " +
      DATA.meta.resolution.toFixed(2) + " m";
    $("diagOrigin").textContent = DATA.meta.origin.map((v) => Number(v).toFixed(3)).join(", ");
    $("diagMapSource").textContent = "W2.57 历史地图离线副本";
    $("diagPose").textContent = b.pose.x.toFixed(2) + ", " + b.pose.y.toFixed(2) + ", " +
      (b.pose.yaw * 180 / Math.PI).toFixed(1) + "°";
    $("diagOwner").textContent = ownerLabel().text;
    const lin = b.owner === "TELEOP" ? b.velocity.linear : 0;
    const ang = b.owner === "TELEOP" ? b.velocity.angular : 0;
    $("diagVel").textContent = lin.toFixed(2) + " m/s · " + ang.toFixed(2) + " rad/s";
    $("diagVersion").textContent = "demo:live-" + pad2(b.mapVersion);
  }

  function renderEndpoints() {
    const list = adapter.endpoints();
    $("diagEndpoints").innerHTML = list.map((ep) => {
      const statusClass = ep.status === "existing" ? "have" : ep.status === "pending" ? "pending" : "missing";
      return '<div class="endpoint"><div class="endpoint-top">' +
        '<span class="method">' + ep.method + "</span>" +
        '<span class="path">' + ep.path + "</span>" +
        '<span class="status ' + statusClass + '">' + ep.statusLabel + "</span></div>" +
        "<p>" + ep.purpose + " · " + ep.note + "</p></div>";
    }).join("");
  }

  /* ------------------------------------------------------------------ */
  /* Mode B behaviour                                                    */
  /* ------------------------------------------------------------------ */
  function setBState(next, hint) {
    b.navState = next;
    renderB();
    if (hint) $("bStateHint").textContent = hint;
  }

  function clearGoalVisual() {
    b.pick = null;
    b.goal = null;
    b.path = null;
    b.pathFraction = 0;
    b.navDistance = 0;
    b.navDuration = 0;
    b.lastReject = null;
    viewB.clearGoal();
    viewB.setPath(null, 0);
    viewB.setPathProgress(0);
  }

  function pickGoal(x, y) {
    if (b.stopping) {
      toast("正在执行安全停止，暂不能选点。", "bad");
      return;
    }
    if (b.stopFailed) {
      toast("停止未确认，本地输入仍锁定；请先重试停止。", "bad");
      addLog(b.logs, $("bLog"), "选点被拒绝：停止未确认", "warn");
      return;
    }
    if (b.fault) {
      toast("定位异常，运动已锁定，请先解除异常。", "bad");
      addLog(b.logs, $("bLog"), "选点被拒绝：定位异常", "warn");
      return;
    }
    if (b.stopped) {
      toast("已安全停止，请先解除安全停止。", "bad");
      addLog(b.logs, $("bLog"), "选点被拒绝：安全停止", "warn");
      return;
    }
    if (b.navState === "NAVIGATING" || b.navState === "REPLANNING") {
      stopNavigationSim();
      b.owner = "NONE";
      b.navState = "IDLE";
      addLog(b.logs, $("bLog"), "已取消当前导航，开始预览新目标", "warn");
      toast("已取消当前导航，请确认新目标", "warn");
    }
    b.pick = { x, y };
    b.goal = null;
    b.path = null;
    b.pathFraction = 0;
    b.navDistance = 0;
    b.lastReject = null;
    viewB.setPath(null, 0);
    viewB.setGoal({ x, y });
    b.navState = "PLANNING";
    renderB();

    const request = b.pick;
    adapter.previewGoal(x, y).then((result) => {
      if (b.pick !== request) return;
      if (!result.accepted) {
        b.lastReject = result;
        b.goal = null;
        b.path = null;
        b.navState = "IDLE";
        viewB.setPath(null, 0);
        viewB.setGoal({ x, y, invalid: true });
        addLog(b.logs, $("bLog"), "目标无效 · " + result.reason, "warn");
        toast(result.reason, "bad");
        renderB();
        return;
      }
      b.goal = result;
      b.lastReject = null;
      b.path = result.path;
      b.navDistance = result.distance;
      b.pathFraction = 0;
      b.navState = "PREVIEW";
      viewB.setPath(result.path, 0);
      viewB.setGoal({ x: result.target.x, y: result.target.y });
      addLog(b.logs, $("bLog"),
        "目标校验通过 · " + result.distance.toFixed(1) + " m · 预计 " + Math.round(result.eta) + " s",
        "ok");
      renderB();
      updateVision();
    }).catch((err) => {
      if (b.pick !== request) return;
      b.navState = "IDLE";
      b.lastReject = { reason: err.message || "路径预览失败" };
      toast(b.lastReject.reason, "bad");
      renderB();
    });
  }

  function startNavigation() {
    if (!b.goal || b.navState !== "PREVIEW" || b.stopped || b.fault ||
        b.stopping || b.stopFailed || b.starting) return;
    const goal = b.goal;
    b.starting = true;
    b.navState = "PLANNING";
    renderB();
    adapter.startGoal(goal).then(() => {
      b.starting = false;
      if (b.goal !== goal) return;
      b.navState = "NAVIGATING";
      b.owner = "NAV2";
      b.inputSource = "none";
      b.teleopMotion = { linear: 0, angular: 0, deadman: false };
      b.path = goal.path.slice();
      b.navDistance = goal.distance;
      b.navDuration = Math.max(4, Math.min(60, goal.distance / 0.28));
      b.navStart = performance.now();
      b.pathFraction = 0;
      viewB.setPath(b.path, 0);
      viewB.setGoal({ x: goal.target.x, y: goal.target.y });
      gamepad.setLocked(false);
      if (keyboard) keyboard.setArmed(false);
      addLog(b.logs, $("bLog"), "开始自主导航（演示） · 目标 " +
        goal.target.x.toFixed(2) + ", " + goal.target.y.toFixed(2), "ok");
      toast("已开始自主导航（演示）", "ok");
      renderB();
    }).catch((err) => {
      b.starting = false;
      b.navState = "PREVIEW";
      toast(err.message || "导航请求失败", "bad");
      renderB();
    });
  }

  function stopNavigationSim() {
    b.pathFraction = Math.min(1, b.pathFraction || 0);
    b.velocity = { linear: 0, angular: 0 };
  }

  function cancelNavigation(reason, silent) {
    if (b.stopping) {
      toast("正在执行安全停止，请等待结果。", "warn");
      return;
    }
    if (b.stopFailed) {
      toast("停止未确认，请先重试停止。", "bad");
      return;
    }
    const active = ["NAVIGATING", "REPLANNING", "PREVIEW", "ARRIVED"].indexOf(b.navState) >= 0;
    if (!active && !b.pick) {
      if (!silent) toast("当前没有可取消的导航目标", "warn");
      return;
    }
    stopNavigationSim();
    if (b.replanTimer) { clearTimeout(b.replanTimer); b.replanTimer = null; }
    b.owner = "NONE";
    b.navState = "CANCELED";
    clearGoalVisual();
    b.navState = "CANCELED";
    gamepad.setLocked(b.stopped || b.fault);
    addLog(b.logs, $("bLog"), (reason || "已取消导航") + "（演示）", "warn");
    if (!silent) toast(reason || "已取消导航（演示）", "warn");
    renderB();
  }

  function clearGoalOnly() {
    if (b.stopping || b.stopFailed) {
      toast("安全停止过程未结束，暂不能修改目标。", "bad");
      return;
    }
    if (b.navState === "NAVIGATING" || b.navState === "REPLANNING") {
      cancelNavigation("已取消导航");
      return;
    }
    clearGoalVisual();
    b.navState = "IDLE";
    b.owner = "NONE";
    gamepad.setLocked(b.stopped || b.fault);
    addLog(b.logs, $("bLog"), "已清除目标", "");
    renderB();
  }

  /* ------------------------------------------------------------------ */
  /* Safety STOP state machine (demo)                                    */
  /* ------------------------------------------------------------------ */
  function clearStopTimers() {
    b.stopTimers.forEach((t) => clearTimeout(t));
    b.stopTimers = [];
  }

  function setStopStep(name, status, label) {
    const node = document.querySelector('.stop-step[data-step="' + name + '"]');
    if (!node) return;
    node.className = "stop-step " + status;
    const em = node.querySelector("em");
    if (em) em.textContent = label;
  }

  function renderStopLayer() {
    const layer = $("stopLayer");
    if (!layer) return;
    layer.hidden = false;
    layer.setAttribute("data-state", b.stopPhase);
    const title = $("stopTitle");
    const message = $("stopMessage");
    const pill = $("stopPhasePill");
    const closeBtn = $("stopClose");
    const retryBtn = $("stopRetry");
    const footnote = $("stopFootnote");
    let titleText = "正在请求停止";
    let messageText = "正在向运动控制端发送停止请求（演示适配器）。";
    let pillText = "请求中";
    let pillClass = "pill amber";
    if (b.stopPhase === "canceling") {
      titleText = "正在取消导航";
      messageText = "停止请求已发出；正在取消当前导航目标（演示适配器），随后等待停止确认。";
      pillText = "取消导航";
    } else if (b.stopPhase === "confirming") {
      titleText = "正在请求停止";
      messageText = "停止与取消请求已发出，正在等待停止确认；确认前不会显示“已确认停止”。";
      pillText = "等待确认";
    } else if (b.stopPhase === "confirmed") {
      titleText = "已确认停止";
      messageText = "演示适配器已确认停止。本地输入保持锁定，解除后才能再次导航或接管。";
      pillText = "已确认停止";
      pillClass = "pill ok";
    } else if (b.stopPhase === "failed") {
      titleText = "停止失败";
      messageText = "停止请求未获得确认。本地运动输入保持锁定；请重试停止，或立即使用现场急停并检查后端。";
      pillText = "停止失败";
      pillClass = "pill bad";
    }
    title.textContent = titleText;
    message.textContent = messageText;
    pill.textContent = pillText;
    pill.className = pillClass;

    if (b.stopPhase === "requesting") {
      setStopStep("request", "active", "发送中");
      setStopStep("cancel", "waiting", "等待");
      setStopStep("confirm", "waiting", "等待");
      setStopStep("result", "waiting", "等待");
    } else if (b.stopPhase === "canceling") {
      setStopStep("request", "done", "已发送");
      setStopStep("cancel", "active", "取消中");
      setStopStep("confirm", "waiting", "等待");
      setStopStep("result", "waiting", "等待");
    } else if (b.stopPhase === "confirming") {
      setStopStep("request", "done", "已发送");
      setStopStep("cancel", b.stopHasNav ? "done" : "skipped", b.stopHasNav ? "已取消" : "无需取消");
      setStopStep("confirm", "active", "等待确认");
      setStopStep("result", "waiting", "等待");
    } else if (b.stopPhase === "confirmed") {
      setStopStep("request", "done", "已发送");
      setStopStep("cancel", b.stopHasNav ? "done" : "skipped", b.stopHasNav ? "已取消" : "无需取消");
      setStopStep("confirm", "done", "已确认");
      setStopStep("result", "done", "已确认停止");
    } else if (b.stopPhase === "failed") {
      setStopStep("request", "done", "已发送");
      setStopStep("cancel", b.stopHasNav ? "done" : "skipped", b.stopHasNav ? "已取消" : "无需取消");
      setStopStep("confirm", "failed", "未确认");
      setStopStep("result", "failed", "停止失败");
    }
    closeBtn.hidden = !(b.stopPhase === "confirmed" || b.stopPhase === "failed");
    retryBtn.hidden = b.stopPhase !== "failed";
    if (b.stopPhase === "failed") {
      footnote.textContent = "未收到停止确认；本地输入保持锁定。请重试停止或使用现场急停。";
    } else if (b.stopPhase === "confirmed") {
      footnote.textContent = "演示适配器已确认停止；真实系统仍需现场人员确认机器人实际状态。";
    } else {
      footnote.textContent = "本地运动输入已立即锁定；后端确认前不会恢复。";
    }
  }

  function closeStopLayer() {
    if (b.stopping) return;
    $("stopLayer").hidden = true;
    if (b.stopPhase === "failed") {
      toast("停止未确认：本地输入保持锁定，请重试安全停止。", "bad");
    }
    renderB();
  }

  function syncStopFailToggle() {
    const btn = $("demoStopFail");
    if (!btn) return;
    btn.textContent = "停止失败演示：" + (b.stopFailNext ? "开" : "关");
    btn.classList.toggle("active", b.stopFailNext);
  }

  function completeStop() {
    b.stopping = false;
    b.stopped = true;
    b.stopFailed = false;
    b.stopPhase = "confirmed";
    b.owner = "STOPPED";
    b.navState = "STOPPED";
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    b.padMotion = { linear: 0, angular: 0, deadman: false };
    b.path = null;
    b.pick = null;
    b.goal = null;
    b.lastReject = null;
    b.inputSource = "none";
    b.pathFraction = 0;
    b.navDistance = 0;
    if (b.replanTimer) { clearTimeout(b.replanTimer); b.replanTimer = null; }
    viewB.setPath(null, 0);
    viewB.clearGoal();
    gamepad.setLocked(true);
    if (keyboard) { keyboard.setArmed(false); keyboard.setLocked(true); }
    camB.setMotion(0, 0);
    renderStopLayer();
    renderB();
    addLog(b.logs, $("bLog"), "已确认停止（演示） · 输入保持锁定", "bad");
    toast("已确认停止（演示）", "bad");
    if (!b.freeze) {
      b.stopTimers.push(setTimeout(() => {
        if (b.stopPhase === "confirmed") closeStopLayer();
      }, 1800));
    }
  }

  function failStop(err) {
    b.stopping = false;
    b.stopped = false;
    b.stopFailed = true;
    b.stopPhase = "failed";
    b.owner = "STOPFAIL";
    b.navState = "STOPFAIL";
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    gamepad.setLocked(true);
    if (keyboard) { keyboard.setArmed(false); keyboard.setLocked(true); }
    camB.setMotion(0, 0);
    renderStopLayer();
    renderB();
    addLog(b.logs, $("bLog"), "停止失败 · " + (err && err.message ? err.message : "未收到停止确认"), "bad");
    toast("停止失败（演示） · 本地输入保持锁定", "bad");
  }

  async function runStopSequence(token) {
    try {
      await adapter.stopMotion();
      if (token !== b.stopSeq || !b.stopping) return;
      if (b.stopHasNav) {
        b.stopPhase = "canceling";
        renderStopLayer();
        renderB();
        await adapter.cancelGoal();
        if (token !== b.stopSeq || !b.stopping) return;
      }
      b.stopPhase = "confirming";
      renderStopLayer();
      renderB();
      await sleep(700);
      if (token !== b.stopSeq || !b.stopping) return;
      if (b.stopFailNext) {
        b.stopFailNext = false;
        syncStopFailToggle();
        throw new A.AdapterError("STOP_UNCONFIRMED", "停止确认超时（演示）");
      }
      completeStop();
    } catch (err) {
      if (token !== b.stopSeq) return;
      failStop(err);
    }
  }

  function requestStop(source) {
    if (b.stopping) return;
    if (b.fault) {
      toast("定位异常状态下请使用“解除定位异常”或现场急停。", "warn");
      return;
    }
    if (b.stopped) {
      toast("已经确认停止；如需恢复，请先解除安全停止。", "warn");
      return;
    }
    const hadNav = ["NAVIGATING", "REPLANNING", "PREVIEW"].indexOf(b.navState) >= 0;
    b.stopSeq += 1;
    const token = b.stopSeq;
    b.stopping = true;
    b.stopFailed = false;
    b.stopHasNav = hadNav;
    b.stopPhase = "requesting";
    b.owner = "STOPPING";
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    if (b.replanTimer) { clearTimeout(b.replanTimer); b.replanTimer = null; }
    clearStopTimers();
    gamepad.setLocked(true);
    if (keyboard) { keyboard.setArmed(false); keyboard.setLocked(true); }
    camB.setMotion(0, 0);
    renderStopLayer();
    renderB();
    addLog(b.logs, $("bLog"), "安全停止请求已发出" +
      (hadNav ? " · 将同时取消导航" : " · 当前未导航") + (source ? " · " + source : ""), "warn");
    toast("正在请求停止（演示）", "warn");
    if (b.freeze) return;
    runStopSequence(token);
  }

  function showStopDemo(phase) {
    b.stopSeq += 1;
    clearStopTimers();
    b.stopHasNav = true;
    b.stopFailNext = false;
    b.stopPhase = phase;
    b.stopping = phase === "requesting" || phase === "canceling" || phase === "confirming";
    b.stopFailed = phase === "failed";
    b.stopped = phase === "confirmed";
    b.owner = b.stopFailed ? "STOPFAIL" : b.stopping ? "STOPPING" : b.stopped ? "STOPPED" : "NONE";
    b.navState = b.stopFailed ? "STOPFAIL" : b.stopping ? "STOPPING" : b.stopped ? "STOPPED" : b.navState;
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    gamepad.setLocked(true);
    if (keyboard) { keyboard.setArmed(false); keyboard.setLocked(true); }
    camB.setMotion(0, 0);
    renderStopLayer();
    renderB();
  }

  function safetyStop(source) {
    requestStop(source);
  }

  function resetSafety() {
    if (b.stopping) return;
    if (b.stopped) {
      b.stopped = false;
      b.stopFailed = false;
      b.stopPhase = "idle";
      b.stopHasNav = false;
      b.stopSeq += 1;
      clearStopTimers();
      b.navState = "IDLE";
      b.owner = "NONE";
      b.velocity = { linear: 0, angular: 0 };
      b.teleopMotion = { linear: 0, angular: 0, deadman: false };
      gamepad.setLocked(false);
      if (keyboard) { keyboard.setLocked(false); keyboard.setArmed(false); }
      const layer = $("stopLayer");
      if (layer) layer.hidden = true;
      addLog(b.logs, $("bLog"), "已解除安全停止（演示）", "ok");
      toast("已解除安全停止（演示）", "ok");
      renderB();
      return;
    }
    if (b.fault) {
      b.fault = false;
      b.navState = "IDLE";
      b.owner = "NONE";
      b.velocity = { linear: 0, angular: 0 };
      camB.setFault(false);
      gamepad.setLocked(false);
      if (keyboard) keyboard.setLocked(false);
      addLog(b.logs, $("bLog"), "已解除定位异常（演示）", "ok");
      toast("已解除定位异常（演示）", "ok");
      renderB();
      return;
    }
    if (b.stopFailed) {
      b.stopFailed = false;
      b.stopPhase = "idle";
      b.stopHasNav = false;
      b.stopSeq += 1;
      clearStopTimers();
      b.navState = "IDLE";
      b.owner = "NONE";
      b.velocity = { linear: 0, angular: 0 };
      gamepad.setLocked(false);
      if (keyboard) { keyboard.setLocked(false); keyboard.setArmed(false); }
      $("stopLayer").hidden = true;
      addLog(b.logs, $("bLog"), "已清除停止失败锁定（演示）", "warn");
      renderB();
    }
  }

  function claimTeleop(source) {
    if (b.stopping || b.stopFailed) {
      toast(b.stopping ? "正在执行安全停止，不能接管。" : "停止未确认，不能接管；请先重试停止。", "bad");
      return false;
    }
    if (b.fault) { toast("定位异常，不能接管。", "bad"); return false; }
    if (b.stopped) { toast("已安全停止，请先解除安全停止。", "bad"); return false; }
    if (["NAVIGATING", "REPLANNING", "PLANNING"].indexOf(b.navState) >= 0) {
      toast("导航占用控制权，请先取消导航，再接管。", "warn");
      addLog(b.logs, $("bLog"), "接管被拒绝：导航中", "warn");
      return false;
    }
    if (b.owner === "TELEOP") {
      renderB();
      return true;
    }
    if (b.goal || b.pick) {
      clearGoalVisual();
    }
    let input = source;
    if (input !== "gamepad" && input !== "keyboard") {
      input = b.pad && b.pad.connected ? "gamepad" : "keyboard";
    }
    b.owner = "TELEOP";
    b.navState = "IDLE";
    b.inputSource = input;
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    b.velocity = { linear: 0, angular: 0 };
    gamepad.setLocked(false);
    if (keyboard) keyboard.setArmed(input === "keyboard");
    addLog(b.logs, $("bLog"), "人工控制已接管 · " +
      (input === "keyboard" ? "键盘输入" : (source === "gamepad" ? "手柄输入" : "手柄（界面选择）")), "ok");
    toast(input === "keyboard" ? "已接管人工控制 · 键盘驾驶已就绪" : "已接管人工控制 · 手柄输入", "ok");
    renderB();
    return true;
  }

  function releaseTeleop() {
    if (b.owner !== "TELEOP") return;
    b.owner = "NONE";
    b.inputSource = "none";
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    b.padMotion = { linear: 0, angular: 0, deadman: false };
    if (keyboard) keyboard.setArmed(false);
    gamepad.setLocked(false);
    addLog(b.logs, $("bLog"), "已交还控制权（演示）", "");
    toast("已交还控制权（演示）", "");
    renderB();
  }

  function switchInput(source) {
    if (source !== "gamepad" && source !== "keyboard") return;
    if (b.stopping || b.stopFailed || b.stopped || b.fault) {
      toast("当前锁定状态下不能切换手动输入。", "bad");
      return;
    }
    if (b.owner !== "TELEOP") {
      if (!claimTeleop(source)) return;
    }
    if (b.inputSource === source) {
      renderB();
      return;
    }
    b.inputSource = source;
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    if (keyboard) keyboard.setArmed(source === "keyboard");
    addLog(b.logs, $("bLog"), "手动输入切换为" +
      (source === "keyboard" ? "键盘（WASD / 方向键）" : "手柄"), "");
    toast(source === "keyboard" ? "键盘驾驶已启用 · 松开按键即停" : "手柄驾驶已启用 · 按住 LB", "");
    renderB();
  }

  function switchControl(modeName) {
    if (modeName === "teleop") claimTeleop("ui");
    else if (b.owner === "TELEOP") releaseTeleop();
    else renderB();
  }

  function toggleCamera() {
    b.cameraView = b.cameraView === "front" ? "rear" : "front";
    camB.setView(b.cameraView);
    $("bCamHud").textContent = b.cameraView === "front" ? "CAM 01 · 前视" : "CAM 02 · 后视";
    $("bCamCaption").textContent = (b.cameraView === "front" ? "前视" : "后视") +
      "相机 · 按 Y 切换视角（演示）";
    addLog(b.logs, $("bLog"), "相机切换至" + (b.cameraView === "front" ? "前视" : "后视") + "（演示）", "");
    toast("已切换至" + (b.cameraView === "front" ? "前视" : "后视") + "相机（演示）", "");
  }

  function nearestStation(x, y, radius) {
    let best = null;
    let bestD = radius == null ? 0.8 : radius;
    DATA.stations.forEach((s) => {
      const d = Math.hypot(s.x - x, s.y - y);
      if (d < bestD) { bestD = d; best = s; }
    });
    return best;
  }

  function updateVision(force) {
    const station = nearestStation(b.pose.x, b.pose.y, 0.85);
    if (!force && b.visionStation === (station ? station.id : null)) return;
    b.visionStation = station ? station.id : null;
    const body = $("bVisionBody");
    if (!station) {
      $("bVisionBadge").textContent = "视觉识别";
      $("bVisionBadge").className = "pill";
      body.innerHTML = '<div class="vision-empty">尚未到达观察位<br><span class="fine">接近货架后显示标记识别结果</span></div>';
      $("bCamCaption").textContent = (b.cameraView === "front" ? "前视" : "后视") +
        "相机 · 按 Y 切换视角（演示）";
      return;
    }
    const inventory = A.inventoryFor("SCN-A");
    const slots = stationSlots(station.id, inventory);
    $("bVisionBadge").textContent = "已识别";
    $("bVisionBadge").className = "pill teal";
    body.innerHTML = '<div class="vision-head"><b>观察位 ' + station.id + " · 4 货位</b>" +
      '<span class="marker">标记识别 · 规则检测</span></div>' +
      slots.map((slot) => {
        const cls = slot.state === "occupied" ? "occ" : slot.state === "empty" ? "emp" : "unk";
        return '<div class="vision-slot"><span class="id">' + slot.id + " · " +
          (slot.bin || "无货箱") + '</span><span class="st ' + cls + '">' +
          (slot.state === "unknown" ? "未检出" : stateLabel(slot.state)) + "</span></div>";
      }).join("") +
      '<p class="fine" style="margin-top:7px">未检出不会推断为空置；置信度不适用（恒为 null）。</p>';
    $("bCamCaption").textContent = "观察位 " + station.id + " · 视觉识别面板已更新（演示）";
    if (b.navState === "ARRIVED") {
      addLog(b.logs, $("bLog"), "到达观察位 " + station.id + " · 识别 4 货位", "ok");
    }
  }

  function tickB(dt) {
    if (b.freeze || b.stopping || b.stopFailed) {
      b.velocity = { linear: 0, angular: 0 };
      return;
    }
    if (b.overlayLock && b.owner === "TELEOP") {
      b.velocity = { linear: 0, angular: 0 };
      return;
    }
    if (b.navState === "NAVIGATING" && b.path) {
      const elapsed = (performance.now() - b.navStart) / 1000;
      let fraction = b.navDuration > 0 ? elapsed / b.navDuration : 1;
      fraction = Math.max(0, Math.min(1, fraction));
      b.pathFraction = fraction;
      const split = M.splitPathByFraction(b.path, fraction);
      const travel = split.traveled;
      const last = travel[travel.length - 1];
      const prev = travel.length > 1 ? travel[travel.length - 2] : b.path[0];
      const yaw = Math.atan2(last.y - prev.y, last.x - prev.x);
      b.pose.x = last.x;
      b.pose.y = last.y;
      b.pose.yaw = yaw;
      grid.setRobotPose(last.x, last.y, yaw);
      b.velocity = { linear: 0.28, angular: 0 };
      viewB.setPose(last.x, last.y, yaw);
      viewB.setPath(b.path, fraction);
      camB.setMotion(0.28, 0);
      b.battery = Math.max(20, b.battery - dt * 0.012);
      if (fraction >= 1) {
        b.navState = "ARRIVED";
        b.owner = "NONE";
        b.velocity = { linear: 0, angular: 0 };
        b.pathFraction = 1;
        viewB.setPath(b.path, 1);
        camB.setMotion(0, 0);
        gamepad.setLocked(false);
        addLog(b.logs, $("bLog"), "已到达目标 · " +
          b.pose.x.toFixed(2) + ", " + b.pose.y.toFixed(2), "ok");
        toast("已到达目标（演示）", "ok");
        updateVision(true);
      }
      renderB();
    } else if (b.owner === "TELEOP" && !b.stopped && !b.fault) {
      const motion = b.teleopMotion || { linear: 0, angular: 0, deadman: false };
      const enabled = motion.deadman;
      b.velocity = enabled
        ? { linear: motion.linear, angular: motion.angular }
        : { linear: 0, angular: 0 };
      if (enabled && (Math.abs(motion.linear) > 0.001 || Math.abs(motion.angular) > 0.001)) {
        const nx = b.pose.x + Math.cos(b.pose.yaw) * motion.linear * dt;
        const ny = b.pose.y + Math.sin(b.pose.yaw) * motion.linear * dt;
        const nyaw = b.pose.yaw + motion.angular * dt;
        const state = grid.stateAtWorld(nx, ny);
        const clearance = grid.clearanceAtWorld(nx, ny);
        if (state === M.STATE_FREE && clearance >= 0.10) {
          b.pose.x = nx;
          b.pose.y = ny;
          b.pose.yaw = nyaw;
          grid.setRobotPose(nx, ny, nyaw);
          viewB.setPose(nx, ny, nyaw);
          camB.setMotion(motion.linear, motion.angular);
          b.battery = Math.max(20, b.battery - dt * 0.015);
          b.teleopAccum = 0;
        } else {
          if (b.teleopAccum === 0) {
            toast("前方不可通行，已停止（演示）", "bad");
            addLog(b.logs, $("bLog"), "人工遥控触发安全边界 · 前方障碍/贴墙", "warn");
          }
          b.teleopAccum += dt;
          b.velocity = { linear: 0, angular: 0 };
          camB.setMotion(0, 0);
        }
      } else {
        camB.setMotion(0, 0);
      }
      updateVision();
      renderB();
    } else {
      b.velocity = { linear: 0, angular: 0 };
    }
  }

  /* ------------------------------------------------------------------ */
  /* Gamepad integration                                                 */
  /* ------------------------------------------------------------------ */
  function onPadState(state) {
    const wasConnected = !!(b.pad && b.pad.connected);
    b.pad = state;
    b.padMotion.deadman = !!state.deadman;
    if (wasConnected && !state.connected && b.owner === "TELEOP" && b.inputSource === "gamepad") {
      b.teleopMotion = { linear: 0, angular: 0, deadman: false };
      b.velocity = { linear: 0, angular: 0 };
      camB.setMotion(0, 0);
      addLog(b.logs, $("bLog"), "手柄已断开，速度归零（演示）", "warn");
      toast("手柄已断开，速度已归零（演示）", "bad");
    }
    renderPadPanel();
    renderB();
  }

  function onPadMotion(motion) {
    b.padMotion = motion;
    const selected = b.owner === "TELEOP" && b.inputSource === "gamepad" &&
      !b.stopped && !b.fault && !b.stopping && !b.stopFailed && !b.overlayLock;
    if (selected) {
      b.teleopMotion = { linear: motion.linear, angular: motion.angular, deadman: !!motion.deadman };
      b.velocity = { linear: motion.linear, angular: motion.angular };
      if (motion.deadman) b.teleopAccum = 0;
      $("bSpeed").textContent = Math.abs(b.velocity.linear).toFixed(2) + " m/s";
    } else if (b.owner !== "TELEOP") {
      b.velocity = { linear: 0, angular: 0 };
    }
    if (!selected && b.owner !== "TELEOP") camB.setMotion(0, 0);
    $("bLinear").textContent = (b.owner === "TELEOP" ? b.velocity.linear : 0).toFixed(2);
    $("bAngular").textContent = (b.owner === "TELEOP" ? b.velocity.angular : 0).toFixed(2);
    if (b.owner !== "TELEOP" || b.inputSource === "gamepad") updateDeadmanDisplay();
  }

  function onKeyboardState(state) {
    b.keyboard = state;
    if (b.owner === "TELEOP" && b.inputSource === "keyboard") {
      renderB();
    } else {
      renderInput();
    }
  }

  function onKeyboardMotion(motion) {
    b.keyboard = b.keyboard || null;
    if (b.owner === "TELEOP" && b.inputSource === "keyboard" &&
        !b.stopped && !b.fault && !b.stopping && !b.stopFailed && !b.overlayLock) {
      b.teleopMotion = { linear: motion.linear, angular: motion.angular, deadman: !!motion.deadman };
      b.velocity = { linear: motion.linear, angular: motion.angular };
      if (motion.deadman) b.teleopAccum = 0;
      $("bSpeed").textContent = Math.abs(motion.linear).toFixed(2) + " m/s";
      $("bLinear").textContent = motion.linear.toFixed(2);
      $("bAngular").textContent = motion.angular.toFixed(2);
    }
  }

  function onPadAction(name, meta) {
    if (currentMode !== "b") return;
    if (name === "claim") {
      if (b.owner === "TELEOP") switchInput("gamepad");
      else claimTeleop("gamepad");
    } else if (name === "release") releaseTeleop();
    else if (name === "cancelNav") {
      if (b.navState === "NAVIGATING" || b.navState === "PREVIEW" || b.navState === "REPLANNING") {
        cancelNavigation("手柄取消导航");
      } else {
        toast("当前没有可取消的导航", "warn");
      }
    } else if (name === "switchCamera") toggleCamera();
    addLog(b.logs, $("bLog"), "手柄动作 · " + ({
      claim: "A 接管", release: "B 交还", cancelNav: "X 取消导航", switchCamera: "Y 切换相机"
    }[name] || name) + " · 原始索引 " + meta.rawIndex + " · " + (meta.source === "demo" ? "演示输入" : "浏览器识别"), "");
  }

  /* ------------------------------------------------------------------ */
  /* Demo diagnostics actions                                            */
  /* ------------------------------------------------------------------ */
  function findWorldNear(x, y, minClearance) {
    const center = grid.worldToCell(x, y);
    let best = null;
    let bestD = Infinity;
    for (let r = 0; r < 30; r += 1) {
      for (let dc = -r; dc <= r; dc += 1) {
        for (let dr = -r; dr <= r; dr += 1) {
          if (Math.max(Math.abs(dc), Math.abs(dr)) !== r) continue;
          const col = center.col + dc;
          const row = center.row + dr;
          if (!grid.inBounds(col, row)) continue;
          if (grid.stateAt(col, row) !== M.STATE_FREE) continue;
          if (grid.clearanceAt(col, row) < (minClearance == null ? 0.35 : minClearance)) continue;
          const p = grid.cellCenterWorld(col, row);
          const d = Math.hypot(p.x - x, p.y - y);
          if (d < bestD) { bestD = d; best = p; }
        }
      }
      if (best) return best;
    }
    return null;
  }

  function findCellWorldByState(state, bounds) {
    const box = bounds || { x0: -1.4, y0: -3.0, x1: 6.6, y1: 3.0 };
    for (let row = 0; row < grid.height; row += 1) {
      for (let col = 0; col < grid.width; col += 1) {
        if (grid.stateAt(col, row) !== state) continue;
        const p = grid.cellCenterWorld(col, row);
        if (p.x < box.x0 || p.x > box.x1 || p.y < box.y0 || p.y > box.y1) continue;
        return p;
      }
    }
    return null;
  }

  function demoObstaclePoint() {
    if (b.path && b.path.length > 1) {
      const targetFraction = Math.min(0.92, b.pathFraction + 0.22);
      const split = M.splitPathByFraction(b.path, targetFraction);
      const p = split.traveled[split.traveled.length - 1];
      return { x: p.x, y: p.y };
    }
    return {
      x: b.pose.x + Math.cos(b.pose.yaw) * 1.2,
      y: b.pose.y + Math.sin(b.pose.yaw) * 1.2
    };
  }

  function injectObstacle() {
    const p = demoObstaclePoint();
    b.obstacle = { x: p.x, y: p.y, r: 0.34 };
    grid.setDynamicObstacle(p.x, p.y, 0.34);
    viewB.setObstacle(b.obstacle);
    addLog(b.logs, $("bLog"), "已注入演示障碍 · " + p.x.toFixed(2) + ", " + p.y.toFixed(2), "warn");
    toast("已模拟前方障碍（演示）", "warn");
    if (b.navState === "NAVIGATING" && b.goal) {
      b.navState = "REPLANNING";
      b.owner = "NONE";
      b.velocity = { linear: 0, angular: 0 };
      camB.setMotion(0, 0);
      addLog(b.logs, $("bLog"), "遇到障碍，正在重新规划", "warn");
      renderB();
      if (b.replanTimer) clearTimeout(b.replanTimer);
      b.replanTimer = setTimeout(() => {
        b.replanTimer = null;
        if (b.freeze) return;
        const result = planner.plan(b.pose.x, b.pose.y, b.goal.target.x, b.goal.target.y);
        if (result.ok) {
          b.path = result.path;
          b.navDistance = result.distance;
          b.navDuration = Math.max(3, result.distance / 0.28);
          b.navStart = performance.now();
          b.pathFraction = 0;
          b.navState = "NAVIGATING";
          b.owner = "NAV2";
          viewB.setPath(b.path, 0);
          viewB.setGoal({ x: b.goal.target.x, y: b.goal.target.y });
          addLog(b.logs, $("bLog"), "已重新规划，绕开障碍 · " + result.distance.toFixed(1) + " m", "ok");
          toast("已重新规划路径（演示）", "ok");
        } else {
          b.navState = "BLOCKED";
          b.owner = "NONE";
          b.path = null;
          viewB.setPath(null, 0);
          addLog(b.logs, $("bLog"), "无法绕行 · " + result.reason, "bad");
          toast("无法绕行，已停止（演示）", "bad");
        }
        renderB();
      }, 1300);
    } else if (b.navState === "PREVIEW" && b.pick) {
      const target = b.pick;
      previewSilently(target.x, target.y);
    }
    renderB();
  }

  function previewSilently(x, y) {
    b.navState = "PLANNING";
    renderB();
    adapter.previewGoal(x, y).then((result) => {
      if (!result.accepted) {
        b.lastReject = result;
        b.goal = null;
        b.path = null;
        b.navState = "IDLE";
        viewB.setPath(null, 0);
        viewB.setGoal({ x, y, invalid: true });
        toast(result.reason, "bad");
      } else {
        b.goal = result;
        b.path = result.path;
        b.navDistance = result.distance;
        b.pathFraction = 0;
        b.navState = "PREVIEW";
        viewB.setPath(result.path, 0);
        viewB.setGoal({ x: result.target.x, y: result.target.y });
      }
      renderB();
    });
  }

  function clearInjections() {
    if (b.stopping) {
      toast("安全停止进行中，请等待确认后再清除演示注入。", "warn");
      return;
    }
    grid.clearDynamicObstacle();
    b.obstacle = null;
    viewB.clearObstacle();
    b.fault = false;
    camB.setFault(false);
    if (b.stopped) {
      b.stopped = false;
    }
    if (b.stopFailed) {
      b.stopFailed = false;
      b.stopPhase = "idle";
      b.stopHasNav = false;
      b.stopSeq += 1;
      clearStopTimers();
      const layer = $("stopLayer");
      if (layer) layer.hidden = true;
    }
    if (b.navState === "BLOCKED" || b.navState === "STOPPED" || b.navState === "FAULT" ||
        b.stopFailed || b.navState === "STOPFAIL" || b.navState === "REPLANNING") {
      b.navState = "IDLE";
      b.owner = "NONE";
    }
    gamepad.setLocked(b.stopped || b.fault || b.stopping || b.stopFailed);
    if (keyboard) {
      keyboard.setLocked(b.stopped || b.fault || b.stopping || b.stopFailed);
      keyboard.setArmed(false);
    }
    b.stopFailNext = false;
    syncStopFailToggle();
    addLog(b.logs, $("bLog"), "已清除模拟注入（演示）", "ok");
    toast("已清除模拟注入（演示）", "ok");
    if (b.goal && b.navState === "PREVIEW") previewSilently(b.goal.target.x, b.goal.target.y);
    renderB();
  }

  function mapUpdateDemo() {
    if (b.stopping) {
      toast("安全停止进行中，暂不更新地图。", "warn");
      return;
    }
    adapter.bumpMapVersion();
    b.mapVersion = adapter.mapVersion;
    b.mapUpdatedAt = Date.now();
    b.mappingState = "updated";
    viewB.pulseMapUpdate();
    viewB.setMapping(false);
    addLog(b.logs, $("bLog"), "地图已更新 · 演示版本 v" + b.mapVersion, "ok");
    const invalidated = ["NAVIGATING", "PREVIEW", "PLANNING", "REPLANNING"].indexOf(b.navState) >= 0;
    if (invalidated) {
      stopNavigationSim();
      if (b.replanTimer) { clearTimeout(b.replanTimer); b.replanTimer = null; }
      clearGoalVisual();
      b.owner = "NONE";
      b.navState = "IDLE";
      addLog(b.logs, $("bLog"), "地图版本变化，现有目标已失效", "warn");
      toast("地图已更新，现有目标已失效（演示）", "warn");
    } else {
      toast("地图已更新（演示）", "ok");
    }
    if (b.mapTimer) clearTimeout(b.mapTimer);
    b.mapTimer = setTimeout(() => {
      b.mappingState = "mapping";
      viewB.setMapping(true);
      renderB();
    }, 6000);
    renderB();
  }

  function faultDemo() {
    if (b.stopping) {
      toast("安全停止进行中，暂不能注入定位异常。", "warn");
      return;
    }
    b.fault = true;
    b.stopped = false;
    b.stopFailed = false;
    b.owner = "FAULT";
    b.navState = "FAULT";
    b.inputSource = "none";
    b.velocity = { linear: 0, angular: 0 };
    b.teleopMotion = { linear: 0, angular: 0, deadman: false };
    if (b.replanTimer) { clearTimeout(b.replanTimer); b.replanTimer = null; }
    b.path = null;
    viewB.setPath(null, 0);
    gamepad.setLocked(true);
    if (keyboard) { keyboard.setArmed(false); keyboard.setLocked(true); }
    camB.setFault(true);
    camB.setMotion(0, 0);
    addLog(b.logs, $("bLog"), "模拟定位异常 · 运动已禁止", "bad");
    toast("已模拟定位异常（演示）", "bad");
    renderB();
  }

  /* ------------------------------------------------------------------ */
  /* Modals                                                              */
  /* ------------------------------------------------------------------ */
  function showHistory() {
    const rows = A.MISSION_HISTORY.map((m) =>
      "<tr><td>" + m.date + '</td><td class="mono">' + m.duration + "</td>" +
      "<td>" + m.stations + "</td><td>" + m.slots + "</td>" +
      "<td>" + m.scenario + "</td><td>" + m.anomalies + "</td><td>" + m.result + "</td></tr>"
    ).join("");
    openModal({
      title: "历史巡检记录",
      wide: true,
      body: '<p class="fine" style="margin:0 0 10px">演示复刻 W2.64 的历史记录能力；数值为演示数据，不是本轮运行结果。</p>' +
        '<table class="data"><thead><tr><th>时间</th><th>时长</th><th>观察位</th><th>货位</th><th>场景</th><th>异常</th><th>结果</th></tr></thead><tbody>' +
        rows + "</tbody></table>"
    });
  }

  function showReport() {
    const verified = a.verified.size;
    const counts = { occupied: 0, empty: 0, unknown: 0 };
    a.inventory.slots.forEach((slot) => {
      if (a.verified.has(slot.id)) counts[slot.state] += 1;
    });
    const stationRows = DATA.stations.map((s) => {
      const status = a.status[s.id] || "pending";
      return "<tr><td>" + s.id + '</td><td class="mono">' + s.x.toFixed(2) + ", " + s.y.toFixed(2) +
        "</td><td>" + (status === "done" ? "已完成" : status === "active" ? "进行中" : "未开始") + "</td></tr>";
    }).join("");
    const slotRows = a.inventory.slots.map((slot) => {
      const verifiedSlot = a.verified.has(slot.id);
      return "<tr><td>" + slot.id + '</td><td class="mono">' + (slot.bin || "—") + "</td>" +
        "<td>" + (verifiedSlot ? (slot.state === "unknown" ? "未知（未检出）" : stateLabel(slot.state)) : "待检") + "</td>" +
        "<td>" + (slot.anomalies.length ? slot.anomalies.join(", ") : "—") + "</td></tr>";
    }).join("");
    const anomalyList = a.anomalies.length ? a.anomalies.map((an) =>
      "<li><b>" + an.slot + "</b> · " + an.type + " · " + an.detail + "</li>"
    ).join("") : "<li>未发现异常</li>";
    openModal({
      title: "巡检报告（演示）",
      wide: true,
      body: '<div class="report-grid">' +
        '<div class="report-stat"><span>观察位</span><b>' + Object.values(a.status).filter((s) => s === "done").length + "<small> / 4</small></b></div>" +
        '<div class="report-stat"><span>已核验货位</span><b>' + verified + "<small> / 16</small></b></div>" +
        '<div class="report-stat"><span>占用 / 空置 / 未知</span><b>' + counts.occupied + " / " + counts.empty + " / " + counts.unknown + "</b></div>" +
        '<div class="report-stat"><span>异常</span><b>' + a.anomalies.length + "</b></div></div>" +
        '<div class="report-note">本报告来自交互原型演示数据，用于展示 W2.64 既有报告结构；不代表真实识别验收结果。</div>' +
        '<h4 style="color:#7f93a3;font-size:10px;letter-spacing:.1em;margin:14px 0 4px">观察位</h4>' +
        '<table class="data"><thead><tr><th>观察位</th><th>坐标</th><th>状态</th></tr></thead><tbody>' + stationRows + "</tbody></table>" +
        '<h4 style="color:#7f93a3;font-size:10px;letter-spacing:.1em;margin:16px 0 4px">货位明细</h4>' +
        '<table class="data"><thead><tr><th>货位</th><th>货箱</th><th>状态</th><th>关联异常</th></tr></thead><tbody>' + slotRows + "</tbody></table>" +
        '<h4 style="color:#7f93a3;font-size:10px;letter-spacing:.1em;margin:16px 0 4px">异常摘要</h4>' +
        '<ul style="margin:0;padding-left:18px;color:#b9cbd9;font-size:11px;line-height:1.7">' + anomalyList + "</ul>"
    });
  }

  function showGuide() {
    openModal({
      title: "操作说明 · 两种模式 · 三种驾驶方式",
      wide: true,
      body: '<div class="guide-grid">' +
        '<div class="guide-card"><h3><span class="num">A</span>固定地图巡检</h3><p>开始巡检后沿固定路线前往 4 个观察位，逐位核验 16 个货位。可暂停、停止、切换演示场景，查看异常、中文语音、历史记录与巡检报告。</p></div>' +
        '<div class="guide-card"><h3><span class="num">B</span>鼠标自主导航</h3><p>点击地图空闲区域 → 查看目标点与路径预览 → 点击“开始导航”下发。导航中再次点击地图会先取消当前导航并预览新目标。滚轮缩放、拖拽平移、双击复位。</p></div>' +
        '<div class="guide-card"><h3><span class="num">B</span>手柄 / 键盘驾驶</h3><p>先在“控制模式”切换到人工遥控，再选择手柄或键盘。手柄左摇杆移动/转向，按住 LB 才可运动；键盘 W/S 前后、A/D 或方向键转向，松开即停，Shift 高速。</p></div>' +
        "</div>" +
        '<ul class="guide-list">' +
        "<li><b>控制权互斥：</b>自主导航与人工遥控不能同时生效；导航中接管会被拒绝并给出原因。</li>" +
        "<li><b>目标校验：</b>点击目标会基于真实 OccupancyGrid 的栅格状态、离障碍距离和路径检查；不会只用 PNG 判断。</li>" +
        "<li><b>安全停止：</b>STOP 会依次显示“正在请求停止”“正在取消导航”“已确认停止”；可在高级诊断中开启停止失败演示，查看“停止失败”。</li>" +
        "<li><b>演示边界：</b>页面使用 W2.57 历史地图离线副本与 Mock 适配器。机器人、库存、手柄与相机均为演示数据，不连接 ROS 2 / Nav2，不发送运动指令。</li>" +
        "</ul>"
    });
  }

  function padMapSvg() {
    return '<svg class="pad-svg" viewBox="0 0 330 226" aria-label="手柄映射示意">' +
      '<path d="M82 46h166c24 0 37 18 44 44l17 62c6 21-11 35-30 24l-45-29H96l-45 29c-19 11-36-3-30-24l17-62c7-26 20-44 44-44z" fill="#16232e" stroke="#33495b" stroke-width="2"/>' +
      '<circle cx="118" cy="100" r="24" fill="#0b141b" stroke="#466072" stroke-width="2"/>' +
      '<circle cx="118" cy="100" r="8" fill="#7e94a5"/>' +
      '<circle cx="218" cy="116" r="21" fill="#0b141b" stroke="#466072" stroke-width="2"/>' +
      '<circle cx="218" cy="116" r="7" fill="#7e94a5"/>' +
      '<circle cx="252" cy="85" r="12" fill="#1d2e3c" stroke="#f0b23f" stroke-width="1.5"/><text x="252" y="89" fill="#ffd98f" font-size="10" text-anchor="middle" font-family="Segoe UI">A</text>' +
      '<circle cx="281" cy="64" r="12" fill="#1d2e3c" stroke="#466072"/><text x="281" y="68" fill="#dce8f2" font-size="10" text-anchor="middle" font-family="Segoe UI">B</text>' +
      '<circle cx="223" cy="64" r="12" fill="#1d2e3c" stroke="#466072"/><text x="223" y="68" fill="#dce8f2" font-size="10" text-anchor="middle" font-family="Segoe UI">X</text>' +
      '<circle cx="252" cy="43" r="12" fill="#1d2e3c" stroke="#466072"/><text x="252" y="47" fill="#dce8f2" font-size="10" text-anchor="middle" font-family="Segoe UI">Y</text>' +
      '<rect x="66" y="43" width="28" height="10" rx="3" fill="#2a4050" stroke="#f0b23f"/><text x="80" y="38" fill="#ffd98f" font-size="9" text-anchor="middle" font-family="Segoe UI">LB</text>' +
      '<rect x="66" y="58" width="28" height="10" rx="3" fill="#22323f" stroke="#466072"/><text x="80" y="82" fill="#9fb4c4" font-size="9" text-anchor="middle" font-family="Segoe UI">LT</text>' +
      '<rect x="236" y="43" width="28" height="10" rx="3" fill="#2a4050" stroke="#f0b23f"/><text x="250" y="38" fill="#ffd98f" font-size="9" text-anchor="middle" font-family="Segoe UI">RB</text>' +
      '<text x="118" y="143" fill="#9fb4c4" font-size="9" text-anchor="middle" font-family="Segoe UI">左摇杆 · 移动/转向</text>' +
      '<text x="118" y="156" fill="#6e8494" font-size="8" text-anchor="middle" font-family="Segoe UI">axes 0 / 1</text>' +
      '<text x="252" y="163" fill="#ffd98f" font-size="9" text-anchor="middle" font-family="Segoe UI">A 接管 · B 交还</text>' +
      '<text x="252" y="176" fill="#9fb4c4" font-size="9" text-anchor="middle" font-family="Segoe UI">X 取消 · Y 相机</text>' +
      '<text x="165" y="207" fill="#6e8494" font-size="9" text-anchor="middle" font-family="Segoe UI">安全停止：界面按钮 · 手柄急停键待对齐</text>' +
      "</svg>";
  }

  function showPadMapping() {
    const pad = b.pad;
    const device = pad && pad.connected
      ? (pad.source === "demo" ? "演示手柄（非真实设备）" : pad.deviceName + " · " + pad.deviceId)
      : "未连接手柄";
    const rows = G.MAPPING.map((m) =>
      '<div class="mapping-row"><b>' + m.raw + "</b><span><b style=\"color:#dbe7ef;font-family:inherit;font-size:11px\">" +
      m.action + "</b><br>" + m.xbox + " / " + m.playstation + " · " + m.status + "</span></div>"
    ).join("");
    openModal({
      title: "游戏手柄映射",
      wide: true,
      body: '<div class="pad-map">' + padMapSvg() +
        '<div><div class="pad-live-row" style="margin-bottom:8px"><span>当前设备</span><b>' + device + "</b></div>" +
        '<div class="mapping-table">' + rows + "</div>" +
        '<div class="report-note">首轮映射按任务书：左摇杆移动/转向，LB 为 Deadman，LT 低速，RB 高速，A 接管，B 交还，X 取消导航，Y 切换相机。最终映射仍需 Codex 的真实 ROS 设备测试与 B/C 阶段 API 契约确认；原始按键索引必须以后端记录为准。</div>' +
        '<p class="fine">浏览器 Gamepad API 只能证明页面检测到设备，不能证明 ROS 端已收到对应指令；本原型不发送任何运动指令。</p></div></div>'
    });
  }

  function showPadDemo() {
    const pad = b.pad;
    const connected = !!(pad && pad.source === "demo" && pad.connected);
    openModal({
      title: "手柄演示输入（模拟）",
      allowDriving: true,
      body: '<div class="report-note">演示输入只改变本页面的界面状态，不会启动 ROS 2 / Nav2，也不会发送机器人运动指令。取消勾选 Deadman 等同于松开 LB，速度会立即归零。</div>' +
        '<div class="btn-row" style="margin-bottom:10px">' +
        '<button type="button" id="demoPadConnect" class="' + (connected ? "" : "primary") + '">接入演示手柄</button>' +
        '<button type="button" id="demoPadDisconnect">断开演示手柄</button></div>' +
        '<div class="pad-live">' +
        '<div class="pad-live-row"><span>设备</span><b id="demoPadName">' + (connected ? "演示手柄（非真实设备）" : "未接入") + "</b></div>" +
        '<div class="pad-live-row"><span>安全使能 LB</span><b><label style="display:inline-flex;align-items:center;gap:6px"><input type="checkbox" id="demoDeadman"' + (connected && b.padMotion.deadman ? " checked" : "") + "> 保持按下（Deadman）</label></b></div>" +
        '<div class="pad-live-row"><span>速度档位</span><b><span class="seg" id="demoTier" style="margin:0;display:inline-flex">' +
        ["low", "medium", "high"].map((t) => '<button type="button" data-tier="' + t + '" style="height:24px;padding:0 9px;font-size:10px">' +
          ({ low: "低速", medium: "中速", high: "高速" }[t]) + "</button>").join("") + "</span></b></div>" +
        '<div class="pad-live-row"><span>线速度 / 角速度</span><b id="demoMotionValue">0.00 m/s · 0.00 rad/s</b></div>' +
        "</div>" +
        '<div style="display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:10px 0">' +
        '<label class="fine">左摇杆 前后（Y）<input type="range" id="demoAxisY" min="-100" max="100" value="0" style="width:100%"></label>' +
        '<label class="fine">左摇杆 转向（X）<input type="range" id="demoAxisX" min="-100" max="100" value="0" style="width:100%"></label>' +
        "</div>" +
        '<div class="btn-row">' +
        '<button type="button" data-demo-action="claim">A · 接管</button>' +
        '<button type="button" data-demo-action="release">B · 交还</button>' +
        '<button type="button" data-demo-action="cancelNav">X · 取消导航</button>' +
        '<button type="button" data-demo-action="switchCamera">Y · 切换相机</button>' +
        "</div>" +
        '<p class="fine" style="margin-top:10px">松开 Deadman、断开手柄或关闭页面都会让页面速度归零；这只是界面状态，不是 ROS 安全链路的证明。</p>',
      onOpen: bindDemoModal
    });
  }

  function bindDemoModal() {
    const connect = $("demoPadConnect");
    const disconnect = $("demoPadDisconnect");
    const deadman = $("demoDeadman");
    const tierBox = $("demoTier");
    const axisX = $("demoAxisX");
    const axisY = $("demoAxisY");
    const motionValue = $("demoMotionValue");
    const name = $("demoPadName");
    let tier = (b.pad && b.pad.tier) || "medium";

    function paintTier() {
      if (!tierBox) return;
      tierBox.querySelectorAll("button").forEach((btn) => {
        btn.classList.toggle("active", btn.getAttribute("data-tier") === tier);
      });
    }
    function sync() {
      if (!gamepad || !deadman) return;
      gamepad.setDemoInput({
        deadman: deadman.checked,
        tier,
        axes: [Number(axisX.value) / 100, Number(axisY.value) / -100]
      });
      const pad = b.pad;
      if (pad) {
        motionValue.textContent = (b.owner === "TELEOP" ? b.velocity.linear : pad.linear).toFixed(2) +
          " m/s · " + (b.owner === "TELEOP" ? b.velocity.angular : pad.angular).toFixed(2) + " rad/s";
      }
    }
    if (connect) connect.addEventListener("click", () => {
      gamepad.enterDemo();
      if (b.owner === "TELEOP") switchInput("gamepad");
      gamepad.setDemoInput({ deadman: false, tier, axes: [0, 0] });
      name.textContent = "演示手柄（非真实设备）";
      connect.classList.remove("primary");
      toast("已接入演示手柄（非真实设备）", "warn");
    });
    if (disconnect) disconnect.addEventListener("click", () => {
      gamepad.exitDemo();
      if (deadman) deadman.checked = false;
      name.textContent = "未接入";
      if (motionValue) motionValue.textContent = "0.00 m/s · 0.00 rad/s";
      toast("已断开演示手柄", "warn");
    });
    if (deadman) deadman.addEventListener("change", sync);
    if (tierBox) tierBox.querySelectorAll("button").forEach((btn) => {
      btn.addEventListener("click", () => {
        tier = btn.getAttribute("data-tier");
        paintTier();
        sync();
      });
    });
    if (axisX) axisX.addEventListener("input", sync);
    if (axisY) axisY.addEventListener("input", sync);
    document.querySelectorAll("[data-demo-action]").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (!(b.pad && b.pad.source === "demo")) gamepad.enterDemo();
        gamepad.pressDemo(btn.getAttribute("data-demo-action"));
        setTimeout(() => {
          if (name && b.pad) name.textContent = b.pad.connected ? "演示手柄（非真实设备）" : "未接入";
        }, 20);
      });
    });
    paintTier();
  }

  /* ------------------------------------------------------------------ */
  /* Mode switching / chrome                                             */
  /* ------------------------------------------------------------------ */
  function setMode(mode) {
    const previous = currentMode;
    currentMode = mode === "a" ? "a" : "b";
    if (currentMode === "a") {
      if (keyboard) keyboard.setArmed(false);
      if (b.owner === "TELEOP") {
        b.teleopMotion = { linear: 0, angular: 0, deadman: false };
        b.velocity = { linear: 0, angular: 0 };
      }
      if (b.navState === "NAVIGATING") b.hiddenAt = performance.now();
    } else {
      if (b.hiddenAt) {
        if (b.navState === "NAVIGATING") b.navStart += performance.now() - b.hiddenAt;
        b.hiddenAt = null;
      }
      if (keyboard) {
        const locked = b.stopped || b.fault || b.stopping || b.stopFailed;
        keyboard.setLocked(locked);
        keyboard.setArmed(!locked && b.owner === "TELEOP" && b.inputSource === "keyboard");
      }
    }
    $("app").setAttribute("data-mode", currentMode);
    $("modeA").hidden = currentMode !== "a";
    $("modeB").hidden = currentMode !== "b";
    $("modeBtnA").classList.toggle("active", currentMode === "a");
    $("modeBtnB").classList.toggle("active", currentMode === "b");
    $("modeBtnA").setAttribute("aria-selected", String(currentMode === "a"));
    $("modeBtnB").setAttribute("aria-selected", String(currentMode === "b"));
    if (currentMode === "b") {
      setTimeout(() => { viewB.resize(); if (!viewB.userAdjusted) viewB.resetView(); }, 30);
      updateBChips(navStateView());
      renderB();
    } else {
      setTimeout(() => { viewA.resize(); if (!viewA.userAdjusted) viewA.resetView(); }, 30);
      updateBChips(navStateView());
      renderA();
    }
    updateDiagnostics();
  }

  function openDrawer() {
    drawerView = true;
    lockOverlayMotion();
    drawerMotionLock = true;
    $("drawer").hidden = false;
    $("scrim").hidden = false;
    renderEndpoints();
    updateDiagnostics();
  }
  function closeDrawer() {
    drawerView = false;
    $("drawer").hidden = true;
    $("scrim").hidden = true;
    if (drawerMotionLock) {
      drawerMotionLock = false;
      unlockOverlayMotion();
    }
  }

  /* ------------------------------------------------------------------ */
  /* URL presets for deterministic screenshots                           */
  /* ------------------------------------------------------------------ */
  function applyPreset(name) {
    if (!name) return;
    b.freeze = true;
    if (name.indexOf("a-") === 0) {
      setMode("a");
      if (name === "a-idle") return;
      const scenario = name === "a-anomaly" ? "SCN-B" : "SCN-A";
      $("aScenario").value = scenario;
      resetA(scenario);
      if (name === "a-run") {
        a.running = true;
        a.phase = "travel";
        a.progressT = 1.62;
        a.nextStop = 2;
        a.status = { A1: "done", A2: "active" };
        a.verified = new Set(a.inventory.slots.slice(0, 4).map((s) => s.id));
        a.activeStation = "A2";
        a.elapsed = 74;
        activateStation(DATA.stations[1]);
        addLog(a.logs, $("aLog"), "开始巡检 · 场景「正常巡检」", "ok");
        addLog(a.logs, $("aLog"), "到达观察位 A1，开始识别", "");
        addLog(a.logs, $("aLog"), "A1 核验完成 · 4 货位 · 无异常", "ok");
        addLog(a.logs, $("aLog"), "前往观察位 A2", "");
        a.lastVoice = "前往观察位 A2，正在识别货位标记。";
        const pose = M.interpolatePolyline(ROUTE, a.progressT);
        viewA.setPose(pose.x, pose.y, pose.yaw);
        renderA();
      } else if (name === "a-done" || name === "a-anomaly") {
        a.running = false;
        a.phase = "done";
        a.progressT = 5;
        a.nextStop = 6;
        a.status = {};
        DATA.stations.forEach((s) => { a.status[s.id] = "done"; });
        a.verified = new Set(a.inventory.slots.map((s) => s.id));
        a.anomalies = a.inventory.anomalies.slice();
        a.elapsed = 318;
        a.activeStation = null;
        activateStation(DATA.stations[1]);
        a.activeStation = null;
        a.status.A2 = "done";
        addLog(a.logs, $("aLog"), "巡检完成 · 已返回起点", "ok");
        addLog(a.logs, $("aLog"), "共核验 16 货位 · 异常 " + a.anomalies.length + " 项", a.anomalies.length ? "warn" : "ok");
        a.lastVoice = "巡检完成，共核验十六个货位。";
        viewA.setPose(DATA.home.x, DATA.home.y, 0);
        renderA();
      }
      return;
    }
    setMode("b");
    if (name === "b-idle") return;
    if (name === "b-mapupdate") { mapUpdateDemo(); return; }
    if (name === "b-fault") { faultDemo(); return; }
    if (name === "b-invalid") {
      const p = findCellWorldByState(M.STATE_OCCUPIED, { x0: 0.4, y0: 2.2, x1: 3.2, y1: 3.0 }) ||
        findCellWorldByState(M.STATE_OCCUPIED);
      if (p) pickGoal(p.x, p.y);
      return;
    }
    if (name === "b-teleop") {
      gamepad.enterDemo();
      claimTeleop("gamepad");
      gamepad.setDemoInput({ deadman: true, tier: "medium", axes: [-0.32, -0.62] });
      b.pose.x = DATA.home.x + 0.55;
      b.pose.y = DATA.home.y + 0.15;
      b.pose.yaw = 0;
      grid.setRobotPose(b.pose.x, b.pose.y, b.pose.yaw);
      viewB.setPose(b.pose.x, b.pose.y, b.pose.yaw);
      b.padMotion = { linear: 0.124, angular: 0.272, deadman: true };
      b.teleopMotion = { linear: 0.124, angular: 0.272, deadman: true };
      b.velocity = { linear: 0.124, angular: 0.272 };
      b.battery = 84;
      renderB();
      return;
    }
    if (name === "b-teleop-keys") {
      b.freeze = true;
      claimTeleop("keyboard");
      b.pose.x = DATA.home.x + 0.45;
      b.pose.y = DATA.home.y + 0.20;
      b.pose.yaw = 0;
      grid.setRobotPose(b.pose.x, b.pose.y, b.pose.yaw);
      viewB.setPose(b.pose.x, b.pose.y, b.pose.yaw);
      window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", key: "w", bubbles: true }));
      window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyD", key: "d", bubbles: true }));
      b.teleopMotion = { linear: 0.18, angular: 0.80, deadman: true };
      b.velocity = { linear: 0.18, angular: 0.80 };
      b.battery = 84;
      renderB();
      return;
    }
    if (name === "b-stop-request") { showStopDemo("requesting"); return; }
    if (name === "b-stop-cancel") { showStopDemo("canceling"); return; }
    if (name === "b-stop-ok") { showStopDemo("confirmed"); return; }
    if (name === "b-stop-fail") { showStopDemo("failed"); return; }
    if (name === "b-guide") { showGuide(); return; }
    if (name === "pad-map") { showPadMapping(); return; }
    if (name === "pad-demo") {
      gamepad.enterDemo();
      gamepad.setDemoInput({ deadman: true, tier: "medium", axes: [-0.25, -0.55] });
      showPadDemo();
      return;
    }
    const from = { x: 0.0, y: 0.0 };
    let target = findWorldNear(4.55, 0.55, 0.40) || findWorldNear(4.2, 0.0, 0.35);
    if (!target) target = findWorldNear(1.25, -0.6, 0.3);
    if (!target) return;
    b.pose = { x: from.x, y: from.y, yaw: 0 };
    grid.setRobotPose(from.x, from.y, 0);
    viewB.setPose(from.x, from.y, 0);
    pickGoal(target.x, target.y);
    if (name === "b-nav") {
      const wait = setInterval(() => {
        if (b.goal && b.navState === "PREVIEW") {
          clearInterval(wait);
          b.navState = "NAVIGATING";
          b.owner = "NAV2";
          b.path = b.goal.path.slice();
          b.navDistance = b.goal.distance;
          b.navDuration = 24;
          b.pathFraction = 0.42;
          b.navStart = performance.now() - b.navDuration * 0.42 * 1000;
          b.velocity = { linear: 0.22, angular: 0 };
          const split = M.splitPathByFraction(b.path, 0.42);
          const t = split.traveled;
          const last = t[t.length - 1];
          const prev = t[t.length - 2] || b.path[0];
          b.pose = { x: last.x, y: last.y, yaw: Math.atan2(last.y - prev.y, last.x - prev.x) };
          grid.setRobotPose(b.pose.x, b.pose.y, b.pose.yaw);
          viewB.setPose(b.pose.x, b.pose.y, b.pose.yaw);
          viewB.setPath(b.path, 0.42);
          viewB.setGoal({ x: b.goal.target.x, y: b.goal.target.y });
          b.battery = 85;
          renderB();
        }
      }, 40);
    }
  }

  /* ------------------------------------------------------------------ */
  /* Self-test                                                           */
  /* ------------------------------------------------------------------ */
  async function runSelfTest() {
    const results = [];
    const check = (name, ok, detail) => {
      results.push({ name, ok: !!ok, detail: detail == null ? "" : String(detail) });
    };
    try {
      check("map.size", DATA.meta.width === 162 && DATA.meta.height === 122,
        DATA.meta.width + "x" + DATA.meta.height);
      check("map.resolution", Math.abs(DATA.meta.resolution - 0.05) < 1e-9, DATA.meta.resolution);
      check("map.map_id", DATA.meta.map_id === "sha256:5c7c8de6e6db8f56", DATA.meta.map_id);
      check("map.source", DATA.meta.source.indexOf("inventory_mapping") >= 0, DATA.meta.source);
      const freeRatio = (() => {
        let free = 0;
        for (let i = 0; i < grid.cells.length; i += 1) if (grid.cells[i] === M.STATE_FREE) free += 1;
        return free / grid.cells.length;
      })();
      check("grid.free_ratio", freeRatio > 0.3 && freeRatio < 0.9, freeRatio.toFixed(3));

      const occupied = findCellWorldByState(M.STATE_OCCUPIED);
      const unknown = (() => {
        for (let row = 0; row < grid.height; row += 1) {
          for (let col = 0; col < grid.width; col += 1) {
            if (grid.stateAt(col, row) === M.STATE_UNKNOWN) return grid.cellCenterWorld(col, row);
          }
        }
        return null;
      })();
      check("validate.occupied", occupied && grid.validateGoal(occupied.x, occupied.y).code === "OCCUPIED");
      check("validate.unknown", unknown && grid.validateGoal(unknown.x, unknown.y).code === "UNKNOWN");
      check("validate.outside", grid.validateGoal(99, 99).code === "OUT_OF_BOUNDS");
      const valid = findWorldNear(4.4, 0.4, 0.4);
      check("validate.free", valid && grid.validateGoal(valid.x, valid.y).ok, valid && valid.x.toFixed(2) + "," + valid.y.toFixed(2));
      if (valid) {
        const plan = planner.plan(DATA.home.x, DATA.home.y, valid.x, valid.y);
        check("planner.path", plan.ok && plan.path.length >= 2, plan.ok ? plan.path.length + " pts" : plan.reason);
        if (plan.ok) {
          let inside = true;
          for (let i = 0; i < plan.path.length; i += 1) {
            const st = grid.stateAtWorld(plan.path[i].x, plan.path[i].y);
            if (st !== M.STATE_FREE) inside = false;
          }
          check("planner.free_vertices", inside);
        }
      }
      const before = b.navState;
      const preview = valid ? await adapter.previewGoal(valid.x, valid.y) : null;
      check("adapter.preview.accepted", preview && preview.accepted, preview && preview.distance.toFixed(2));
      check("adapter.preview.does_not_mutate", b.navState === before, before + " -> " + b.navState);
      const badPreview = occupied ? await adapter.previewGoal(occupied.x, occupied.y) : null;
      check("adapter.preview.rejects", badPreview && !badPreview.accepted && /障碍|未建图|距离/.test(badPreview.reason || ""), badPreview && badPreview.reason);
      check("adapter.mock_flag", preview && preview.mock === true && preview.source === "mock");

      setMode("a");
      check("mode.a.visible", !$("modeA").hidden && $("modeB").hidden);
      setMode("b");
      check("mode.b.visible", $("modeA").hidden && !$("modeB").hidden);

      let lastMotion = null;
      const prevOnMotion = gamepad.onMotion;
      gamepad.onMotion = (m) => { lastMotion = m; if (prevOnMotion) prevOnMotion(m); };
      gamepad.enterDemo();
      gamepad.setDemoInput({ deadman: true, tier: "low", axes: [0, -0.8] });
      gamepad.setDemoInput({ deadman: false });
      gamepad.exitDemo();
      check("gamepad.deadman_release_zero", lastMotion && lastMotion.linear === 0 && lastMotion.angular === 0,
        lastMotion && JSON.stringify(lastMotion));
      gamepad.onMotion = prevOnMotion;

      // Keyboard driving: movement appears while a key is held and drops to zero on release.
      setMode("b");
      const kbOwner = claimTeleop("keyboard");
      await sleep(80);
      window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", key: "w", bubbles: true }));
      await sleep(150);
      const kbLinear = b.velocity.linear;
      const kbDeadman = !!(b.keyboard && b.keyboard.active);
      window.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyW", key: "w", bubbles: true }));
      await sleep(150);
      const kbZero = b.velocity.linear;
      check("keyboard.claim", kbOwner === true && b.inputSource === "keyboard");
      check("keyboard.press_moves", kbLinear > 0 && kbDeadman, kbLinear.toFixed(3));
      check("keyboard.release_zero", kbZero === 0, kbZero.toFixed(3));
      releaseTeleop();

      // STOP success path.
      requestStop("自检");
      await sleep(1250);
      check("stop.confirmed", b.stopped && b.stopPhase === "confirmed" && !b.stopping,
        b.stopPhase + " / stopped=" + b.stopped);
      closeStopLayer();
      resetSafety();
      // STOP failure path is explicit and never claimed as stopped.
      b.stopFailNext = true;
      requestStop("自检失败");
      await sleep(1250);
      check("stop.failed", b.stopFailed && b.stopPhase === "failed" && !b.stopped,
        b.stopPhase + " / stopped=" + b.stopped);
      closeStopLayer();
      resetSafety();
      // All four required STOP captions are renderable.
      showStopDemo("requesting");
      const stopRequestText = $("stopTitle").textContent;
      showStopDemo("canceling");
      const stopCancelText = $("stopTitle").textContent;
      showStopDemo("confirmed");
      const stopOkText = $("stopTitle").textContent;
      showStopDemo("failed");
      const stopFailText = $("stopTitle").textContent;
      clearInjections();
      resetSafety();
      $("stopLayer").hidden = true;
      check("stop.captions",
        /正在请求停止/.test(stopRequestText) && /正在取消导航/.test(stopCancelText) &&
        /已确认停止/.test(stopOkText) && /停止失败/.test(stopFailText),
        [stopRequestText, stopCancelText, stopOkText, stopFailText].join(" | "));

      const ids = ["modeBtnA", "modeBtnB", "mapA", "mapB", "camA", "camB", "bStartNav", "bCancelNav",
        "bStop", "bPadDemo", "bPadMap", "aStart", "aPause", "aStop", "aScenario", "btnDiagnostics",
        "drawer", "modalLayer", "diagEndpoints", "demoMapUpdate", "demoObstacle", "demoFault", "demoClear",
        "bInputSwitch", "bInputLabel", "bKeyHint", "stopLayer", "stopTitle", "stopRetry", "stopClose",
        "demoStopFail", "btnGuide"];
      const missing = ids.filter((id) => !$(id));
      check("dom.ids", missing.length === 0, missing.join(","));

      const endpoints = adapter.endpoints();
      check("endpoints.existing", endpoints.filter((e) => e.status === "existing").length >= 6,
        endpoints.filter((e) => e.status === "existing").length);
      check("endpoints.pending", endpoints.filter((e) => e.status === "pending").length >= 10,
        endpoints.filter((e) => e.status === "pending").length);
    } catch (err) {
      results.push({ name: "selftest.exception", ok: false, detail: err && err.stack ? err.stack : String(err) });
    }
    const fail = results.filter((r) => !r.ok);
    const payload = {
      ok: fail.length === 0,
      pass: results.length - fail.length,
      fail: fail.length,
      at: new Date().toISOString(),
      results
    };
    const box = $("selftest");
    box.textContent = JSON.stringify(payload, null, 2);
    box.hidden = false;
    document.body.setAttribute("data-selftest", payload.ok ? "pass" : "fail");
    window.__W267_SELFTEST__ = payload;
    if (window.console) {
      console[payload.ok ? "info" : "error"]("W2.67 selftest", payload.ok ? "PASS" : "FAIL", payload);
    }
    return payload;
  }

  /* ------------------------------------------------------------------ */
  /* Bindings / init                                                     */
  /* ------------------------------------------------------------------ */
  function bindUI() {
    $("modeBtnA").addEventListener("click", () => setMode("a"));
    $("modeBtnB").addEventListener("click", () => setMode("b"));
    $("btnGuide").addEventListener("click", showGuide);
    $("btnDiagnostics").addEventListener("click", openDrawer);
    $("drawerClose").addEventListener("click", closeDrawer);
    $("scrim").addEventListener("click", () => {
      if (drawerView) closeDrawer();
    });
    $("modalClose").addEventListener("click", closeModal);
    $("modalLayer").addEventListener("click", (e) => {
      if (e.target === $("modalLayer")) closeModal();
    });
    $("stopClose").addEventListener("click", closeStopLayer);
    $("stopRetry").addEventListener("click", () => requestStop("重试"));
    document.addEventListener("keydown", (e) => {
      if (e.key === "Escape") {
        if (!$("stopLayer").hidden) {
          if (!b.stopping) closeStopLayer();
          return;
        }
        if (!$("modalLayer").hidden) closeModal();
        else if (drawerView) closeDrawer();
      }
    });

    $("aStart").addEventListener("click", startMission);
    $("aPause").addEventListener("click", pauseMission);
    $("aStop").addEventListener("click", stopMission);
    $("aScenario").addEventListener("change", (e) => loadScenario(e.target.value));
    $("aVoiceToggle").addEventListener("change", (e) => {
      a.voiceEnabled = e.target.checked;
      if (!a.voiceEnabled && window.speechSynthesis) window.speechSynthesis.cancel();
      a.lastVoice = a.voiceEnabled ? "语音已开启" : "语音已关闭";
      renderA();
    });
    $("aReplayVoice").addEventListener("click", () => {
      speak(a.lastVoice);
      renderA();
    });
    $("aHistory").addEventListener("click", showHistory);
    $("aReport").addEventListener("click", showReport);

    $("bStartNav").addEventListener("click", startNavigation);
    $("bCancelNav").addEventListener("click", () => clearGoalOnly());
    $("bStop").addEventListener("click", () => safetyStop("界面按钮"));
    $("bReset").addEventListener("click", resetSafety);
    $("bControlSeg").addEventListener("click", (e) => {
      const btn = e.target.closest("button[data-ctl]");
      if (!btn) return;
      switchControl(btn.getAttribute("data-ctl"));
    });
    $("bInputSwitch").addEventListener("click", (e) => {
      const btn = e.target.closest("button[data-input]");
      if (!btn) return;
      switchInput(btn.getAttribute("data-input"));
    });
    $("bPadDemo").addEventListener("click", showPadDemo);
    $("bPadMap").addEventListener("click", showPadMapping);

    $("demoMapUpdate").addEventListener("click", mapUpdateDemo);
    $("demoObstacle").addEventListener("click", injectObstacle);
    $("demoFault").addEventListener("click", faultDemo);
    $("demoStopFail").addEventListener("click", () => {
      b.stopFailNext = !b.stopFailNext;
      syncStopFailToggle();
      toast(b.stopFailNext ? "下一次 STOP 将演示停止失败（不冒充已停止）" : "已关闭停止失败演示", "warn");
    });
    $("demoClear").addEventListener("click", clearInjections);
  }

  function initLogs() {
    addLog(a.logs, $("aLog"), "演示页面已载入 · W2.64 能力复刻", "");
    addLog(a.logs, $("aLog"), "固定地图：W2.57 历史 SLAM 离线副本", "");
    addLog(a.logs, $("aLog"), "语音与巡检数据均为演示，未连接机器人", "warn");
    addLog(b.logs, $("bLog"), "演示页面已载入 · 未连接 ROS 2 / Nav2", "warn");
    addLog(b.logs, $("bLog"), "目标校验：W2.57 离线 OccupancyGrid", "");
    addLog(b.logs, $("bLog"), "手柄与运动均为界面演示，不发送真实指令", "");
  }

  function init() {
    initLogs();
    $("aVoiceToggle").checked = a.voiceEnabled;
    camA.setObservation(DATA.stations[0].id, stationSlots(DATA.stations[0].id), a.inventory.scenarioLabel);
    renderA();
    gamepad = new G.GamepadController({
      onState: onPadState,
      onMotion: onPadMotion,
      onAction: onPadAction
    });
    keyboard = new K.KeyboardController({
      onState: onKeyboardState,
      onMotion: onKeyboardMotion,
      isBlocked: () => !$("modalLayer").hidden || !$("drawer").hidden || !$("stopLayer").hidden
    });
    syncStopFailToggle();
    renderEndpoints();
    renderB();
    updateVision(true);
    setMode(PARAMS.get("mode") === "a" ? "a" : "b");

    setInterval(() => {
      $("clock").textContent = timeNow();
    }, 1000);
    $("clock").textContent = timeNow();

    setInterval(() => {
      if (currentMode !== "b") return;
      if (!b.freeze) tickB(0.1);
      else {
        const age = Math.max(0, Math.round((Date.now() - b.mapUpdatedAt) / 1000));
        $("bMapAge").textContent = b.mappingState === "updated" ? "地图已更新" :
          (age < 5 ? "刚刚更新" : age + " 秒前更新");
      }
    }, 100);

    setInterval(() => {
      if (currentMode === "a") tickA(0.1);
    }, 100);

    const preset = PARAMS.get("shot") || PARAMS.get("preset");
    if (preset) {
      setTimeout(() => applyPreset(preset), 120);
    }
    if (PARAMS.get("selftest") === "1") {
      setTimeout(runSelfTest, 250);
    }

    window.W267_APP = {
      grid, planner, adapter, viewA, viewB, camA, camB,
      get gamepad() { return gamepad; },
      get keyboard() { return keyboard; },
      state: { a, b },
      setMode,
      preset: applyPreset,
      pickGoal,
      startNavigation,
      cancelNavigation,
      requestStop,
      safetyStop,
      switchInput,
      showGuide,
      runSelfTest,
      selftest: null
    };
  }

  init();
})();
