(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const stateBadge = $("stateBadge");
  const supervisorState = $("supervisorState");
  const supervisorReason = $("supervisorReason");
  const navigationOpen = $("navigationOpen");
  const mapAge = $("mapAge");
  const mapId = $("mapId");
  const mapStamp = $("mapStamp");
  const mapSize = $("mapSize");
  const mapFrame = $("mapFrame");
  const robotPose = $("robotPose");
  const staleFlag = $("staleFlag");
  const mapImage = $("mapImage");
  const mapOverlay = $("mapOverlay");
  const mapWrap = $("mapWrap");
  const mapEmpty = $("mapEmpty");
  const robotMarker = $("robotMarker");
  const robotHeading = $("robotHeading");
  const ackButton = $("ackButton");
  const resetButton = $("resetButton");
  const actionMessage = $("actionMessage");
  const operationResult = $("operationResult");
  const gatewayHealth = $("gatewayHealth");
  const lastPoll = $("lastPoll");

  let currentMapId = null;
  let currentMeta = null;

  function fmt(value, digits = 3) {
    return (typeof value === "number" && Number.isFinite(value)) ? value.toFixed(digits) : "—";
  }

  function classForState(state) {
    if (state === "OK") return "state-ok";
    if (state === "DEGRADED") return "state-degraded";
    if (state === "FAULT") return "state-fault";
    if (state === "RESET_PENDING") return "state-pending";
    return "state-unknown";
  }

  function setStateBadge(state) {
    stateBadge.textContent = state || "UNKNOWN";
    stateBadge.className = "badge " + classForState(state);
  }

  function mapPoint(meta, x, y) {
    const theta = meta.origin[2] || 0;
    const dx = x - meta.origin[0];
    const dy = y - meta.origin[1];
    const gx = Math.cos(theta) * dx + Math.sin(theta) * dy;
    const gy = -Math.sin(theta) * dx + Math.cos(theta) * dy;
    return { u: gx / meta.resolution, v: meta.height - gy / meta.resolution };
  }

  function applyMap(meta) {
    if (!meta) {
      mapEmpty.classList.remove("hidden");
      mapImage.removeAttribute("src");
      currentMapId = null;
      currentMeta = null;
      return;
    }
    mapEmpty.classList.add("hidden");
    const changed = meta.map_id !== currentMapId;
    if (changed) {
      currentMapId = meta.map_id;
      mapImage.src = "/api/map.png?v=" + encodeURIComponent(meta.map_id);
      mapOverlay.setAttribute("viewBox", "0 0 " + meta.width + " " + meta.height);
      mapWrap.style.aspectRatio = meta.width + " / " + meta.height;
    }
    currentMeta = meta;
    mapId.textContent = meta.map_id;
    const stamp = meta.stamp || {};
    mapStamp.textContent = stamp.sec + "." + String(stamp.nanosec || 0).padStart(9, "0");
    mapSize.textContent = meta.width + " × " + meta.height + " @ " + fmt(meta.resolution, 3) + " m";
    mapFrame.textContent = meta.frame_id;
  }

  function updateRobot(robot, meta) {
    if (!robot || !robot.ok || !meta) {
      robotMarker.classList.add("hidden");
      robotHeading.classList.add("hidden");
      robotPose.textContent = "—";
      return;
    }
    const p = mapPoint(meta, robot.x, robot.y);
    robotMarker.setAttribute("cx", p.u);
    robotMarker.setAttribute("cy", p.v);
    robotMarker.setAttribute("r", Math.max(2.0, Math.min(meta.width, meta.height) * 0.018));
    const len = Math.max(4.0, Math.min(meta.width, meta.height) * 0.045);
    // Image v grows downward; a map yaw of +pi/2 points to negative v.
    const dx = Math.cos(robot.yaw) * len;
    const dy = -Math.sin(robot.yaw) * len;
    robotHeading.setAttribute("x1", p.u);
    robotHeading.setAttribute("y1", p.v);
    robotHeading.setAttribute("x2", p.u + dx);
    robotHeading.setAttribute("y2", p.v + dy);
    robotMarker.classList.remove("hidden");
    robotHeading.classList.remove("hidden");
    robotPose.textContent =
      "map (" + fmt(robot.x) + ", " + fmt(robot.y) + ") yaw " + fmt(robot.yaw, 2) + " rad";
  }

  function renderState(payload) {
    const sup = payload.supervisor || {};
    const state = sup.state || "UNKNOWN";
    setStateBadge(state);
    supervisorState.textContent = state;
    supervisorReason.textContent = sup.reason || "—";
    navigationOpen.textContent = sup.navigation_open ? "true" : "false";
    const meta = payload.map;
    applyMap(meta);
    if (meta) {
      mapAge.textContent = fmt(meta.age_s, 2) + " s" + (meta.stale ? " · STALE" : "");
      staleFlag.classList.toggle("hidden", !meta.stale);
      if (meta.stale) staleFlag.textContent = "STALE · 地图 " + fmt(meta.age_s, 2) + " s 未更新";
    } else {
      mapAge.textContent = "no map";
      staleFlag.classList.add("hidden");
    }
    updateRobot(payload.robot, meta);
    ackButton.disabled = state !== "DEGRADED";
    resetButton.disabled = state !== "FAULT";
    if (payload.operation_result) {
      operationResult.textContent = JSON.stringify(payload.operation_result, null, 2);
    }
    lastPoll.textContent = "updated " + new Date().toLocaleTimeString();
  }

  async function jget(path) {
    const response = await fetch(path, { cache: "no-store" });
    if (!response.ok) throw new Error(path + " HTTP " + response.status);
    return response.json();
  }

  async function poll() {
    try {
      const health = await jget("/api/health");
      gatewayHealth.textContent = "gateway: " + (health.map_ready ? "READY" : "waiting for /map");
      let meta = null;
      try {
        meta = await jget("/api/map/meta");
      } catch (error) {
        meta = null;
      }
      const state = await jget("/api/state");
      state.map = meta;
      renderState(state);
    } catch (error) {
      gatewayHealth.textContent = "gateway: disconnected";
      setStateBadge("UNKNOWN");
    }
  }

  async function postOperator(action, path) {
    actionMessage.textContent = "提交中…";
    try {
      const response = await fetch(path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ operator: true, action: action, note: "operator console" }),
      });
      const payload = await response.json();
      if (!response.ok || !payload.ok) {
        actionMessage.textContent = "拒绝: " + (payload.detail || payload.error || response.status);
        return;
      }
      actionMessage.textContent = "已排队 request_id=" + payload.request_id;
      await poll();
    } catch (error) {
      actionMessage.textContent = "请求失败: " + error.message;
    }
  }

  ackButton.addEventListener("click", () => postOperator("ack_degraded", "/api/operator/ack_degraded"));
  resetButton.addEventListener("click", () => postOperator("reset_fault", "/api/operator/reset_fault"));

  poll();
  setInterval(poll, 1000);
})();
