// Map canvas (occupancy) + SVG overlay (region, slots, stations, route) + C6
// telemetry layers (scan, NavFn plan, MPPI, costmaps, SLAM updates, obstacle).
// Coordinates are the S2 contract's map frame in integer millimetres.  The
// SVG viewBox uses occupancy-grid coordinates so canvas and overlay align.
// Zoom/pan is a CSS transform on the shared #map-viewport wrapper, so the
// base canvas, the two fx canvases and the SVG stay registered pixel-for-pixel.

const NS = "http://www.w3.org/2000/svg";
const STATE_TEXT = { OCCUPIED: "占用", EMPTY: "空置", UNKNOWN: "未判定" };
const DISPLAY_RACK = { A1: "A", A2: "B", B2: "C", B1: "D" };
export function displayRack(id) {
  return DISPLAY_RACK[id] || id || "";
}
export function displaySlot(id) {
  return String(id || "").replace(/^(A1|A2|B1|B2)(?=-)/, rack => DISPLAY_RACK[rack]);
}
export function displayStation(id) {
  return displayRack(String(id || "").replace(/^view:/, "").replace(/^obs_/i, ""));
}

function svgElement(name, attrs = {}, text = "") {
  const node = document.createElementNS(NS, name);
  for (const [key, value] of Object.entries(attrs)) {
    if (value !== undefined && value !== null) node.setAttribute(key, String(value));
  }
  if (text) node.textContent = text;
  return node;
}

function b64ToBytes(value) {
  const binary = atob(value);
  const bytes = new Uint8Array(binary.length);
  for (let index = 0; index < binary.length; index += 1) bytes[index] = binary.charCodeAt(index);
  return bytes;
}

export class MapView {
  constructor({ canvas, svg, tooltip, stage, frame, viewport, scanCanvas, costCanvas,
                handlers = {} }) {
    this.canvas = canvas;
    this.svg = svg;
    this.tooltip = tooltip;
    this.handlers = handlers;
    this.context = null;
    this.region = [];
    this.drawMode = false;
    this.preview = null;
    this.status = null;
    this.slots = [];
    this.selectedStation = null;
    this.selectedSlot = null;
    this._dragIndex = null;
    this._suppressClick = false;
    this.stage = stage || canvas.parentElement;
    this.frame = frame || null;
    this.viewport = viewport;
    this.scanCanvas = scanCanvas;
    this.costCanvas = costCanvas;
    this.view = { z: 1, tx: 0, ty: 0, follow: false };
    this.panEnabled = true;
    this._pan = null;
    this._panEndAt = 0;
    this._coverZ = 1;
    this.telemetry = {};
    this.layers = {
      scan: true, trail: true, plan: true, mppi: true, mapUpdates: true,
      costmapLocal: false, costmapGlobal: false, candidates: false,
      obstacle: true, preview: true,
    };
    this.mapVersion = null;
    this.mapMode = "UNKNOWN";
    this.mapPublisher = null;
    this.mapCells = null;
    this.slamChanged = null;
    this.slamCount = 0;
    this._costCache = { local: null, global: null };
    this.nav = null;
    this._bindEvents();
    if (this.frame && typeof ResizeObserver !== "undefined") {
      // The map card owns the available height; this observer keeps the
      // aspect-correct frame (and therefore every pixel <-> map conversion)
      // fitted after layout, window resize or a rail-tab change.
      this._resizeObserver = new ResizeObserver(() => {
        this.fitStage();
        this.updateFollow();
        this.applyView();
      });
      this._resizeObserver.observe(this.stage);
    }
  }

  // Canvas and SVG share an aspect-correct contain frame. The default scale
  // is one so every edge stays visible, independently of the stage's aspect.
  fitStage() {
    if (!this.frame || !this.context) return;
    const rect = { width: this.stage.clientWidth, height: this.stage.clientHeight };
    const { map } = this.context;
    if (!rect.width || !rect.height || !map.width || !map.height) return;
    const scale = Math.min(rect.width / map.width, rect.height / map.height);
    const width = map.width * scale;
    const height = map.height * scale;
    this.frame.style.width = `${width.toFixed(2)}px`;
    this.frame.style.height = `${height.toFixed(2)}px`;
    this.frame.style.left = `${((rect.width - width) / 2).toFixed(2)}px`;
    this.frame.style.top = `${((rect.height - height) / 2).toFixed(2)}px`;
    this._coverZ = Math.max(1, rect.width / width, rect.height / height);
  }

  // At or above the cover zoom the map must always fill the stage.  Clamping
  // the pan (rather than centering blindly) keeps the robot in view without
  // exposing the dark stage around the map at the corners.
  constrainView() {
    if (!this.frame || !this.stage) return;
    if (this.view.z < this._coverZ - 1e-6) return;
    const sw = this.stage.clientWidth;
    const sh = this.stage.clientHeight;
    const fw = this.frame.offsetWidth;
    const fh = this.frame.offsetHeight;
    const left = this.frame.offsetLeft;
    const top = this.frame.offsetTop;
    if (!sw || !sh || !fw || !fh) return;
    const contentW = fw * this.view.z;
    const contentH = fh * this.view.z;
    if (contentW >= sw) {
      const minTx = sw - left - contentW;
      const maxTx = -left;
      this.view.tx = Math.min(maxTx, Math.max(minTx, this.view.tx));
    }
    if (contentH >= sh) {
      const minTy = sh - top - contentH;
      const maxTy = -top;
      this.view.ty = Math.min(maxTy, Math.max(minTy, this.view.ty));
    }
  }

  frameRect() {
    const node = this.frame || this.stage;
    return node.getBoundingClientRect();
  }

  // ------------------------------------------------------------- context ---
  setContext(context) {
    this.context = context;
    const { map } = context;
    this.canvas.hidden = false;
    this.view = { z: 1, tx: 0, ty: 0, follow: this.view.follow };
    for (const target of [this.canvas, this.scanCanvas, this.costCanvas]) {
      if (!target) continue;
      target.width = map.width * 6;
      target.height = map.height * 6;
    }
    this.drawOccupancy(map.occupancy);
    this.svg.setAttribute("viewBox", `0 0 ${map.width} ${map.height}`);
    this.svg.setAttribute("preserveAspectRatio", "none");
    this.svg.replaceChildren();
    const defs = svgElement("defs");
    defs.innerHTML = `
      <marker id="route-arrow" viewBox="0 0 6 6" refX="5" refY="3" markerWidth="4" markerHeight="4" orient="auto-start-reverse">
        <path d="M 0 0 L 6 3 L 0 6 z" fill="#246ca0"></path>
      </marker>
      <marker id="velocity-arrow" viewBox="0 0 6 6" refX="5" refY="3" markerWidth="3.5" markerHeight="3.5" orient="auto-start-reverse">
        <path d="M 0 0 L 6 3 L 0 6 z" fill="#0f766e"></path>
      </marker>`;
    this.svg.append(defs);
    this.svg.append(svgElement("rect", {
      x: 0,
      y: 0,
      width: map.width,
      height: map.height,
      "data-layer": "hit",
      class: "map-hit-rect",
    }));
    this.layer = {};
    this.slotRenderSignature = null;
    for (const name of ["rack", "region", "preview", "nav", "trail", "plan", "mppi",
                        "candidates", "obstacle", "slam", "slot", "station", "home",
                        "target", "robot"]) {
      const layer = svgElement("g", { "data-layer": name, "data-visible": "true" });
      this.layer[name] = layer;
      this.svg.append(layer);
    }
    this.fitStage();
    // Start with the entire map visible; following is an explicit user action.
    this.view.z = 1;
    this.stage.querySelector(".map-empty")?.setAttribute("hidden", "");
    this.renderRacks();
    this.renderHome();
    this.renderRegion();
    this.applyLayers();
    this.applyView();
    this.clearFx();
    this.refresh();
  }

  drawOccupancy(occupancy) {
    const { map } = this.context;
    const ctx = this.canvas.getContext("2d");
    ctx.setTransform(6, 0, 0, 6, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.clearRect(0, 0, map.width, map.height);
    for (let y = 0; y < map.height; y += 1) {
      for (let x = 0; x < map.width; x += 1) {
        const cost = Number(occupancy[y * map.width + x] ?? -1);
        if (cost < 0) {
          ctx.fillStyle = "#c3cdd6";
        } else if (cost >= 65) {
          ctx.fillStyle = "#35495b";
        } else if (cost > 0) {
          const t = cost / 65;
          const r = Math.round(150 - 90 * t);
          const g = Math.round(166 - 92 * t);
          const b = Math.round(180 - 89 * t);
          ctx.fillStyle = `rgb(${r},${g},${b})`;
        } else {
          ctx.fillStyle = "#f6f9fb";
        }
        ctx.fillRect(x, y, 1, 1);
      }
    }
    ctx.strokeStyle = "rgba(80,105,125,0.14)";
    ctx.lineWidth = 1 / 6;
    const step = 1000 / map.resolutionMm;
    for (let x = 0; x <= map.width; x += step) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, map.height);
      ctx.stroke();
    }
    for (let y = 0; y <= map.height; y += step) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(map.width, y);
      ctx.stroke();
    }
  }

  // Re-draw the base grid from a fresh OccupancyGrid (static map_server or an
  // online SLAM update).  The caller labels the mode; nothing here claims SLAM.
  drawGridCells(cells, width, height) {
    if (!this.context) return;
    const { map } = this.context;
    if (width !== map.width || height !== map.height) return;
    const ctx = this.canvas.getContext("2d");
    ctx.setTransform(6, 0, 0, 6, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.clearRect(0, 0, width, height);
    for (let y = 0; y < height; y += 1) {
      for (let x = 0; x < width; x += 1) {
        const value = cells[y * width + x];
        const cost = value > 127 ? value - 256 : value;      // uint8 -> int8
        if (cost < 0) ctx.fillStyle = "#c3cdd6";
        else if (cost >= 65) ctx.fillStyle = "#35495b";
        else if (cost > 0) {
          const t = cost / 65;
          ctx.fillStyle = `rgb(${Math.round(150 - 90 * t)},${Math.round(166 - 92 * t)},${Math.round(180 - 89 * t)})`;
        } else ctx.fillStyle = "#f6f9fb";
        ctx.fillRect(x, y, 1, 1);
      }
    }
    ctx.strokeStyle = "rgba(80,105,125,0.14)";
    ctx.lineWidth = 1 / 6;
    const step = 1000 / map.resolutionMm;
    for (let x = 0; x <= width; x += step) {
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, height); ctx.stroke();
    }
    for (let y = 0; y <= height; y += step) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(width, y); ctx.stroke();
    }
  }

  clearFx() {
    for (const target of [this.scanCanvas, this.costCanvas]) {
      if (!target) continue;
      target.getContext("2d").clearRect(0, 0, target.width, target.height);
    }
  }

  // ---------------------------------------------------------------- view ---
  applyView() {
    if (!this.viewport) return;
    this.constrainView();
    this.svg.dataset.slotLabels = String(this.view.z >= 1.30);
    this.viewport.style.transform =
      `translate(${this.view.tx.toFixed(2)}px, ${this.view.ty.toFixed(2)}px) scale(${this.view.z.toFixed(3)})`;
    if (this.handlers.onViewChange) {
      const z = this.view.z;
      this.handlers.onViewChange({ z, follow: this.view.follow });
    }
  }

  resetView() {
    this.view = { z: 1, tx: 0, ty: 0, follow: false };
    this.applyView();
  }

  setFollow(follow) {
    this.view.follow = Boolean(follow);
    if (this.view.follow) {
      this.view.z = Math.max(this.view.z, this._coverZ);
      this.updateFollow(true);
    }
    this.applyView();
  }

  zoomBy(factor) {
    if (!this.context) return;
    const rect = this.frameRect();
    const mx = rect.width / 2;
    const my = rect.height / 2;
    const oldZ = this.view.z;
    const z = Math.min(10, Math.max(0.6, oldZ * factor));
    this.view.tx = mx - (z / oldZ) * (mx - this.view.tx);
    this.view.ty = my - (z / oldZ) * (my - this.view.ty);
    this.view.z = z;
    this.view.follow = false;
    this.applyView();
  }

  centerOnWorld(point, zoom = null) {
    if (!this.context) return;
    const rect = this.frameRect();
    if (!rect.width || !rect.height) return;
    const { map } = this.context;
    const mapped = this.worldToMap(point);
    const scale = rect.width / map.width;
    const z = zoom || Math.max(this.view.z, 1.6);
    this.view.z = z;
    this.view.tx = rect.width / 2 - z * mapped.x * scale;
    this.view.ty = rect.height / 2 - z * mapped.y * scale;
    this.view.follow = false;
    this.applyView();
  }

  updateFollow(force = false) {
    if (!this.view.follow || !this.context) return;
    const pose = this.robotPose();
    if (!pose) return;
    this.view.z = Math.max(this.view.z, this._coverZ);
    const rect = this.frameRect();
    if (!rect.width || !rect.height) return;
    const { map } = this.context;
    const mapped = this.worldToMap(pose);
    const scale = rect.width / map.width;
    this.view.tx = rect.width / 2 - this.view.z * mapped.x * scale;
    this.view.ty = rect.height / 2 - this.view.z * mapped.y * scale;
    if (force) this.applyView();
  }

  clickBlocked() {
    return performance.now() - this._panEndAt < 320;
  }

  worldToMap(point) {
    const { map } = this.context;
    return {
      x: (point.x_mm - map.originXmm) / map.resolutionMm,
      y: map.height - (point.y_mm - map.originYmm) / map.resolutionMm,
    };
  }

  mapToWorld(point) {
    const { map } = this.context;
    return {
      x_mm: Math.round(map.originXmm + point.x * map.resolutionMm),
      y_mm: Math.round(map.originYmm + (map.height - point.y) * map.resolutionMm),
    };
  }

  eventToWorld(event) {
    if (!this.context) return null;
    const rect = this.svg.getBoundingClientRect();
    if (!rect.width || !rect.height) return null;
    const xFraction = (event.clientX - rect.left) / rect.width;
    const yFraction = (event.clientY - rect.top) / rect.height;
    if (xFraction < 0 || xFraction > 1 || yFraction < 0 || yFraction > 1) return null;
    const { map } = this.context;
    return {
      x_mm: Math.round(map.originXmm + xFraction * map.width * map.resolutionMm),
      y_mm: Math.round(map.originYmm + (1 - yFraction) * map.height * map.resolutionMm),
    };
  }

  setRegion(points, { drawing } = {}) {
    this.region = points.map((point) => ({ x_mm: Math.round(point.x_mm), y_mm: Math.round(point.y_mm) }));
    if (drawing !== undefined) this.setDrawing(drawing);
    this.renderRegion();
  }

  getRegion() {
    return this.region.map((point) => ({ ...point }));
  }

  setDrawing(drawing) {
    this.drawMode = Boolean(drawing);
    this.stage?.classList.toggle("is-drawing", this.drawMode);
    this.svg.setAttribute("aria-label", this.drawMode
      ? "巡检区域绘制中：在地图上点击添加顶点，拖动白色顶点可调整"
      : "仓库地图：滚轮缩放，拖动平移，点击观察站聚焦");
    this.renderRegion();
  }

  setPanEnabled(enabled) {
    this.panEnabled = Boolean(enabled);
  }

  setSelection({ stationId = null, slotId = null } = {}) {
    this.selectedStation = stationId;
    this.selectedSlot = slotId;
    this.refresh();
  }

  refresh({ preview = this.preview, status = this.status, slots = this.slots,
            nav = this.nav } = {}) {
    if (!this.context) return;
    this.preview = preview;
    this.status = status;
    this.slots = slots;
    this.nav = nav;
    this.renderPaths();
    this.renderNav();
    this.renderTrail();
    this.renderSlots();
    this.renderStations();
    this.renderRobot();
    this.updateFollow();
    this.applyView();
  }

  // --------------------------------------------------------------- layers ---
  setLayers(layers) {
    this.layers = { ...this.layers, ...layers };
    this.applyLayers();
    this.renderTelemetry();
    this.renderPaths();
  }

  applyLayers() {
    if (!this.layer) return;
    const mapping = {
      preview: this.layers.preview,
      trail: this.layers.trail,
      plan: this.layers.plan,
      mppi: this.layers.mppi,
      candidates: this.layers.candidates,
      obstacle: this.layers.obstacle,
      slam: this.layers.mapUpdates,
    };
    for (const [name, group] of Object.entries(this.layer)) {
      const visible = mapping[name];
      if (visible !== undefined) group.setAttribute("display", visible ? "" : "none");
    }
    this.renderScan();
    this.renderCostmaps();
  }

  setTelemetry(telemetry) {
    this.telemetry = telemetry || {};
    this.renderTelemetry();
  }

  // Drop every telemetry frame when the run changes; the base map and the C5
  // mission preview stay, so the page never mixes two runs on one canvas.
  clearTelemetry() {
    this._obstacleSignature = null;
    this.telemetry = {};
    this.slamChanged = null;
    this.slamCount = 0;
    this.mapVersion = null;
    this._costCache = { local: null, global: null };
    for (const name of ["plan", "mppi", "candidates", "obstacle", "slam", "target"]) {
      this.layer?.[name]?.replaceChildren();
    }
    this.clearFx();
    this.renderRobot();
  }

  // One layer changed: repaint only what it owns (scan is 5 Hz, plan 4 Hz).
  updateLayer(name, entry) {
    if (!this.context) return;
    this.telemetry[name] = entry;
    switch (name) {
      case "scan": this.renderScan(); break;
      case "plan":
        this.renderPlan();
        this.renderTarget();
        this.renderRobot();
        this.updateFollow();
        this.applyView();
        break;
      case "mppi": this.renderMppi(); this.renderRobot(); break;
      case "candidates": this.renderCandidates(); break;
      case "costmapLocal":
      case "costmapGlobal": this.renderCostmaps(); break;
      case "map": this.setMapUpdate(entry); break;
      case "obstacle": this.renderObstacle(); break;
      case "latest":
        this.renderRobot();
        this.renderTarget();
        this.updateFollow();
        this.applyView();
        break;
      default: break;
    }
  }

  renderTelemetry() {
    if (!this.context) return;
    this.renderScan();
    this.renderCostmaps();
    this.renderPlan();
    this.renderMppi();
    this.renderCandidates();
    this.renderObstacle();
    this.renderMapSlam();
    this.renderTarget();
    this.renderRobot();
  }

  layerEntry(name) {
    return this.telemetry[name] || null;
  }

  staleOf(entry) {
    return !entry || entry.state === "STALE" || entry.state === "DISCONNECTED";
  }

  robotPose() {
    const latest = this.layerEntry("latest");
    if (latest?.data?.pose) return latest.data.pose;
    return this.status?.robot?.pose || null;
  }

  // --------------------------------------------------------------- scan ----
  renderScan() {
    const canvas = this.scanCanvas;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const entry = this.layerEntry("scan");
    if (!this.layers.scan || !entry?.data) return;
    const data = entry.data;
    if (!data.points?.length) return;
    const { map } = this.context;
    const scale = canvas.width / map.width;      // native px per grid cell
    ctx.globalAlpha = this.staleOf(entry) ? 0.32 : 1.0;
    const origin = data.origin_mm ? this.worldToMap({ x_mm: data.origin_mm[0], y_mm: data.origin_mm[1] }) : null;
    // Sparse range rays make the sensor origin and beam directions legible
    // without turning the map into a solid red fan.
    if (origin) {
      ctx.strokeStyle = "rgba(224,82,74,0.13)";
      ctx.lineWidth = 1;
      for (let index = 0; index < data.points.length; index += 8) {
        const point = this.worldToMap({ x_mm: data.points[index][0], y_mm: data.points[index][1] });
        ctx.beginPath();
        ctx.moveTo(origin.x * scale, origin.y * scale);
        ctx.lineTo(point.x * scale, point.y * scale);
        ctx.stroke();
      }
    }
    ctx.fillStyle = "#e0524a";
    const size = Math.max(2, Math.round(scale * 0.7));
    for (const point of data.points) {
      const mapped = this.worldToMap({ x_mm: point[0], y_mm: point[1] });
      ctx.fillRect(mapped.x * scale - size / 2, mapped.y * scale - size / 2, size, size);
    }
    if (origin) {
      ctx.fillStyle = "#8f1d18";
      ctx.beginPath();
      ctx.arc(origin.x * scale, origin.y * scale, size * 0.9, 0, Math.PI * 2);
      ctx.fill();
    }
    if (this.staleOf(entry)) {
      ctx.globalAlpha = 0.9;
      ctx.fillStyle = "#a11b1b";
      ctx.font = `${Math.round(scale * 2.2)}px ui-monospace, monospace`;
      ctx.fillText("LaserScan STALE / DISCONNECTED", scale * 2, canvas.height - scale * 2);
    }
    ctx.globalAlpha = 1;
  }

  // ------------------------------------------------------------ costmaps ---
  costBytes(entry, key) {
    if (!entry?.data?.cells_b64) return null;
    const cache = this._costCache[key];
    if (cache && cache.hash === entry.data.hash && cache.bytes) return cache;
    const bytes = b64ToBytes(entry.data.cells_b64);
    this._costCache[key] = { hash: entry.data.hash, bytes, width: entry.data.width,
                             height: entry.data.height };
    return this._costCache[key];
  }

  renderCostmaps() {
    const canvas = this.costCanvas;
    if (!canvas || !this.context) return;
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const draws = [];
    if (this.layers.costmapGlobal) draws.push(["global", this.layerEntry("costmapGlobal")]);
    if (this.layers.costmapLocal) draws.push(["local", this.layerEntry("costmapLocal")]);
    if (!draws.length) return;
    const { map } = this.context;
    const scale = canvas.width / map.width;
    for (const [key, entry] of draws) {
      const cache = this.costBytes(entry, key);
      if (!cache) continue;
      const data = entry.data;
      if (data.frame_transformed === false) continue;
      const resCells = data.resolution_m / (map.resolutionMm / 1000);
      const [ox, oy, originYaw = 0] = data.origin;
      // A costmap grid lives in data.frame_id. Its cells must be rotated by
      // both origin_yaw and the frame pose in map (frame_pose was resolved by
      // the bridge at the costmap update stamp, never from the live robot).
      const pose = data.frame_pose || { x_mm: 0, y_mm: 0, yaw_urad: 0 };
      const frameYaw = (pose.yaw_urad || 0) / 1e6;
      const fx = (pose.x_mm || 0) / 1000;
      const fy = (pose.y_mm || 0) / 1000;
      const cOrigin = Math.cos(originYaw);
      const sOrigin = Math.sin(originYaw);
      const cFrame = Math.cos(frameYaw);
      const sFrame = Math.sin(frameYaw);
      ctx.globalAlpha = this.staleOf(entry) ? 0.28 : 0.85;
      for (let row = 0; row < data.height; row += 1) {
        for (let col = 0; col < data.width; col += 1) {
          const value = cache.bytes[row * data.width + col];
          if (value === 0 || value === 255) continue;
          const dx = (col + 0.5) * data.resolution_m;
          const dy = (row + 0.5) * data.resolution_m;
          const lx = ox + cOrigin * dx - sOrigin * dy;
          const ly = oy + sOrigin * dx + cOrigin * dy;
          const wx = fx + cFrame * lx - sFrame * ly;
          const wy = fy + sFrame * lx + cFrame * ly;
          const mapped = this.worldToMap({ x_mm: wx * 1000, y_mm: wy * 1000 });
          if (value >= 253) {
            ctx.fillStyle = "rgba(180,35,24,0.62)";
          } else {
            const alpha = Math.min(0.5, 0.10 + (value / 252) * 0.42);
            ctx.fillStyle = key === "global"
              ? `rgba(154,107,214,${alpha.toFixed(3)})`
              : `rgba(240,163,94,${alpha.toFixed(3)})`;
          }
          const px = mapped.x * scale - (resCells * scale) / 2;
          const py = mapped.y * scale - (resCells * scale) / 2;
          ctx.fillRect(px, py, Math.max(1, resCells * scale), Math.max(1, resCells * scale));
        }
      }
    }
    ctx.globalAlpha = 1;
  }

  // ---------------------------------------------------------------- plan ---
  renderPlan() {
    const layer = this.layer.plan;
    layer.replaceChildren();
    const entry = this.layerEntry("plan");
    if (!this.layers.plan || !entry?.data) return;
    const data = entry.data;
    if (!data.points || data.points.length < 2) return;
    const points = data.points.map((row) => this.worldToMap({ x_mm: row[0], y_mm: row[1] }));
    const d = points.map((point, index) => `${index === 0 ? "M" : "L"}${point.x.toFixed(2)} ${point.y.toFixed(2)}`).join(" ");
    const path = svgElement("path", { d, class: `exec-plan${this.staleOf(entry) ? " is-stale" : ""}` });
    path.append(svgElement("title", {}, `NavFn 实际全局路径 · ${(data.length_m || 0).toFixed(2)} m · ${data.points_n} 点 · sequence ${data.sequence}`));
    layer.append(path);
    const start = points[0];
    const goal = points[points.length - 1];
    layer.append(svgElement("circle", { cx: start.x, cy: start.y, r: 2.4, class: "plan-start" }));
    layer.append(svgElement("rect", { x: goal.x - 3.0, y: goal.y - 3.0, width: 6.0, height: 6.0, class: "plan-goal" }));
    layer.append(svgElement("text", { x: goal.x + 4.0, y: goal.y + 0.8, class: "plan-goal-label" }, "NavFn 目标"));
    if (points.length > 6) {
      const mid = points[Math.floor(points.length / 2)];
      layer.append(svgElement("text", { x: mid.x + 2.0, y: mid.y - 1.6, class: "plan-length-label" },
        `全局 ${Number(data.length_m || 0).toFixed(2)} m`));
    }
    if (this.staleOf(entry)) {
      layer.append(svgElement("text", { x: 2, y: 8, class: "telemetry-stale-note" },
        `全局路径 ${entry.state} · 已停止更新`));
    }
  }

  // ---------------------------------------------------------------- mppi ---
  renderMppi() {
    const layer = this.layer.mppi;
    layer.replaceChildren();
    const entry = this.layerEntry("mppi");
    if (!this.layers.mppi || !entry?.data?.points || entry.data.points.length < 2) return;
    const points = entry.data.points.map((row) => this.worldToMap({ x_mm: row[0], y_mm: row[1] }));
    const d = points.map((point, index) => `${index === 0 ? "M" : "L"}${point.x.toFixed(2)} ${point.y.toFixed(2)}`).join(" ");
    const path = svgElement("path", { d, class: `mppi-trail${this.staleOf(entry) ? " is-stale" : ""}` });
    path.append(svgElement("title", {}, `MPPI 最优局部轨迹 · ${entry.data.points_n} 点 · frame ${entry.data.frame_original || "?"}`));
    layer.append(path);
    const head = points[points.length - 1];
    layer.append(svgElement("text", { x: head.x + 1.8, y: head.y - 1.6, class: "mppi-label" }, "MPPI"));
  }

  renderCandidates() {
    const layer = this.layer.candidates;
    layer.replaceChildren();
    const entry = this.layerEntry("candidates");
    if (!this.layers.candidates || !entry?.data?.points?.length) return;
    for (const point of entry.data.points) {
      const mapped = this.worldToMap({ x_mm: point[0], y_mm: point[1] });
      layer.append(svgElement("circle", { cx: mapped.x, cy: mapped.y, r: 0.65, class: "candidate-dot" }));
    }
  }

  setObstacleReceipt(data, source) {
    // Read the selected status source; an archive or unknown receipt never draws an entity.
    this.obstacleReceipt = data?.source === source && ["MOCK", "LIVE"].includes(source) ? data : null;
    this.renderObstacle();
  }

  setObstaclePreview(preview) {
    this.obstaclePreview = preview;
    this.renderObstacle();
  }

  // ------------------------------------------------------------- obstacle ---
  renderObstacle() {
    const layer = this.layer?.obstacle;
    if (!layer || !this.context) return;
    const preview = this.obstaclePreview;
    const data = this.obstacleReceipt;
    const signature = JSON.stringify([preview, this.layers.obstacle, data]);
    if (this._obstacleLayer === layer && this._obstacleSignature === signature) return;
    this._obstacleLayer = layer;
    this._obstacleSignature = signature;
    layer.replaceChildren();
    if (preview) {
      const point = this.worldToMap({x_mm: preview.pose_map[0] * 1000, y_mm: preview.pose_map[1] * 1000});
      const size = preview.size_m * 1000 / this.context.map.resolutionMm;
      layer.append(svgElement("rect", {x: point.x - size / 2, y: point.y - size / 2,
        width: size, height: size, class: "obstacle-preview-mark", "data-valid": preview.valid,
        "data-obstacle-drag": "true", "data-dragging": Boolean(preview.dragging)}));
    }
    if (!this.layers.obstacle) return;
    for (const item of data?.instances || (data?.active ? [data] : [])) {
    if (!item.entity || !item.pose_map) continue;
    const point = this.worldToMap({ x_mm: item.pose_map[0] * 1000, y_mm: item.pose_map[1] * 1000 });
    const { map } = this.context;
    const halfCells = 150 / map.resolutionMm;       // 0.30 m cube footprint
    const group = svgElement("g", { "data-layer-role": "dynamic-obstacle",
      "data-obstacle-entity": item.entity, "data-source": data.source });
    group.append(svgElement("circle", { cx: point.x, cy: point.y, r: halfCells * 1.9, class: "obstacle-halo" }));
    group.append(svgElement("rect", {
      x: point.x - halfCells, y: point.y - halfCells,
      width: halfCells * 2, height: halfCells * 2, class: "obstacle-body",
    }));
    group.append(svgElement("text", { x: point.x + halfCells + 1.2, y: point.y - halfCells, class: "obstacle-label" },
      data.source === "MOCK" ? "MOCK 障碍" : data.verified === false ? "动态障碍 · 待核验" : "动态障碍"));
    group.append(svgElement("title", {}, `${data.source === "MOCK" ? "样例" : "当前运行"} · map (${item.pose_map.join(", ")}) m`));
    layer.append(group);
    }
  }

  // ---------------------------------------------------------------- slam ---
  setMapUpdate(entry) {
    const data = entry?.data;
    if (!data?.version) return;
    if (data.version !== this.mapVersion) {
      this.mapVersion = data.version;
      if (data.cells_b64) {
        try {
          this.mapCells = b64ToBytes(data.cells_b64);
          this.drawGridCells(this.mapCells, data.width, data.height);
        } catch {
          this.mapCells = null;
        }
      }
      this.slamChanged = data.changed_bbox_xywh || null;
      this.slamCount = Number(data.changed_count || 0);
    }
    this.mapMode = data.mode || this.mapMode;
    this.mapPublisher = data.publishers || this.mapPublisher;
    this.renderMapSlam();
  }

  renderMapSlam() {
    const layer = this.layer.slam;
    layer.replaceChildren();
    if (!this.layers.mapUpdates || !this.slamChanged || this.slamCount <= 0) return;
    const [bx, by, bw, bh] = this.slamChanged;
    const { map } = this.context;
    const ySvg = map.height - (by + bh);
    layer.append(svgElement("rect", {
      x: bx, y: ySvg, width: bw, height: bh, class: "slam-update",
    }));
    layer.append(svgElement("text", { x: bx + 0.6, y: Math.max(2.4, ySvg - 0.8), class: "slam-label" },
      `SLAM 更新 +${this.slamCount} cells`));
  }

  renderTarget() {
    const layer = this.layer.target;
    layer.replaceChildren();
    const latest = this.layerEntry("latest")?.data;
    const goal = latest?.global_plan?.goal_mm;
    if (!goal) return;
    const point = this.worldToMap({ x_mm: goal[0], y_mm: goal[1] });
    layer.append(svgElement("circle", { cx: point.x, cy: point.y, r: 5.0, class: "target-cross" }));
    layer.append(svgElement("line", { x1: point.x - 6.5, y1: point.y, x2: point.x + 6.5, y2: point.y, class: "target-cross" }));
    layer.append(svgElement("line", { x1: point.x, y1: point.y - 6.5, x2: point.x, y2: point.y + 6.5, class: "target-cross" }));
    layer.append(svgElement("text", { x: point.x + 3.2, y: point.y - 3.2, class: "target-label" }, "导航目标"));
  }

  // --------------------------------------------------------------- static --
  renderRacks() {
    const layer = this.layer.rack;
    layer.replaceChildren();
    for (const rack of this.context.racks) {
      const footprint = rack.footprint;
      if (!footprint) continue;
      const topLeft = this.worldToMap({ x_mm: footprint.x_min_mm, y_mm: footprint.y_max_mm });
      const bottomRight = this.worldToMap({ x_mm: footprint.x_max_mm, y_mm: footprint.y_min_mm });
      const rect = svgElement("rect", {
        x: topLeft.x,
        y: topLeft.y,
        width: Math.max(0.5, bottomRight.x - topLeft.x),
        height: Math.max(0.5, bottomRight.y - topLeft.y),
        rx: 0.8,
        class: "rack-outline",
        "data-area": rack.category_w268?.rack_id || DISPLAY_RACK[rack.rack_id] || rack.label,
      });
      rect.append(svgElement("title", {}, `${rack.label} 货架`));
      layer.append(rect);
      layer.append(svgElement("text", {
        x: (topLeft.x + bottomRight.x) / 2,
        y: topLeft.y - 1.2,
        class: "rack-label",
        "text-anchor": "middle",
      }, rack.label));
    }
  }

  renderHome() {
    const layer = this.layer.home;
    layer.replaceChildren();
    const point = this.worldToMap(this.context.home);
    const group = svgElement("g", { class: "home-marker", transform: `translate(${point.x} ${point.y})` });
    group.append(svgElement("circle", { r: 4.2, class: "home-halo" }));
    group.append(svgElement("circle", { r: 2.5, class: "home-disc" }));
    group.append(svgElement("text", { x: 4.8, y: 1.1, class: "home-label" }, "HOME"));
    group.append(svgElement("title", {}, "HOME / START：巡检起点与返回点"));
    layer.append(group);
  }

  renderRegion() {
    if (!this.context) return;
    const layer = this.layer.region;
    layer.replaceChildren();
    if (!this.region.length) return;
    const points = this.region.map((point) => {
      const mapped = this.worldToMap(point);
      return `${mapped.x},${mapped.y}`;
    }).join(" ");
    const polygon = svgElement("polygon", {
      points,
      class: `region-polygon${this.drawMode ? " is-drawing" : ""}`,
    });
    layer.append(polygon);
    this.region.forEach((point, index) => {
      const mapped = this.worldToMap(point);
      const handle = svgElement("circle", {
        cx: mapped.x,
        cy: mapped.y,
        r: 2.1,
        class: "vertex-handle",
        "data-vertex-index": index,
        tabindex: "0",
        role: "button",
        "aria-label": `巡检区域顶点 ${index + 1}，可拖动调整`,
      });
      handle.append(svgElement("title", {}, `顶点 ${index + 1}：拖动调整`));
      layer.append(handle);
    });
  }

  // The C5 mission preview (operator plan.path), deliberately distinct from the
  // green NavFn executed plan: this is what the mission asked for.
  renderPaths() {
    const layer = this.layer.preview;
    layer.replaceChildren();
    const route = this.preview?.route;
    if (!route || !this.layers.preview) return;
    const progress = new Map((this.status?.stations ?? []).map((station) => [station.id, station]));
    const archived = Boolean(this.status?.evidence);
    for (const leg of route.legs) {
      if (leg.points.length < 2) continue;
      const d = leg.points.map((point, index) => {
        const mapped = this.worldToMap(point);
        return `${index === 0 ? "M" : "L"}${mapped.x.toFixed(2)} ${mapped.y.toFixed(2)}`;
      }).join(" ");
      const destination = progress.get(leg.to);
      const done = !route.recheck && (archived || destination?.state === "DONE" ||
        (leg.role === "HOME" && ["COMPLETED", "ARCHIVED"].includes(this.status?.phase)));
      const active = !route.recheck && destination?.state === "NAVIGATING";
      const path = svgElement("path", {
        d,
        class: `route-leg role-${leg.role.toLowerCase()}${done ? " is-done" : ""}${active ? " is-active" : ""}`,
        "data-leg-index": leg.index,
        "data-from": leg.from,
        "data-to": leg.to,
        "aria-label": `第 ${leg.index} 段路径，${leg.from} 至 ${leg.to}`,
      });
      path.append(svgElement("title", {}, `第 ${leg.index} 段 · ${(leg.lengthMm / 1000).toFixed(2)} m · 任务预览折线（非实际执行路径）`));
      layer.append(path);
      const middle = leg.points[Math.floor(leg.points.length / 2)];
      const mapped = this.worldToMap(middle);
      const badge = svgElement("g", {
        class: "leg-badge",
        transform: `translate(${mapped.x} ${mapped.y})`,
        "aria-hidden": "true",
      });
      badge.append(svgElement("circle", { r: 1.8 }));
      badge.append(svgElement("text", { y: 0.65, "text-anchor": "middle" }, String(leg.index)));
      layer.append(badge);
    }
  }

  // Manual map-point navigation (W2.67-16): the operator service returns a
  // real nav_msgs/Path from Nav2 ComputePathToPose.  This layer is drawn from
  // that path only, never from a browser-side planner or straight line.
  renderNav() {
    const layer = this.layer?.nav;
    if (!layer || !this.context) return;
    layer.replaceChildren();
    const nav = this.nav;
    if (!nav) return;
    const plan = nav.plan;
    if (plan?.path?.length >= 2) {
      const d = plan.path.map((point, index) => {
        const mapped = this.worldToMap({ x_mm: point[0] * 1000, y_mm: point[1] * 1000 });
        return `${index === 0 ? "M" : "L"}${mapped.x.toFixed(2)} ${mapped.y.toFixed(2)}`;
      }).join(" ");
      const executing = ["NAVIGATING", "CANCELING"].includes(nav.phase);
      const path = svgElement("path", {
        d, class: `nav-plan${executing ? " is-executing" : ""}`,
        "aria-label": plan.planner === "nav2_compute_path_to_pose"
          ? "地图导航目标路线（Nav2 ComputePathToPose）"
          : `地图导航目标路线（${plan.planner || "规划器未知"}）`,
      });
      path.append(svgElement("title", {},
        `${plan.planner === "nav2_compute_path_to_pose"
          ? "Nav2 ComputePathToPose" : (plan.planner || "规划器未知")} 规划路径`
        + ` · ${Number(plan.length_m ?? 0).toFixed(2)} m`
        + ` · plan ${String(plan.plan_id || "").slice(0, 8)}`));
      layer.append(path);
      const start = plan.start_pose;
      if (start && Number.isFinite(start.x) && Number.isFinite(start.y)) {
        const mapped = this.worldToMap({ x_mm: start.x * 1000, y_mm: start.y * 1000 });
        layer.append(svgElement("circle", { cx: mapped.x, cy: mapped.y, r: 1.5,
          class: "nav-start", "aria-hidden": "true" }));
      }
    }
    const target = plan?.goal_pose
      ? { x_mm: plan.goal_pose.x * 1000, y_mm: plan.goal_pose.y * 1000 }
      : nav.target;
    if (target && Number.isFinite(target.x_mm) && Number.isFinite(target.y_mm)) {
      const mapped = this.worldToMap(target);
      const group = svgElement("g", { class: "nav-goal", transform: `translate(${mapped.x} ${mapped.y})` });
      group.append(svgElement("circle", { r: 3.0, class: "nav-goal-ring" }));
      group.append(svgElement("circle", { r: 1.0, class: "nav-goal-dot" }));
      group.append(svgElement("text", { y: -4.0, "text-anchor": "middle",
        class: "nav-goal-label" }, "导航目标"));
      layer.append(group);
    }
    if (nav.pending && Number.isFinite(nav.pending.x_mm)) {
      const mapped = this.worldToMap(nav.pending);
      const pending = svgElement("g", { class: "nav-pending",
        transform: `translate(${mapped.x} ${mapped.y})` });
      pending.append(svgElement("path", { d: "M-3 0 H3 M0 -3 V3", class: "nav-pending-cross" }));
      pending.append(svgElement("text", { y: -4.2, "text-anchor": "middle",
        class: "nav-pending-label" }, "待替换目标"));
      layer.append(pending);
    }
  }

  // 实际轨迹: accumulated by app.js from the telemetry pose (TF map->base).
  renderTrail() {
    const layer = this.layer.trail;
    layer.replaceChildren();
    if (!this.layers.trail) return;
    const path = this.status?.trail;
    if (!Array.isArray(path) || path.length < 2) return;
    const d = path.map((point, index) => {
      const mapped = this.worldToMap({ x_mm: point[0], y_mm: point[1] });
      return `${index === 0 ? "M" : "L"}${mapped.x.toFixed(2)} ${mapped.y.toFixed(2)}`;
    }).join(" ");
    const line = svgElement("path", { d, class: "actual-trail", "aria-hidden": "true" });
    line.append(svgElement("title", {}, `实际轨迹：${path.length} 个遥测位姿采样点（非规划路径）`));
    layer.append(line);
  }

  renderSlots() {
    const layer = this.layer.slot;
    const map = this.context.map;
    const signature = JSON.stringify([map.originXmm, map.originYmm, map.resolutionMm, map.width,
      map.height, this.slots, this.selectedSlot]);
    if (signature === this.slotRenderSignature) return;
    this.slotRenderSignature = signature;
    layer.replaceChildren();
    for (const slot of this.slots) {
      const world = { x_mm: slot.pose.x_mm, y_mm: slot.pose.y_mm + slot.displayOffsetYmm };
      const point = this.worldToMap(world);
      const checked = Boolean(slot.checked);
      const status = slot.observationStatus;
      const label = { OCCUPIED: "有货", EMPTY: "空置", UNOBSERVED: "未观察",
        FAILED: "观察失败", PENDING: "待确认", ANOMALY: "已确认异常", REVIEW_REQUIRED: "待复核", UNAVAILABLE: "观测数据不可用" }[status];
      const stateClass = status ? "observed-marker" : checked
        ? { OCCUPIED: "is-occupied", EMPTY: "is-empty", UNKNOWN: "is-unknown" }[slot.state] ?? "is-unknown"
        : "is-unchecked";
      const classes = [
        "slot-marker",
        stateClass,
        slot.observing ? "is-observing" : "",
        slot.anomalyTypes?.length ? "is-anomaly" : "",
        this.selectedSlot === slot.slotId ? "is-selected" : "",
      ].filter(Boolean).join(" ");
      const detail = [`货位 ${displaySlot(slot.slotId)}`, label || "未判定", slot.observing ? "正在观察" : slot.stationPhase === "NAV_RETRY" ? "正在重试导航" : slot.stationPhase === "NAVIGATING" ? "正在前往观察站" : "", slot.skuName].filter(Boolean).join(" · ");
      const group = svgElement("g", {
        class: classes,
        transform: `translate(${point.x} ${point.y})`,
        "data-slot-id": slot.slotId,
        "data-state": slot.state,
        "data-checked": String(checked),
        "data-observation-status": status || "UNAVAILABLE",
        tabindex: "0",
        role: "button",
        "aria-label": detail,
        "data-tooltip": detail,
      });
      group.append(svgElement("rect", { x: -1.8, y: -1.35, width: 3.6, height: 2.7, rx: 0.55 }));
      const color = slot.record?.color;
      if (color?.state === "KNOWN" && /^[a-z]+$/.test(color.name)) {
        // A short colour bar: goods appearance, never the slot status.
        group.append(svgElement("rect", {
          x: -1.15, y: .52, width: 2.3, height: .62, rx: .14,
          class: "slot-payload-swatch", "data-color": color.name,
        }));
      }
      group.append(svgElement("text", { y: -2.1, "text-anchor": "middle", class: "slot-full-id" }, displaySlot(slot.slotId)));
      // data-tooltip already shows the map's hint; a title would add a native duplicate.
      layer.append(group);
    }
  }

  renderStations() {
    const layer = this.layer.station;
    layer.replaceChildren();
    const progress = new Map((this.status?.stations ?? []).map((station) => [station.id, station]));
    for (const station of this.context.stations) {
      const point = this.worldToMap(station.pose);
      const stationProgress = progress.get(station.id);
      const classes = [
        "station-marker",
        stationProgress?.state === "DONE" ? "is-done" : "",
        stationProgress?.state === "FAILED" ? "is-failed" : "",
        stationProgress?.state === "NAVIGATING" ? "is-navigating" : "",
        stationProgress?.state === "OBSERVING" ? "is-observing" : "",
        stationProgress?.state === "PAUSED" ? "is-paused" : "",
        stationProgress?.state === "STOPPED" ? "is-stopped" : "",
        this.status?.currentStation?.id === station.id ? "is-current" : "",
        this.selectedStation === station.id ? "is-selected" : "",
      ].filter(Boolean).join(" ");
      const group = svgElement("g", {
        class: classes,
        transform: `translate(${point.x} ${point.y})`,
        "data-station-id": station.id,
        tabindex: "0",
        role: "button",
        "aria-label": `观察站 ${station.label}，${station.name}`,
        "data-tooltip": `${station.label} · ${station.name} · ${station.slotIds.length} 个货位`,
      });
      group.append(svgElement("circle", { r: 5.4, class: "station-halo" }));
      group.append(svgElement("circle", { r: 3.4, class: "station-disc" }));
      group.append(svgElement("text", { y: 1.25, "text-anchor": "middle", class: "station-letter" }, station.label));
      group.append(svgElement("text", { x: 5.2, y: 1.0, class: "station-name" },
        stationProgress?.caption ? `${station.name} · ${stationProgress.caption}` : station.name));
      // Like slots, stations have a custom hint and an accessible name already.
      layer.append(group);
    }
  }

  renderRobot() {
    const layer = this.layer.robot;
    layer.replaceChildren();
    const pose = this.robotPose();
    if (!pose) return;
    const point = this.worldToMap(pose);
    const yawRadians = pose.yaw_rad !== undefined ? pose.yaw_rad : pose.yaw_urad / 1e6;
    // ROS yaw is CCW from +X; SVG's arrow starts north and rotates clockwise.
    const degrees = 90 - (yawRadians * 180) / Math.PI;
    const latest = this.layerEntry("latest");
    const stale = latest ? this.staleOf(latest) : false;
    const group = svgElement("g", {
      class: `robot-marker${stale ? " is-stale" : ""}`,
      transform: `translate(${point.x} ${point.y}) rotate(${degrees.toFixed(1)})`,
      "aria-label": "机器人当前位置",
      opacity: stale ? "0.45" : "1",
    });
    group.append(svgElement("circle", { r: 3.4, class: "robot-footprint" }));
    group.append(svgElement("circle", { r: 5.2, class: "robot-halo" }));
    group.append(svgElement("path", { d: "M 0 -3.4 L 2.3 2.4 L 0 1.2 L -2.3 2.4 Z", class: "robot-arrow" }));
    group.append(svgElement("title", {}, `机器人位置 · ${latest?.data?.pose?.source || "operator 状态"} · 数据龄 ${latest?.ageMs ?? "—"} ms`));
    layer.append(group);
    // Commanded vs measured forward velocity vector (odom twist, map heading).
    const twist = latest?.data?.odom_twist;
    if (twist && Math.abs(twist.linear) > 0.02 && !stale) {
      const velocityGroup = svgElement("g", {
        transform: `translate(${point.x} ${point.y}) rotate(${degrees.toFixed(1)})`,
      });
      const length = Math.min(9, Math.abs(twist.linear) * 28) * (twist.linear >= 0 ? 1 : -1);
      velocityGroup.append(svgElement("line", {
        x1: 0, y1: 0, x2: 0, y2: -Math.abs(length),
        class: "robot-velocity", transform: `rotate(${twist.linear >= 0 ? 0 : 180})`,
      }));
      layer.append(velocityGroup);
    }
  }

  showTooltip(target, event) {
    const text = target?.dataset?.tooltip;
    if (!text) {
      this.tooltip.hidden = true;
      return;
    }
    const stageRect = this.stage.getBoundingClientRect();
    this.tooltip.textContent = text;
    this.tooltip.hidden = false;
    const x = (event?.clientX ?? target.getBoundingClientRect().left) - stageRect.left + 14;
    const y = (event?.clientY ?? target.getBoundingClientRect().top) - stageRect.top + 14;
    this.tooltip.style.left = `${Math.max(8, Math.min(stageRect.width - this.tooltip.offsetWidth - 8, x))}px`;
    this.tooltip.style.top = `${Math.max(8, Math.min(stageRect.height - this.tooltip.offsetHeight - 8, y))}px`;
  }

  _bindEvents() {
    this.svg.addEventListener("click", (event) => {
      if (this._suppressClick) {
        this._suppressClick = false;
        return;
      }
      if (this.clickBlocked()) return;
      const entity = event.target.closest("[data-obstacle-entity]")?.dataset.obstacleEntity;
      if (entity) {
        this.handlers.onObstacleEntity?.(entity);
        return;
      }
      const obstaclePoint = this.eventToWorld(event);
      if (obstaclePoint && this.handlers.onObstaclePoint?.(obstaclePoint)) {
        event.stopImmediatePropagation();
        return;
      }
      const station = event.target.closest("[data-station-id]");
      if (station) {
        const meta = (this.context?.stations || []).find((row) => row.id === station.dataset.stationId);
        if (meta?.pose) this.centerOnWorld(meta.pose);
        this.handlers.onStationSelect?.(station.dataset.stationId);
        return;
      }
      const slot = event.target.closest("[data-slot-id]");
      if (slot) {
        this.handlers.onSlotSelect?.(slot.dataset.slotId);
        return;
      }
      if (!obstaclePoint || event.target.closest(".vertex-handle, [data-obstacle-drag]")) return;
      if (!this.drawMode) {
        this.handlers.onMapPoint?.(obstaclePoint);
        return;
      }
      const point = obstaclePoint;
      if (this.region.length >= 32) {
        this.handlers.onRegionLimit?.();
        return;
      }
      this.region = [...this.region, point];
      this.renderRegion();
      this.handlers.onRegionChange?.(this.getRegion(), { final: true, source: "draw" });
    });

    this.svg.addEventListener("contextmenu", (event) => {
      // Only a real map-area right-click becomes a navigation target.  The
      // camera PiP, tools, layer bar and right rail are outside this SVG, and
      // region drawing keeps the browser menu/its own gestures.
      if (!this.context || this.drawMode) return;
      const point = this.eventToWorld(event);
      if (!point) return;
      event.preventDefault();
      this.handlers.onMapContextMenu?.(point, event);
    });

    this.svg.addEventListener("pointerdown", (event) => {
      const handle = event.target.closest(".vertex-handle");
      if (handle) {
        event.preventDefault();
        event.stopPropagation();
        this._dragIndex = Number(handle.dataset.vertexIndex);
        this.svg.setPointerCapture(event.pointerId);
        this.stage.classList.add("is-dragging");
        this.showTooltip(null);
        return;
      }
      if (event.button !== 0 || !this.panEnabled || this.drawMode) return;
      if (this.svg.querySelector('[data-c5-layer="region-selection"].is-drawing')) return;
      if (event.target.closest("[data-station-id], [data-slot-id], [data-c5-vertex]")) return;
      this._pan = { x: event.clientX, y: event.clientY,
                    tx: this.view.tx, ty: this.view.ty, moved: false };
    });

    this.svg.addEventListener("pointermove", (event) => {
      this.handlers.onCursorChange?.(this.eventToWorld(event));
      if (this._pan) {
        const dx = event.clientX - this._pan.x;
        const dy = event.clientY - this._pan.y;
        if (Math.hypot(dx, dy) > 4) this._pan.moved = true;
        if (this._pan.moved) {
          this.view.tx = this._pan.tx + dx;
          this.view.ty = this._pan.ty + dy;
          this.view.follow = false;
          this.applyView();
          event.preventDefault();
        }
        return;
      }
      if (this._dragIndex === null) {
        const target = event.target.closest("[data-tooltip]");
        this.showTooltip(target, event);
        return;
      }
      const point = this.eventToWorld(event);
      if (!point) return;
      this.region[this._dragIndex] = point;
      const mapped = this.worldToMap(point);
      const polygon = this.layer.region.querySelector(".region-polygon");
      if (polygon) {
        polygon.setAttribute("points", this.region.map((item) => {
          const next = this.worldToMap(item);
          return `${next.x},${next.y}`;
        }).join(" "));
      }
      const handle = this.layer.region.querySelector(`[data-vertex-index="${this._dragIndex}"]`);
      if (handle) {
        handle.setAttribute("cx", mapped.x);
        handle.setAttribute("cy", mapped.y);
      }
      this.handlers.onRegionChange?.(this.getRegion(), { final: false, source: "drag" });
    });

    const endDrag = (event) => {
      if (this._pan) {
        if (this._pan.moved) this._panEndAt = performance.now();
        this._pan = null;
      }
      if (this._dragIndex === null) return;
      this._dragIndex = null;
      this._suppressClick = true;
      this.stage.classList.remove("is-dragging");
      try {
        this.svg.releasePointerCapture(event.pointerId);
      } catch {
        // Pointer capture may already have been released.
      }
      this.handlers.onRegionChange?.(this.getRegion(), { final: true, source: "drag" });
    };
    this.svg.addEventListener("pointerup", endDrag);
    this.svg.addEventListener("pointercancel", endDrag);
    this.svg.addEventListener("pointerleave", () => {
      this.handlers.onCursorChange?.(null);
      if (this._dragIndex === null && !this._pan) this.tooltip.hidden = true;
    });
    this.svg.addEventListener("wheel", (event) => {
      if (!this.context) return;
      event.preventDefault();
      const rect = this.frameRect();
      const mx = event.clientX - rect.left;
      const my = event.clientY - rect.top;
      const oldZ = this.view.z;
      const factor = Math.exp(-event.deltaY * 0.0015);
      const z = Math.min(10, Math.max(0.6, oldZ * factor));
      this.view.tx = mx - (z / oldZ) * (mx - this.view.tx);
      this.view.ty = my - (z / oldZ) * (my - this.view.ty);
      this.view.z = z;
      this.view.follow = false;
      this.applyView();
    }, { passive: false });
    this.svg.addEventListener("focusin", (event) => {
      const target = event.target.closest?.("[data-tooltip]");
      if (target) this.showTooltip(target);
    });
    this.svg.addEventListener("focusout", () => {
      this.tooltip.hidden = true;
    });
    this.svg.addEventListener("keydown", (event) => {
      const slot = event.target.closest("[data-slot-id]");
      if (slot && ["Enter", " "].includes(event.key)) {
        event.preventDefault();
        this.handlers.onSlotSelect?.(slot.dataset.slotId);
      }
      if (event.key === "Escape" && this.drawMode) {
        this.setDrawing(false);
        this.handlers.onDrawModeChange?.(false);
      }
    });
  }
}
