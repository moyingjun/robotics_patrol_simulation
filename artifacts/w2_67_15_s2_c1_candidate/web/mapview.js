// Map canvas (occupancy) + SVG overlay (region, slots, stations, route).
// Coordinates are the S2 contract's map frame in integer millimetres.  The
// SVG viewBox uses occupancy-grid coordinates so canvas and overlay align.

const NS = "http://www.w3.org/2000/svg";
const STATE_TEXT = { OCCUPIED: "占用", EMPTY: "空置", UNKNOWN: "未判定" };

function svgElement(name, attrs = {}, text = "") {
  const node = document.createElementNS(NS, name);
  for (const [key, value] of Object.entries(attrs)) {
    if (value !== undefined && value !== null) node.setAttribute(key, String(value));
  }
  if (text) node.textContent = text;
  return node;
}

function shortSlotLabel(slot) {
  const level = String(slot.level ?? "").replace(/^L/i, "");
  const column = String(slot.column ?? "").replace(/^C/i, "");
  return `${level || "?"}${column || "?"}`;
}

export class MapView {
  constructor({ canvas, svg, tooltip, handlers = {} }) {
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
    this._bindEvents();
  }

  setContext(context) {
    this.context = context;
    const { map } = context;
    this.canvas.hidden = false;
    this.canvas.width = map.width * 6;
    this.canvas.height = map.height * 6;
    const ctx = this.canvas.getContext("2d");
    ctx.setTransform(6, 0, 0, 6, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.clearRect(0, 0, map.width, map.height);
    const occupancy = map.occupancy;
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
    // One-metre grid, deliberately faint; it helps read the warehouse scale.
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
    this.svg.setAttribute("viewBox", `0 0 ${map.width} ${map.height}`);
    this.svg.setAttribute("preserveAspectRatio", "none");
    this.svg.replaceChildren();
    const defs = svgElement("defs");
    defs.innerHTML = `
      <marker id="route-arrow" viewBox="0 0 6 6" refX="5" refY="3" markerWidth="4" markerHeight="4" orient="auto-start-reverse">
        <path d="M 0 0 L 6 3 L 0 6 z" fill="#246ca0"></path>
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
    for (const name of ["rack", "region", "path", "slot", "station", "home", "robot"]) {
      const layer = svgElement("g", { "data-layer": name });
      this.layer[name] = layer;
      this.svg.append(layer);
    }
    this.stage = this.canvas.parentElement;
    this.stage.style.aspectRatio = `${map.width} / ${map.height}`;
    this.stage.querySelector(".map-empty")?.setAttribute("hidden", "");
    this.renderRacks();
    this.renderHome();
    this.renderRegion();
    this.refresh();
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
      : "仓库地图：可拖动白色顶点调整巡检区域");
    this.renderRegion();
  }

  setSelection({ stationId = null, slotId = null } = {}) {
    this.selectedStation = stationId;
    this.selectedSlot = slotId;
    this.refresh();
  }

  refresh({ preview = this.preview, status = this.status, slots = this.slots } = {}) {
    if (!this.context) return;
    this.preview = preview;
    this.status = status;
    this.slots = slots;
    this.renderPaths();
    this.renderSlots();
    this.renderStations();
    this.renderRobot();
  }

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

  renderPaths() {
    const layer = this.layer.path;
    layer.replaceChildren();
    const route = this.preview?.route;
    if (!route) return;
    const progress = new Map((this.status?.stations ?? []).map((station) => [station.id, station]));
    const archived = Boolean(this.status?.evidence);
    for (const leg of route.legs) {
      if (leg.points.length < 2) continue;
      const d = leg.points.map((point, index) => {
        const mapped = this.worldToMap(point);
        return `${index === 0 ? "M" : "L"}${mapped.x.toFixed(2)} ${mapped.y.toFixed(2)}`;
      }).join(" ");
      const destination = progress.get(leg.to);
      const done = archived || destination?.state === "DONE" ||
        (leg.role === "HOME" && ["COMPLETED", "ARCHIVED"].includes(this.status?.phase));
      const active = destination && destination.state === "NAVIGATING";
      const path = svgElement("path", {
        d,
        class: `route-leg role-${leg.role.toLowerCase()}${done ? " is-done" : ""}${active ? " is-active" : ""}`,
        "data-leg-index": leg.index,
        "data-from": leg.from,
        "data-to": leg.to,
        "aria-label": `第 ${leg.index} 段路径，${leg.from} 至 ${leg.to}`,
      });
      path.append(svgElement("title", {}, `第 ${leg.index} 段 · ${(leg.lengthMm / 1000).toFixed(2)} m · 规划折线`));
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

  renderSlots() {
    const layer = this.layer.slot;
    layer.replaceChildren();
    for (const slot of this.slots) {
      const world = { x_mm: slot.pose.x_mm, y_mm: slot.pose.y_mm + slot.displayOffsetYmm };
      const point = this.worldToMap(world);
      const checked = Boolean(slot.checked);
      const stateClass = checked
        ? { OCCUPIED: "is-occupied", EMPTY: "is-empty", UNKNOWN: "is-unknown" }[slot.state] ?? "is-unknown"
        : "is-unchecked";
      const classes = [
        "slot-marker",
        stateClass,
        slot.observing ? "is-observing" : "",
        slot.anomalyTypes?.length ? "is-anomaly" : "",
        this.selectedSlot === slot.slotId ? "is-selected" : "",
      ].filter(Boolean).join(" ");
      const group = svgElement("g", {
        class: classes,
        transform: `translate(${point.x} ${point.y})`,
        "data-slot-id": slot.slotId,
        "data-state": slot.state,
        "data-checked": String(checked),
        tabindex: "0",
        role: "button",
        "aria-label": `货位 ${slot.slotId}，${STATE_TEXT[slot.state] ?? "未判定"}，${checked ? "已观察" : "未观察"}`,
        "data-tooltip": `${slot.slotId} · ${slot.skuName} · ${STATE_TEXT[slot.state] ?? "未判定"}${checked ? "" : " · 未观察"}`,
      });
      group.append(svgElement("rect", { x: -1.8, y: -1.35, width: 3.6, height: 2.7, rx: 0.55 }));
      group.append(svgElement("text", { y: 0.55, "text-anchor": "middle" }, shortSlotLabel(slot)));
      group.append(svgElement("title", {}, `${slot.slotId} · ${slot.skuName} · ${STATE_TEXT[slot.state] ?? "未判定"}${checked ? "" : " · 未观察"}`));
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
      group.append(svgElement("text", { x: 5.2, y: 1.0, class: "station-name" }, station.name));
      group.append(svgElement("title", {}, `${station.label} · ${station.name}`));
      layer.append(group);
    }
  }

  renderRobot() {
    const layer = this.layer.robot;
    layer.replaceChildren();
    const pose = this.status?.robot?.pose;
    if (!pose) return;
    const point = this.worldToMap(pose);
    const degrees = (pose.yaw_urad * 180) / Math.PI - 90;
    const group = svgElement("g", {
      class: "robot-marker",
      transform: `translate(${point.x} ${point.y}) rotate(${degrees.toFixed(1)})`,
      "aria-label": "机器人当前位置",
    });
    group.append(svgElement("circle", { r: 5.2, class: "robot-halo" }));
    group.append(svgElement("path", { d: "M 0 -3.4 L 2.3 2.4 L 0 1.2 L -2.3 2.4 Z", class: "robot-arrow" }));
    group.append(svgElement("title", {}, "机器人当前位置（离线位置源）"));
    layer.append(group);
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
    this.tooltip.style.left = `${Math.max(8, Math.min(stageRect.width - 260, x))}px`;
    this.tooltip.style.top = `${Math.max(8, y)}px`;
  }

  _bindEvents() {
    this.svg.addEventListener("click", (event) => {
      if (this._suppressClick) {
        this._suppressClick = false;
        return;
      }
      const station = event.target.closest("[data-station-id]");
      if (station) {
        this.handlers.onStationSelect?.(station.dataset.stationId);
        return;
      }
      const slot = event.target.closest("[data-slot-id]");
      if (slot) {
        this.handlers.onSlotSelect?.(slot.dataset.slotId);
        return;
      }
      if (!this.drawMode) return;
      const point = this.eventToWorld(event);
      if (!point) return;
      if (this.region.length >= 32) {
        this.handlers.onRegionLimit?.();
        return;
      }
      this.region = [...this.region, point];
      this.renderRegion();
      this.handlers.onRegionChange?.(this.getRegion(), { final: true, source: "draw" });
    });

    this.svg.addEventListener("pointerdown", (event) => {
      const handle = event.target.closest(".vertex-handle");
      if (!handle) return;
      event.preventDefault();
      event.stopPropagation();
      this._dragIndex = Number(handle.dataset.vertexIndex);
      this.svg.setPointerCapture(event.pointerId);
      this.stage.classList.add("is-dragging");
      this.showTooltip(null);
    });

    this.svg.addEventListener("pointermove", (event) => {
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
      if (this._dragIndex === null) this.tooltip.hidden = true;
    });
    this.svg.addEventListener("focusin", (event) => {
      const target = event.target.closest?.("[data-tooltip]");
      if (target) this.showTooltip(target);
    });
    this.svg.addEventListener("focusout", () => {
      this.tooltip.hidden = true;
    });
    this.svg.addEventListener("keydown", (event) => {
      if (event.key === "Escape" && this.drawMode) {
        this.setDrawing(false);
        this.handlers.onDrawModeChange?.(false);
      }
    });
  }
}
