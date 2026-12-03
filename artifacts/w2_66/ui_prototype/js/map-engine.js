/* W2.67 UI prototype — occupancy map engine.
 *
 * - Grid decodes the offline copy of the real W2.57 SLAM map (162x122,
 *   0.05 m, origin [-1.436,-3.050,0]) emitted by tools/build_map_data.py.
 * - Goal validation and A* planning run on the OccupancyGrid cells, not on
 *   the rendered PNG.  This mirrors the B-stage contract: a click is only a
 *   candidate until it passes occupancy + clearance + path validation.
 * - The prototype does not publish ROS actions; preview never mutates state.
 */
(function () {
  "use strict";

  const SOURCE = window.W267_MAP;
  if (!SOURCE) throw new Error("map-data.js must load before map-engine.js");

  function decodeBase64(str) {
    const bin = atob(str);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i += 1) out[i] = bin.charCodeAt(i);
    return out;
  }

  const STATE_FREE = 0;
  const STATE_OCCUPIED = 1;
  const STATE_UNKNOWN = 2;
  const STATE_LABEL = { 0: "空闲", 1: "障碍", 2: "未建图" };

  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  /* ------------------------------------------------------------------ */
  /* Grid                                                               */
  /* ------------------------------------------------------------------ */
  class Grid {
    constructor(map) {
      this.map = map;
      const meta = map.meta;
      this.meta = meta;
      this.width = meta.width;
      this.height = meta.height;
      this.resolution = meta.resolution;
      this.origin = meta.origin.slice();
      this.cells = decodeBase64(map.cells_b64);
      if (this.cells.length !== this.width * this.height) {
        throw new Error("map cell count mismatch");
      }
      this.dynamic = new Set();
      this.clearance = new Uint16Array(this.width * this.height);
      this._pose = { x: 0, y: 0, yaw: 0 };
      this.rebuildClearance();
    }

    index(col, row) { return row * this.width + col; }
    inBounds(col, row) { return col >= 0 && row >= 0 && col < this.width && row < this.height; }

    stateAt(col, row) {
      if (!this.inBounds(col, row)) return STATE_UNKNOWN;
      const idx = this.index(col, row);
      if (this.dynamic.has(idx)) return STATE_OCCUPIED;
      return this.cells[idx];
    }

    worldToMeters(x, y) {
      const th = this.origin[2] || 0;
      const dx = x - this.origin[0];
      const dy = y - this.origin[1];
      return {
        x: Math.cos(th) * dx + Math.sin(th) * dy,
        y: -Math.sin(th) * dx + Math.cos(th) * dy
      };
    }

    metersToWorld(gx, gy) {
      const th = this.origin[2] || 0;
      const dx = Math.cos(th) * gx - Math.sin(th) * gy;
      const dy = Math.sin(th) * gx + Math.cos(th) * gy;
      return { x: this.origin[0] + dx, y: this.origin[1] + dy };
    }

    worldToCell(x, y) {
      const g = this.worldToMeters(x, y);
      const col = Math.floor(g.x / this.resolution);
      const row = Math.floor(g.y / this.resolution);
      return { col, row, inside: this.inBounds(col, row), gx: g.x, gy: g.y };
    }

    cellCenterWorld(col, row) {
      return this.metersToWorld(
        (col + 0.5) * this.resolution,
        (row + 0.5) * this.resolution
      );
    }

    stateAtWorld(x, y) {
      const c = this.worldToCell(x, y);
      if (!c.inside) return STATE_UNKNOWN;
      return this.stateAt(c.col, c.row);
    }

    clearanceAt(col, row) {
      if (!this.inBounds(col, row)) return 0;
      return this.clearance[this.index(col, row)] * this.resolution;
    }

    clearanceAtWorld(x, y) {
      const c = this.worldToCell(x, y);
      if (!c.inside) return 0;
      return this.clearanceAt(c.col, c.row);
    }

    rebuildClearance() {
      const n = this.width * this.height;
      const dist = new Uint16Array(n).fill(65535);
      const queue = new Int32Array(n);
      let head = 0;
      let tail = 0;
      for (let row = 0; row < this.height; row += 1) {
        for (let col = 0; col < this.width; col += 1) {
          const idx = this.index(col, row);
          if (this.cells[idx] !== STATE_FREE || this.dynamic.has(idx)) {
            dist[idx] = 0;
            queue[tail++] = idx;
          }
        }
      }
      // Treat the map border as a hard boundary for clearance purposes.
      for (let col = 0; col < this.width; col += 1) {
        [0, this.height - 1].forEach((row) => {
          const idx = this.index(col, row);
          if (dist[idx] !== 0) { dist[idx] = 0; queue[tail++] = idx; }
        });
      }
      for (let row = 0; row < this.height; row += 1) {
        [0, this.width - 1].forEach((col) => {
          const idx = this.index(col, row);
          if (dist[idx] !== 0) { dist[idx] = 0; queue[tail++] = idx; }
        });
      }
      const neighbors = [
        [-1, 0], [1, 0], [0, -1], [0, 1],
        [-1, -1], [-1, 1], [1, -1], [1, 1]
      ];
      while (head < tail) {
        const idx = queue[head++];
        const row = Math.floor(idx / this.width);
        const col = idx - row * this.width;
        const base = dist[idx] + 1;
        for (let k = 0; k < neighbors.length; k += 1) {
          const nc = col + neighbors[k][0];
          const nr = row + neighbors[k][1];
          if (!this.inBounds(nc, nr)) continue;
          const ni = this.index(nc, nr);
          if (dist[ni] > base) {
            dist[ni] = base;
            queue[tail++] = ni;
          }
        }
      }
      this.clearance = dist;
    }

    setDynamicObstacle(x, y, radius) {
      const c = this.worldToCell(x, y);
      const radCells = Math.ceil((radius || 0.28) / this.resolution);
      this.dynamic.clear();
      for (let row = c.row - radCells; row <= c.row + radCells; row += 1) {
        for (let col = c.col - radCells; col <= c.col + radCells; col += 1) {
          if (!this.inBounds(col, row)) continue;
          const center = this.cellCenterWorld(col, row);
          if (Math.hypot(center.x - x, center.y - y) <= radius) {
            this.dynamic.add(this.index(col, row));
          }
        }
      }
      this.rebuildClearance();
    }

    clearDynamicObstacle() {
      if (this.dynamic.size === 0) return;
      this.dynamic.clear();
      this.rebuildClearance();
    }

    nearestFreeCell(x, y, maxRadius) {
      const c = this.worldToCell(x, y);
      if (c.inside && this.stateAt(c.col, c.row) === STATE_FREE) return c;
      const limit = maxRadius || 24;
      for (let r = 1; r <= limit; r += 1) {
        for (let dc = -r; dc <= r; dc += 1) {
          for (let dr = -r; dr <= r; dr += 1) {
            if (Math.max(Math.abs(dc), Math.abs(dr)) !== r) continue;
            const col = c.col + dc;
            const row = c.row + dr;
            if (this.inBounds(col, row) && this.stateAt(col, row) === STATE_FREE) {
              return { col, row, inside: true, snapped: true };
            }
          }
        }
      }
      return null;
    }

    validateGoal(x, y, options) {
      const opts = options || {};
      const required = opts.clearance == null ? 0.30 : opts.clearance;
      if (!Number.isFinite(x) || !Number.isFinite(y)) {
        return { ok: false, code: "BAD_COORDINATE", reason: "无法读取该位置的地图数据，请重新选择。" };
      }
      const c = this.worldToCell(x, y);
      if (!c.inside) {
        return { ok: false, code: "OUT_OF_BOUNDS", reason: "目标在地图范围外，请在地图内选择。" };
      }
      const state = this.stateAt(c.col, c.row);
      if (state === STATE_OCCUPIED) {
        return { ok: false, code: "OCCUPIED", reason: "目标位于障碍物内，无法到达，请选择空闲区域。" };
      }
      if (state === STATE_UNKNOWN) {
        return { ok: false, code: "UNKNOWN", reason: "目标位于未建图区域，请等待地图更新或选择已探索区域。" };
      }
      const clr = this.clearanceAt(c.col, c.row);
      if (clr + 0.0001 < required) {
        return {
          ok: false,
          code: "TOO_CLOSE",
          reason: "目标离障碍物仅 " + clr.toFixed(2) + " m，请留出至少 " +
            required.toFixed(2) + " m 安全距离。",
          clearance: clr
        };
      }
      return {
        ok: true,
        target: { x, y },
        cell: { col: c.col, row: c.row },
        clearance: clr,
        snapped: false
      };
    }

    lineFree(ax, ay, bx, by, minClearance) {
      const clearance = minClearance == null ? 0.10 : minClearance;
      const dist = Math.hypot(bx - ax, by - ay);
      const step = this.resolution * 0.5;
      const count = Math.max(1, Math.ceil(dist / step));
      for (let i = 0; i <= count; i += 1) {
        const t = i / count;
        const x = ax + (bx - ax) * t;
        const y = ay + (by - ay) * t;
        const c = this.worldToCell(x, y);
        if (!c.inside || this.stateAt(c.col, c.row) !== STATE_FREE) return false;
        if (this.clearanceAt(c.col, c.row) + 1e-6 < clearance) return false;
      }
      return true;
    }

    robotPose() { return { x: this._pose.x, y: this._pose.y, yaw: this._pose.yaw }; }
    setRobotPose(x, y, yaw) {
      this._pose.x = x;
      this._pose.y = y;
      this._pose.yaw = yaw;
    }

    describePoint(x, y) {
      const c = this.worldToCell(x, y);
      if (!c.inside) return { state: STATE_UNKNOWN, label: "地图范围外", clearance: 0, inside: false };
      const state = this.stateAt(c.col, c.row);
      return {
        state,
        label: STATE_LABEL[state],
        clearance: this.clearanceAt(c.col, c.row),
        inside: true,
        cell: { col: c.col, row: c.row }
      };
    }
  }

  /* ------------------------------------------------------------------ */
  /* Binary heap + A* planner                                            */
  /* ------------------------------------------------------------------ */
  class MinHeap {
    constructor() { this.items = []; this.keys = []; }
    get size() { return this.items.length; }
    push(item, key) {
      const items = this.items;
      const keys = this.keys;
      let i = items.length;
      items.push(item);
      keys.push(key);
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (keys[p] <= key) break;
        items[i] = items[p];
        keys[i] = keys[p];
        i = p;
      }
      items[i] = item;
      keys[i] = key;
    }
    pop() {
      const items = this.items;
      const keys = this.keys;
      if (items.length === 0) return null;
      const top = items[0];
      const lastItem = items.pop();
      const lastKey = keys.pop();
      if (items.length > 0) {
        let i = 0;
        const n = items.length;
        while (true) {
          let child = i * 2 + 1;
          if (child >= n) break;
          if (child + 1 < n && keys[child + 1] < keys[child]) child += 1;
          if (keys[child] >= lastKey) break;
          items[i] = items[child];
          keys[i] = keys[child];
          i = child;
        }
        items[i] = lastItem;
        keys[i] = lastKey;
      }
      return top;
    }
  }

  class Planner {
    constructor(grid) { this.grid = grid; }

    plan(startX, startY, goalX, goalY) {
      const grid = this.grid;
      const startCell = grid.nearestFreeCell(startX, startY, 20);
      if (!startCell) {
        return { ok: false, code: "NO_START", reason: "机器人当前所在位置无法通行，请检查定位。" };
      }
      const goalValidation = grid.validateGoal(goalX, goalY, { clearance: 0.30 });
      if (!goalValidation.ok) {
        return { ok: false, code: goalValidation.code, reason: goalValidation.reason };
      }
      const goalCell = goalValidation.cell;
      if (startCell.col === goalCell.col && startCell.row === goalCell.row) {
        const center = grid.cellCenterWorld(goalCell.col, goalCell.row);
        const path = [{ x: startX, y: startY }, { x: goalX, y: goalY }];
        const distance = Math.hypot(goalX - startX, goalY - startY);
        return { ok: true, path, distance, eta: this._eta(distance) };
      }

      const width = grid.width;
      const n = width * grid.height;
      const startIdx = grid.index(startCell.col, startCell.row);
      const goalIdx = grid.index(goalCell.col, goalCell.row);
      const gScore = new Float32Array(n).fill(Infinity);
      const parent = new Int32Array(n).fill(-1);
      const closed = new Uint8Array(n);
      const heap = new MinHeap();
      gScore[startIdx] = 0;
      heap.push(startIdx, 0);
      const neighbors = [
        [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
        [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]
      ];
      let found = false;
      let expanded = 0;
      while (heap.size > 0) {
        const current = heap.pop();
        if (closed[current]) continue;
        if (current === goalIdx) { found = true; break; }
        closed[current] = 1;
        expanded += 1;
        if (expanded > 80000) break;
        const row = Math.floor(current / width);
        const col = current - row * width;
        for (let k = 0; k < neighbors.length; k += 1) {
          const nc = col + neighbors[k][0];
          const nr = row + neighbors[k][1];
          if (!grid.inBounds(nc, nr)) continue;
          if (grid.stateAt(nc, nr) !== STATE_FREE) continue;
          if (neighbors[k][2] > 1) {
            if (grid.stateAt(col + neighbors[k][0], row) !== STATE_FREE) continue;
            if (grid.stateAt(col, row + neighbors[k][1]) !== STATE_FREE) continue;
          }
          const ni = grid.index(nc, nr);
          if (closed[ni]) continue;
          const clearance = grid.clearanceAt(nc, nr);
          const penalty = clearance < 0.30 ? (0.30 - clearance) * 9 : 0;
          const tentative = gScore[current] + neighbors[k][2] + penalty;
          if (tentative < gScore[ni]) {
            gScore[ni] = tentative;
            parent[ni] = current;
            const h = this._heuristic(nc, nr, goalCell.col, goalCell.row);
            heap.push(ni, tentative + h);
          }
        }
      }
      if (!found) {
        return { ok: false, code: "NO_PATH", reason: "当前地图上没有可行路径，请选择其他区域。" };
      }

      const cellPath = [];
      let cursor = goalIdx;
      let guard = 0;
      while (cursor !== -1 && guard < 40000) {
        const row = Math.floor(cursor / width);
        cellPath.push({ col: cursor - row * width, row });
        if (cursor === startIdx) break;
        cursor = parent[cursor];
        guard += 1;
      }
      cellPath.reverse();
      let points = cellPath.map((c) => grid.cellCenterWorld(c.col, c.row));
      points[0] = { x: startX, y: startY };
      points[points.length - 1] = { x: goalX, y: goalY };
      points = this._simplify(points);
      let distance = 0;
      for (let i = 1; i < points.length; i += 1) {
        distance += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
      }
      return { ok: true, path: points, distance, eta: this._eta(distance) };
    }

    _heuristic(c, r, gc, gr) {
      const dx = Math.abs(c - gc);
      const dy = Math.abs(r - gr);
      return (dx + dy) + (Math.SQRT2 - 2) * Math.min(dx, dy);
    }

    _eta(distance) {
      return distance / 0.22 + 1.6;
    }

    _simplify(points) {
      if (points.length <= 2) return points;
      const grid = this.grid;
      const out = [points[0]];
      let anchor = 0;
      while (anchor < points.length - 1) {
        let chosen = anchor + 1;
        for (let probe = points.length - 1; probe > anchor + 1; probe -= 1) {
          if (grid.lineFree(points[anchor].x, points[anchor].y, points[probe].x, points[probe].y, 0.12)) {
            chosen = probe;
            break;
          }
        }
        out.push(points[chosen]);
        anchor = chosen;
      }
      return out;
    }
  }

  /* ------------------------------------------------------------------ */
  /* Polyline helpers                                                    */
  /* ------------------------------------------------------------------ */
  function polylineLength(points) {
    let total = 0;
    for (let i = 1; i < points.length; i += 1) {
      total += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    }
    return total;
  }

  function partialPolyline(points, t) {
    if (!points || points.length === 0) return [];
    if (t <= 0) return [points[0]];
    if (t >= points.length - 1) return points.slice();
    const index = Math.floor(t);
    const frac = t - index;
    const out = points.slice(0, index + 1);
    const a = points[index];
    const b = points[index + 1];
    out.push({ x: a.x + (b.x - a.x) * frac, y: a.y + (b.y - a.y) * frac });
    return out;
  }

  function interpolatePolyline(points, t) {
    if (!points || points.length === 0) return { x: 0, y: 0, yaw: 0 };
    if (t <= 0) {
      const yaw0 = points.length > 1 ? Math.atan2(points[1].y - points[0].y, points[1].x - points[0].x) : 0;
      return { x: points[0].x, y: points[0].y, yaw: yaw0 };
    }
    if (t >= points.length - 1) {
      const n = points.length;
      const yaw = n > 1 ? Math.atan2(points[n - 1].y - points[n - 2].y, points[n - 1].x - points[n - 2].x) : 0;
      return { x: points[n - 1].x, y: points[n - 1].y, yaw };
    }
    const index = Math.floor(t);
    const frac = t - index;
    const a = points[index];
    const b = points[index + 1];
    return {
      x: a.x + (b.x - a.x) * frac,
      y: a.y + (b.y - a.y) * frac,
      yaw: Math.atan2(b.y - a.y, b.x - a.x)
    };
  }

  function splitPathByFraction(points, fraction) {
    const total = polylineLength(points);
    if (total <= 0) return { traveled: points.slice(), remaining: [] };
    let target = clamp(fraction, 0, 1) * total;
    const traveled = [points[0]];
    for (let i = 1; i < points.length; i += 1) {
      const seg = Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
      if (target <= seg) {
        const t = seg === 0 ? 0 : target / seg;
        traveled.push({
          x: points[i - 1].x + (points[i].x - points[i - 1].x) * t,
          y: points[i - 1].y + (points[i].y - points[i - 1].y) * t
        });
        return { traveled, remaining: [traveled[traveled.length - 1]].concat(points.slice(i)) };
      }
      target -= seg;
      traveled.push(points[i]);
    }
    return { traveled, remaining: [points[points.length - 1]] };
  }

  /* ------------------------------------------------------------------ */
  /* MapView                                                             */
  /* ------------------------------------------------------------------ */
  class MapView {
    constructor(canvas, grid, options) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.grid = grid;
      this.mode = options.mode || "b";
      this.onPick = options.onPick || function () {};
      this.onHover = options.onHover || function () {};
      this.body = canvas.parentElement;
      this.tooltip = document.getElementById(this.mode === "a" ? "mapTooltipA" : "mapTooltipB");
      this.view = { scale: 40, anchorX: 0, anchorY: 0, fitScale: 40 };
      this.userAdjusted = false;
      this.dpr = Math.min(2, window.devicePixelRatio || 1);
      this.cssWidth = 0;
      this.cssHeight = 0;
      this.pose = { x: 0, y: 0, yaw: 0 };
      this.trail = [];
      this.path = null;
      this.pathTraveledFraction = 0;
      this.goal = null;
      this.obstacle = null;
      this.pulses = [];
      this.route = null;
      this.routeProgress = 0;
      this.stationStatus = {};
      this.activeStation = null;
      this.mapping = false;
      this.drag = null;
      this.hover = null;
      this.offscreen = this._buildOffscreen();
      this._bind();
      this._raf = null;
      this._lastTs = 0;
      this._loop = this._loop.bind(this);
      this._raf = requestAnimationFrame(this._loop);
    }

    _buildOffscreen() {
      const off = document.createElement("canvas");
      off.width = this.grid.width;
      off.height = this.grid.height;
      const ctx = off.getContext("2d");
      const img = ctx.createImageData(this.grid.width, this.grid.height);
      const data = img.data;
      const free = [214, 224, 231];
      const occupied = [9, 18, 26];
      const unknown = [44, 58, 70];
      for (let row = 0; row < this.grid.height; row += 1) {
        const imageRow = this.grid.height - 1 - row;
        for (let col = 0; col < this.grid.width; col += 1) {
          const state = this.grid.stateAt(col, row);
          const color = state === STATE_FREE ? free : (state === STATE_OCCUPIED ? occupied : unknown);
          const offset = (imageRow * this.grid.width + col) * 4;
          data[offset] = color[0];
          data[offset + 1] = color[1];
          data[offset + 2] = color[2];
          data[offset + 3] = 255;
        }
      }
      ctx.putImageData(img, 0, 0);
      return off;
    }

    _bind() {
      const canvas = this.canvas;
      canvas.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        canvas.setPointerCapture(e.pointerId);
        this.drag = {
          id: e.pointerId,
          startX: e.clientX,
          startY: e.clientY,
          lastX: e.clientX,
          lastY: e.clientY,
          moved: false,
          anchorX: this.view.anchorX,
          anchorY: this.view.anchorY
        };
      });
      canvas.addEventListener("pointermove", (e) => {
        const rect = canvas.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        if (this.drag) {
          const dx = e.clientX - this.drag.startX;
          const dy = e.clientY - this.drag.startY;
          if (Math.hypot(dx, dy) > 4) this.drag.moved = true;
          if (this.drag.moved) {
            this.view.anchorX = this.drag.anchorX + dx;
            this.view.anchorY = this.drag.anchorY + dy;
            this.userAdjusted = true;
            this.body.classList.add("dragging");
            this._hideTooltip();
            return;
          }
        }
        this._hoverAt(sx, sy);
      });
      const endDrag = (e) => {
        if (!this.drag || e.pointerId !== this.drag.id) return;
        const wasMoved = this.drag.moved;
        const rect = canvas.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        this.drag = null;
        this.body.classList.remove("dragging");
        if (!wasMoved && this.mode === "b" && e.type === "pointerup") {
          const world = this.screenToWorld(sx, sy);
          this.onPick(world, { screenX: sx, screenY: sy });
        }
      };
      canvas.addEventListener("pointerup", endDrag);
      canvas.addEventListener("pointercancel", endDrag);
      canvas.addEventListener("pointerleave", () => {
        this._hideTooltip();
        this.hover = null;
      });
      canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        const rect = canvas.getBoundingClientRect();
        const factor = e.deltaY < 0 ? 1.14 : 1 / 1.14;
        this.zoomAt(e.clientX - rect.left, e.clientY - rect.top, factor);
      }, { passive: false });
      canvas.addEventListener("dblclick", () => this.resetView(false));
      const panel = canvas.closest(".map-panel");
      if (panel) {
        panel.querySelectorAll('[data-map="' + this.mode + '"]').forEach((btn) => {
          btn.addEventListener("click", () => {
            const action = btn.getAttribute("data-zoom");
            if (action === "in") this.zoomAt(this.cssWidth / 2, this.cssHeight / 2, 1.25);
            else if (action === "out") this.zoomAt(this.cssWidth / 2, this.cssHeight / 2, 0.8);
            else this.resetView(true);
          });
        });
      }
      if (typeof ResizeObserver !== "undefined") {
        this._observer = new ResizeObserver(() => this.resize());
        this._observer.observe(this.body);
      } else {
        window.addEventListener("resize", () => this.resize());
      }
      this.resize();
    }

    resize() {
      const rect = this.body.getBoundingClientRect();
      const w = Math.round(rect.width);
      const h = Math.round(rect.height);
      if (w < 10 || h < 10) return;
      const changed = w !== this.cssWidth || h !== this.cssHeight;
      this.cssWidth = w;
      this.cssHeight = h;
      this.dpr = Math.min(2, window.devicePixelRatio || 1);
      this.canvas.width = Math.round(w * this.dpr);
      this.canvas.height = Math.round(h * this.dpr);
      this.canvas.style.width = w + "px";
      this.canvas.style.height = h + "px";
      if (changed) {
        if (!this.userAdjusted || this.view.scale < 1) this.fit(false);
        else this.clampView();
      }
    }

    fit(user) {
      const meta = this.grid.meta;
      const mapW = meta.width * meta.resolution;
      const mapH = meta.height * meta.resolution;
      const padX = 28;
      const padY = 34;
      const scale = Math.min(
        (this.cssWidth - padX * 2) / mapW,
        (this.cssHeight - padY * 2) / mapH
      );
      this.view.fitScale = scale;
      this.view.scale = scale;
      this.view.anchorX = (this.cssWidth - mapW * scale) / 2;
      this.view.anchorY = (this.cssHeight + mapH * scale) / 2;
      if (user) this.userAdjusted = false;
    }

    resetView() {
      this.userAdjusted = false;
      this.fit(false);
    }

    clampView() {
      const meta = this.grid.meta;
      const mapW = meta.width * meta.resolution * this.view.scale;
      const mapH = meta.height * meta.resolution * this.view.scale;
      // Keep at least ~80 px of the map reachable on every side while panning.
      const minX = 80 - mapW;
      const maxX = this.cssWidth - 80;
      const minY = 80;
      const maxY = this.cssHeight - 80 + mapH;
      this.view.anchorX = clamp(this.view.anchorX, Math.min(minX, maxX), Math.max(minX, maxX));
      this.view.anchorY = clamp(this.view.anchorY, Math.min(minY, maxY), Math.max(minY, maxY));
    }

    zoomAt(mx, my, factor) {
      const world = this.screenToWorld(mx, my);
      const g = this.grid.worldToMeters(world.x, world.y);
      const min = this.view.fitScale * 0.65;
      const next = clamp(this.view.scale * factor, min, 320);
      if (next === this.view.scale) return;
      this.view.scale = next;
      this.view.anchorX = mx - g.x * next;
      this.view.anchorY = my + g.y * next;
      this.userAdjusted = true;
      this.clampView();
    }

    worldToScreen(x, y) {
      const g = this.grid.worldToMeters(x, y);
      return {
        x: this.view.anchorX + g.x * this.view.scale,
        y: this.view.anchorY - g.y * this.view.scale,
        gx: g.x,
        gy: g.y
      };
    }

    screenToWorld(sx, sy) {
      const gx = (sx - this.view.anchorX) / this.view.scale;
      const gy = (this.view.anchorY - sy) / this.view.scale;
      return this.grid.metersToWorld(gx, gy);
    }

    setPose(x, y, yaw) {
      this.pose = { x, y, yaw };
      if (this.mode === "b") {
        const last = this.trail[this.trail.length - 1];
        if (!last || Math.hypot(x - last.x, y - last.y) > 0.045) {
          this.trail.push({ x, y });
          if (this.trail.length > 320) this.trail.shift();
        }
      }
    }

    clearTrail() { this.trail = []; }

    setRoute(points) { this.route = points ? points.slice() : null; }
    setRouteProgress(t) { this.routeProgress = t; }
    setStationStatus(status) { this.stationStatus = status || {}; }
    setActiveStation(id) { this.activeStation = id; }

    setPath(path, fraction) {
      this.path = path ? path.slice() : null;
      this.pathTraveledFraction = fraction || 0;
    }

    setPathProgress(fraction) { this.pathTraveledFraction = clamp(fraction, 0, 1); }

    setGoal(goal) { this.goal = goal; }
    clearGoal() { this.goal = null; }

    setObstacle(obstacle) { this.obstacle = obstacle; }
    clearObstacle() { this.obstacle = null; }

    setMapping(on) { this.mapping = !!on; }

    pulseMapUpdate() {
      this.pulses.push({ x: this.pose.x, y: this.pose.y, t0: performance.now() });
    }

    _loop(ts) {
      this._raf = requestAnimationFrame(this._loop);
      if (!this.cssWidth || !this.cssHeight) return;
      if (this.canvas.offsetParent === null) return;
      this._lastTs = ts;
      this.draw(ts);
    }

    draw(ts) {
      const ctx = this.ctx;
      const w = this.cssWidth;
      const h = this.cssHeight;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      const meta = this.grid.meta;
      const mapWpx = meta.width * meta.resolution * this.view.scale;
      const mapHpx = meta.height * meta.resolution * this.view.scale;
      ctx.save();
      ctx.shadowColor = "rgba(0,0,0,.55)";
      ctx.shadowBlur = 26;
      ctx.fillStyle = "#0a141b";
      ctx.fillRect(this.view.anchorX, this.view.anchorY - mapHpx, mapWpx, mapHpx);
      ctx.restore();
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(this.offscreen, this.view.anchorX, this.view.anchorY - mapHpx, mapWpx, mapHpx);
      ctx.strokeStyle = "rgba(150,180,200,.20)";
      ctx.lineWidth = 1;
      ctx.strokeRect(this.view.anchorX + 0.5, this.view.anchorY - mapHpx + 0.5, mapWpx - 1, mapHpx - 1);

      this._drawGridOverlay();
      this._drawBays();
      if (this.mapping) this._drawMappingSweep(ts);
      if (this.mode === "a") this._drawRoute();
      this._drawPath();
      this._drawStations();
      this._drawObstacle(ts);
      this._drawGoal(ts);
      this._drawTrail();
      this._drawRobot(ts);
      this._drawPulses(ts);
      this._drawScaleBar();
      this._drawCornerLabel();
    }

    _drawGridOverlay() {
      const ctx = this.ctx;
      const scale = this.view.scale;
      if (scale < 55) return;
      const meta = this.grid.meta;
      ctx.save();
      ctx.strokeStyle = "rgba(20,45,60,.10)";
      ctx.lineWidth = 1;
      const step = 1;
      const mapW = meta.width * meta.resolution;
      const mapH = meta.height * meta.resolution;
      // Use grid-local coordinates so the overlay honours origin yaw.
      for (let gx = 0; gx <= mapW + 0.001; gx += step) {
        const p0 = this.grid.metersToWorld(gx, 0);
        const p1 = this.grid.metersToWorld(gx, mapH);
        const s0 = this.worldToScreen(p0.x, p0.y);
        const s1 = this.worldToScreen(p1.x, p1.y);
        ctx.beginPath();
        ctx.moveTo(s0.x, s0.y);
        ctx.lineTo(s1.x, s1.y);
        ctx.stroke();
      }
      for (let gy = 0; gy <= mapH + 0.001; gy += step) {
        const p0 = this.grid.metersToWorld(0, gy);
        const p1 = this.grid.metersToWorld(mapW, gy);
        const s0 = this.worldToScreen(p0.x, p0.y);
        const s1 = this.worldToScreen(p1.x, p1.y);
        ctx.beginPath();
        ctx.moveTo(s0.x, s0.y);
        ctx.lineTo(s1.x, s1.y);
        ctx.stroke();
      }
      ctx.restore();
    }

    _drawBays() {
      const ctx = this.ctx;
      const bays = this.grid.map.bays || [];
      ctx.save();
      bays.forEach((bay) => {
        const p0 = this.worldToScreen(bay.x0, bay.y0);
        const p1 = this.worldToScreen(bay.x1, bay.y1);
        const x = Math.min(p0.x, p1.x);
        const y = Math.min(p0.y, p1.y);
        const w = Math.abs(p1.x - p0.x);
        const h = Math.abs(p1.y - p0.y);
        ctx.fillStyle = "rgba(240,178,63,.045)";
        ctx.fillRect(x, y, w, h);
        ctx.setLineDash([6, 4]);
        ctx.strokeStyle = "rgba(240,178,63,.42)";
        ctx.lineWidth = 1;
        ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);
        ctx.setLineDash([]);
        if (w > 54) {
          const label = bay.label;
          const tag = bay.id;
          ctx.font = "500 10.5px 'Microsoft YaHei UI', sans-serif";
          const textW = ctx.measureText(label).width;
          ctx.fillStyle = "rgba(8,15,21,.78)";
          ctx.fillRect(x + 5, y + 5, textW + 26, 17);
          ctx.fillStyle = "rgba(240,178,63,.95)";
          ctx.fillText(label, x + 9, y + 17);
          ctx.fillStyle = "rgba(240,178,63,.62)";
          ctx.font = "9px 'Bahnschrift', Consolas, monospace";
          ctx.fillText(tag, x + 13 + textW, y + 17);
        }
      });
      ctx.restore();
    }

    _drawRoute() {
      const ctx = this.ctx;
      const route = this.route;
      if (!route || route.length < 2) return;
      const partial = partialPolyline(route, this.routeProgress);
      ctx.save();
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      // full planned loop, muted
      ctx.strokeStyle = "rgba(120,145,163,.58)";
      ctx.lineWidth = 2;
      ctx.setLineDash([7, 6]);
      this._strokeWorldPath(route);
      ctx.setLineDash([]);
      // completed part
      if (partial.length > 1) {
        ctx.strokeStyle = "rgba(240,178,63,.28)";
        ctx.lineWidth = 7;
        this._strokeWorldPath(partial);
        ctx.strokeStyle = "#f0b23f";
        ctx.lineWidth = 2.4;
        this._strokeWorldPath(partial);
      }
      ctx.restore();
    }

    _drawPath() {
      const ctx = this.ctx;
      if (!this.path || this.path.length < 2) return;
      const split = splitPathByFraction(this.path, this.pathTraveledFraction);
      ctx.save();
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.strokeStyle = "rgba(4,12,17,.72)";
      ctx.lineWidth = 7;
      this._strokeWorldPath(this.path);
      ctx.strokeStyle = "rgba(67,201,193,.55)";
      ctx.lineWidth = 2.4;
      ctx.setLineDash([8, 7]);
      this._strokeWorldPath(this.path);
      ctx.setLineDash([]);
      if (split.traveled.length > 1) {
        ctx.strokeStyle = "rgba(67,201,193,.22)";
        ctx.lineWidth = 8;
        this._strokeWorldPath(split.traveled);
        ctx.strokeStyle = "#55e0d7";
        ctx.lineWidth = 3;
        this._strokeWorldPath(split.traveled);
      }
      this._drawPathChevrons(split.remaining, ctx);
      ctx.restore();
    }

    _drawPathChevrons(points) {
      if (!points || points.length < 2) return;
      const ctx = this.ctx;
      const total = polylineLength(points);
      const spacing = 1.1;
      if (total < 0.3) return;
      let travelled = 0;
      let nextMark = 0.55;
      ctx.save();
      ctx.strokeStyle = "rgba(120,240,230,.85)";
      ctx.lineWidth = 1.6;
      ctx.lineCap = "round";
      for (let i = 1; i < points.length; i += 1) {
        const a = points[i - 1];
        const b = points[i];
        const seg = Math.hypot(b.x - a.x, b.y - a.y);
        if (seg === 0) continue;
        const ux = (b.x - a.x) / seg;
        const uy = (b.y - a.y) / seg;
        while (nextMark <= travelled + seg) {
          const t = (nextMark - travelled) / seg;
          const px = a.x + (b.x - a.x) * t;
          const py = a.y + (b.y - a.y) * t;
          const s = this.worldToScreen(px, py);
          const size = 4.2;
          const nx = -uy;
          const ny = ux;
          const s1 = this.worldToScreen(px + ux * 0.12 - nx * 0.07, py + uy * 0.12 - ny * 0.07);
          const s2 = this.worldToScreen(px + ux * 0.12 + nx * 0.07, py + uy * 0.12 + ny * 0.07);
          ctx.beginPath();
          ctx.moveTo(s1.x, s1.y);
          ctx.lineTo(s.x, s.y);
          ctx.lineTo(s2.x, s2.y);
          ctx.stroke();
          void size;
          nextMark += spacing;
        }
        travelled += seg;
      }
      ctx.restore();
    }

    _strokeWorldPath(points) {
      const ctx = this.ctx;
      ctx.beginPath();
      for (let i = 0; i < points.length; i += 1) {
        const s = this.worldToScreen(points[i].x, points[i].y);
        if (i === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      }
      ctx.stroke();
    }

    _drawStations() {
      const stations = this.grid.map.stations || [];
      const ctx = this.ctx;
      const scale = this.view.scale;
      const showLabels = scale > 34;
      ctx.save();
      stations.forEach((station) => {
        const s = this.worldToScreen(station.x, station.y);
        const status = this.stationStatus[station.id] || "pending";
        const active = this.activeStation === station.id;
        let ring = "#94a9b8";
        let fill = "rgba(10,20,28,.92)";
        let text = "#cfdce6";
        if (status === "done") { ring = "#52c98a"; fill = "rgba(17,42,32,.94)"; text = "#9ce7bf"; }
        if (active) { ring = "#f0b23f"; fill = "rgba(48,36,16,.95)"; text = "#ffe3a8"; }
        if (active) {
          const pulse = 1 + Math.sin(performance.now() / 320) * 0.10;
          ctx.beginPath();
          ctx.arc(s.x, s.y, 13 * pulse, 0, Math.PI * 2);
          ctx.strokeStyle = "rgba(240,178,63,.28)";
          ctx.lineWidth = 2;
          ctx.stroke();
        }
        ctx.beginPath();
        ctx.arc(s.x, s.y, 8.5, 0, Math.PI * 2);
        ctx.fillStyle = fill;
        ctx.fill();
        ctx.strokeStyle = ring;
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.fillStyle = text;
        ctx.font = "600 8.5px 'Bahnschrift', Consolas, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(station.index).padStart(2, "0"), s.x, s.y + 0.5);
        if (showLabels) {
          const label = station.id + " 观察位";
          ctx.font = "500 9.5px 'Microsoft YaHei UI', sans-serif";
          const textW = ctx.measureText(label).width;
          const above = station.y >= 0;
          const lx = s.x;
          const ly = above ? s.y - 17 : s.y + 17;
          ctx.fillStyle = "rgba(7,14,20,.82)";
          const boxW = textW + 12;
          const boxH = 14;
          const boxY = above ? ly - 12 : ly - 2;
          ctx.fillRect(lx - boxW / 2, boxY, boxW, boxH);
          ctx.fillStyle = status === "done" ? "rgba(140,214,173,.9)" : (active ? "rgba(255,214,145,.95)" : "rgba(169,191,207,.9)");
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(label, lx, boxY + boxH / 2 + 0.5);
        }
      });
      const home = this.grid.map.home;
      if (home) {
        const s = this.worldToScreen(home.x, home.y);
        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.rotate(Math.PI / 4);
        ctx.fillStyle = "rgba(10,20,28,.92)";
        ctx.fillRect(-6, -6, 12, 12);
        ctx.strokeStyle = "rgba(157,178,193,.8)";
        ctx.strokeRect(-6, -6, 12, 12);
        ctx.restore();
        ctx.fillStyle = "rgba(157,178,193,.85)";
        ctx.font = "9px 'Microsoft YaHei UI', sans-serif";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("起点", s.x, s.y + 16);
      }
      ctx.restore();
    }

    _drawGoal(ts) {
      if (!this.goal) return;
      const ctx = this.ctx;
      const s = this.worldToScreen(this.goal.x, this.goal.y);
      const invalid = !!this.goal.invalid;
      const color = invalid ? "#e56363" : "#f0b23f";
      const pulse = 1 + Math.sin(ts / 260) * 0.08;
      ctx.save();
      ctx.strokeStyle = invalid ? "rgba(229,99,99,.45)" : "rgba(240,178,63,.40)";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(s.x, s.y, 15 * pulse, 0, Math.PI * 2);
      ctx.stroke();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(s.x, s.y, 8.5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(s.x - 13, s.y); ctx.lineTo(s.x - 4.5, s.y);
      ctx.moveTo(s.x + 4.5, s.y); ctx.lineTo(s.x + 13, s.y);
      ctx.moveTo(s.x, s.y - 13); ctx.lineTo(s.x, s.y - 4.5);
      ctx.moveTo(s.x, s.y + 4.5); ctx.lineTo(s.x, s.y + 13);
      ctx.stroke();
      if (invalid) {
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(s.x - 4.5, s.y - 4.5); ctx.lineTo(s.x + 4.5, s.y + 4.5);
        ctx.moveTo(s.x + 4.5, s.y - 4.5); ctx.lineTo(s.x - 4.5, s.y + 4.5);
        ctx.stroke();
      }
      ctx.font = "500 10px 'Microsoft YaHei UI', sans-serif";
      const label = invalid ? "目标无效" : "导航目标";
      const textW = ctx.measureText(label).width;
      ctx.fillStyle = "rgba(7,14,20,.88)";
      ctx.fillRect(s.x - textW / 2 - 6, s.y + 18, textW + 12, 16);
      ctx.fillStyle = color;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, s.x, s.y + 26);
      ctx.restore();
    }

    _drawObstacle(ts) {
      if (!this.obstacle) return;
      const ctx = this.ctx;
      const s = this.worldToScreen(this.obstacle.x, this.obstacle.y);
      const r = Math.max(9, (this.obstacle.r || 0.28) * this.view.scale);
      ctx.save();
      ctx.beginPath();
      ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(229,99,99,.16)";
      ctx.fill();
      ctx.strokeStyle = "rgba(229,99,99,.85)";
      ctx.lineWidth = 1.6;
      ctx.setLineDash([4, 3]);
      ctx.lineDashOffset = -ts / 90;
      ctx.stroke();
      ctx.setLineDash([]);
      const warn = 1 + Math.sin(ts / 280) * 0.10;
      ctx.beginPath();
      ctx.arc(s.x, s.y, Math.max(3.5, r * 0.42 * warn), 0, Math.PI * 2);
      ctx.fillStyle = "#e56363";
      ctx.fill();
      ctx.font = "500 9.5px 'Microsoft YaHei UI', sans-serif";
      const label = "动态障碍";
      const textW = ctx.measureText(label).width;
      ctx.fillStyle = "rgba(38,12,14,.9)";
      ctx.fillRect(s.x - textW / 2 - 6, s.y - r - 22, textW + 12, 16);
      ctx.fillStyle = "#f2a4a4";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(label, s.x, s.y - r - 14);
      ctx.restore();
    }

    _drawTrail() {
      if (this.mode !== "b" || this.trail.length < 2) return;
      const ctx = this.ctx;
      ctx.save();
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.strokeStyle = "rgba(240,178,63,.20)";
      ctx.lineWidth = 2;
      this._strokeWorldPath(this.trail);
      ctx.restore();
    }

    _drawRobot(ts) {
      const ctx = this.ctx;
      const s = this.worldToScreen(this.pose.x, this.pose.y);
      const yaw = this.pose.yaw || 0;
      const size = clamp(this.view.scale * 0.20, 8, 15);
      const hx = Math.cos(yaw);
      const hy = -Math.sin(yaw);
      const px = -hy;
      const py = hx;
      ctx.save();
      // headed wedge
      ctx.beginPath();
      ctx.moveTo(s.x + hx * size * 1.35, s.y + hy * size * 1.35);
      ctx.lineTo(s.x - hx * size * 0.75 + px * size * 0.85, s.y - hy * size * 0.75 + py * size * 0.85);
      ctx.lineTo(s.x - hx * size * 0.35, s.y - hy * size * 0.35);
      ctx.lineTo(s.x - hx * size * 0.75 - px * size * 0.85, s.y - hy * size * 0.75 - py * size * 0.85);
      ctx.closePath();
      ctx.fillStyle = "rgba(240,178,63,.95)";
      ctx.fill();
      ctx.strokeStyle = "rgba(8,15,21,.9)";
      ctx.lineWidth = 1.2;
      ctx.stroke();
      // centre
      ctx.beginPath();
      ctx.arc(s.x, s.y, 2.6, 0, Math.PI * 2);
      ctx.fillStyle = "#fff6e3";
      ctx.fill();
      // halo
      const pulse = 0.5 + Math.sin(ts / 420) * 0.5;
      ctx.beginPath();
      ctx.arc(s.x, s.y, size * 1.6, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(240,178,63," + (0.10 + pulse * 0.10) + ")";
      ctx.lineWidth = 1.4;
      ctx.stroke();
      ctx.restore();
    }

    _drawMappingSweep(ts) {
      const ctx = this.ctx;
      const s = this.worldToScreen(this.pose.x, this.pose.y);
      const radius = 1.35 * this.view.scale;
      const angle = (ts / 1600) % (Math.PI * 2);
      ctx.save();
      const gradient = ctx.createRadialGradient(s.x, s.y, 0, s.x, s.y, radius);
      gradient.addColorStop(0, "rgba(67,201,193,.08)");
      gradient.addColorStop(0.72, "rgba(67,201,193,.05)");
      gradient.addColorStop(1, "rgba(67,201,193,0)");
      ctx.beginPath();
      ctx.moveTo(s.x, s.y);
      ctx.arc(s.x, s.y, radius, angle - 0.52, angle);
      ctx.closePath();
      ctx.fillStyle = gradient;
      ctx.fill();
      ctx.beginPath();
      ctx.moveTo(s.x, s.y);
      ctx.lineTo(s.x + Math.cos(angle) * radius, s.y + Math.sin(angle) * radius);
      ctx.strokeStyle = "rgba(67,201,193,.28)";
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.restore();
    }

    _drawPulses(ts) {
      if (this.pulses.length === 0) return;
      const ctx = this.ctx;
      this.pulses = this.pulses.filter((p) => ts - p.t0 < 1700);
      this.pulses.forEach((p) => {
        const t = (ts - p.t0) / 1700;
        const s = this.worldToScreen(p.x, p.y);
        const radius = (0.2 + t * 2.6) * this.view.scale;
        ctx.beginPath();
        ctx.arc(s.x, s.y, radius, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(67,201,193," + (0.55 * (1 - t)).toFixed(3) + ")";
        ctx.lineWidth = 2;
        ctx.stroke();
      });
    }

    _drawScaleBar() {
      const ctx = this.ctx;
      const candidates = [0.5, 1, 2, 5];
      let meters = 1;
      for (let i = 0; i < candidates.length; i += 1) {
        if (candidates[i] * this.view.scale <= 120) meters = candidates[i];
      }
      const px = meters * this.view.scale;
      const x = 14;
      const y = this.cssHeight - 16;
      ctx.save();
      ctx.strokeStyle = "rgba(230,240,247,.62)";
      ctx.fillStyle = "rgba(230,240,247,.62)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, y); ctx.lineTo(x + px, y);
      ctx.moveTo(x, y - 4); ctx.lineTo(x, y + 1);
      ctx.moveTo(x + px, y - 4); ctx.lineTo(x + px, y + 1);
      ctx.stroke();
      ctx.font = "9px 'Bahnschrift', Consolas, monospace";
      ctx.textAlign = "left";
      ctx.textBaseline = "bottom";
      ctx.fillText(meters === 1 ? "1 m" : meters + " m", x, y - 4);
      ctx.restore();
    }

    _drawCornerLabel() {
      const ctx = this.ctx;
      const meta = this.grid.meta;
      ctx.save();
      ctx.font = "8.5px 'Bahnschrift', Consolas, monospace";
      ctx.fillStyle = "rgba(160,185,201,.46)";
      ctx.textAlign = "right";
      ctx.textBaseline = "bottom";
      ctx.fillText(
        "OccupancyGrid " + meta.width + "×" + meta.height + " · " +
        meta.resolution.toFixed(2) + " m · " + meta.map_id.slice(0, 18) + "…",
        this.cssWidth - 12,
        this.cssHeight - 10
      );
      ctx.restore();
    }

    _findStation(x, y) {
      const stations = this.grid.map.stations || [];
      for (let i = 0; i < stations.length; i += 1) {
        if (Math.hypot(stations[i].x - x, stations[i].y - y) < 0.28) return stations[i];
      }
      return null;
    }

    _findBay(x, y) {
      const bays = this.grid.map.bays || [];
      for (let i = 0; i < bays.length; i += 1) {
        const b = bays[i];
        if (x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1) return b;
      }
      return null;
    }

    _hoverAt(sx, sy) {
      if (!this.tooltip) return;
      const world = this.screenToWorld(sx, sy);
      const info = this.grid.describePoint(world.x, world.y);
      const station = this._findStation(world.x, world.y);
      const bay = this._findBay(world.x, world.y);
      let html = "<b>" + info.label + "</b> · " + world.x.toFixed(2) + ", " + world.y.toFixed(2) + " m";
      if (info.inside) {
        html += "<br>距障碍 " + info.clearance.toFixed(2) + " m";
      }
      if (station) {
        html = "<b>观察位 " + station.id + "</b> · " + world.x.toFixed(2) + ", " + world.y.toFixed(2) +
          "<br>距障碍 " + info.clearance.toFixed(2) + " m";
      } else if (bay) {
        html = "<b>" + bay.label + "（" + bay.id + "）</b><br>货架区域 · 地图内部未扫描";
      }
      if (this.mode === "b" && !station && !bay) {
        const check = this.grid.validateGoal(world.x, world.y, { clearance: 0.30 });
        html += check.ok
          ? "<br><span style='color:#86e5df'>点击可预览导航目标</span>"
          : "<br><span style='color:#e0b06b'>" + check.reason + "</span>";
      }
      const rect = this.canvas.getBoundingClientRect();
      const bodyRect = this.body.getBoundingClientRect();
      const left = sx + (rect.left - bodyRect.left);
      const top = sy + (rect.top - bodyRect.top);
      this.tooltip.innerHTML = html;
      this.tooltip.hidden = false;
      this.tooltip.style.left = clamp(left, 90, Math.max(90, this.cssWidth - 90)) + "px";
      this.tooltip.style.top = Math.max(44, top - 12) + "px";
      this.onHover(world, info);
    }

    _hideTooltip() {
      if (this.tooltip) this.tooltip.hidden = true;
    }

    destroy() {
      if (this._raf) cancelAnimationFrame(this._raf);
      if (this._observer) this._observer.disconnect();
    }
  }

  window.W267MapEngine = {
    Grid,
    Planner,
    MapView,
    STATE_FREE,
    STATE_OCCUPIED,
    STATE_UNKNOWN,
    STATE_LABEL,
    polylineLength,
    partialPolyline,
    interpolatePolyline,
    splitPathByFraction,
    MAP: SOURCE
  };
})();
