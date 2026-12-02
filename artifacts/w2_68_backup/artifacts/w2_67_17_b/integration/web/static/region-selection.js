// C5 AI task module — region selection (rectangle / polygon) for the C4 map.
//
// Ownership boundary: this file owns *pointer geometry only* — screen pixels to
// map millimetres, the vertex list, and the 4 corners of a rectangle.  It does
// not decide whether a point is inside the map grid, inside free space, or
// reachable: that is P3's job (`task_planner.region_goals`).  Nothing here
// paints a "valid region" verdict.
//
// Two layers:
//   RegionModel      pure data, no DOM  -> unit-testable under node
//   RegionSelection  DOM adapter         -> mounts into the C4 map overlay
//
// Mount example (from the C4 page, without touching app.js internals):
//
//   import { RegionSelection } from "/static/region-selection.js";
//   const region = new RegionSelection({
//     svg: document.querySelector("#map-overlay"),
//     context: () => state.context,
//     onChange: (snapshot) => panel.setRegion(snapshot),
//   });

const GRID_MM = 50;
const MAX_VERTICES = 32;
const CLOSE_TOLERANCE_PX = 8;
export const NS = "http://www.w3.org/2000/svg";

// ---------------------------------------------------------------- helpers --
export function snapToGrid(valueMm, gridMm = GRID_MM) {
  return Math.round(Number(valueMm) / gridMm) * gridMm;
}

export function clamp(value, low, high) {
  return Math.min(Math.max(value, low), high);
}

/** Grid metadata from a `/api/w2/context` document (snake_case wire shape). */
export function gridOf(context) {
  const map = (context && context.map) || {};
  const resolutionMm = Number(map.resolution_mm || map.resolutionMm || 50);
  const width = Number(map.width || 0);
  const height = Number(map.height || 0);
  return {
    frameId: map.frame_id || map.frameId || "map",
    width,
    height,
    resolutionMm,
    originXmm: Number(map.origin_x_mm ?? map.originXmm ?? 0),
    originYmm: Number(map.origin_y_mm ?? map.originYmm ?? 0),
    mapDigest: map.map_digest || map.mapDigest || "",
  };
}

/** Map millimetres -> SVG user units (occupancy cells, y flipped). */
export function mmToUser(point, grid) {
  return {
    x: (Number(point.x_mm) - grid.originXmm) / grid.resolutionMm,
    y: grid.height - (Number(point.y_mm) - grid.originYmm) / grid.resolutionMm,
  };
}

/** SVG user units -> map millimetres, snapped to the 5 cm grid. */
export function userToMm(point, grid) {
  return {
    x_mm: snapToGrid(grid.originXmm + Number(point.x) * grid.resolutionMm),
    y_mm: snapToGrid(grid.originYmm + (grid.height - Number(point.y)) * grid.resolutionMm),
  };
}

/** Screen client coordinates -> map millimetres.  Returns null outside the map. */
export function screenToMm(clientX, clientY, rect, grid) {
  if (!rect || !rect.width || !rect.height || !grid.width || !grid.height) return null;
  const fx = (clientX - rect.left) / rect.width;
  const fy = (clientY - rect.top) / rect.height;
  if (fx < 0 || fx > 1 || fy < 0 || fy > 1) return null;
  return {
    x_mm: snapToGrid(grid.originXmm + fx * grid.width * grid.resolutionMm),
    y_mm: snapToGrid(grid.originYmm + (1 - fy) * grid.height * grid.resolutionMm),
  };
}

/** Shoelace area in mm^2 — display only, never a validity gate. */
export function polygonAreaMm2(points) {
  if (!Array.isArray(points) || points.length < 3) return 0;
  let sum = 0;
  for (let index = 0; index < points.length; index += 1) {
    const current = points[index];
    const next = points[(index + 1) % points.length];
    sum += Number(current.x_mm) * Number(next.y_mm) - Number(next.x_mm) * Number(current.y_mm);
  }
  return Math.abs(sum) / 2;
}

export function rectCorners(a, b) {
  const x0 = Math.min(a.x_mm, b.x_mm);
  const x1 = Math.max(a.x_mm, b.x_mm);
  const y0 = Math.min(a.y_mm, b.y_mm);
  const y1 = Math.max(a.y_mm, b.y_mm);
  return [
    { x_mm: x0, y_mm: y0 },
    { x_mm: x1, y_mm: y0 },
    { x_mm: x1, y_mm: y1 },
    { x_mm: x0, y_mm: y1 },
  ];
}

// ------------------------------------------------------------------ model --
export class RegionModel {
  constructor({ grid = null, maxVertices = MAX_VERTICES } = {}) {
    this.grid = grid;
    this.maxVertices = maxVertices;
    this.mode = "idle";          // idle | rect | polygon
    this.kind = null;            // RECT | POLYGON (what produced the ring)
    this.points = [];            // committed vertices, map mm
    this.draft = null;           // {kind:"rect", anchor, current} while dragging
    this.revision = 0;
  }

  setGrid(grid) {
    this.grid = grid;
    if (this.hasPoints() && !this.grid) this.clear();
  }

  hasPoints() {
    return this.points.length > 0;
  }

  setMode(mode) {
    const next = ["idle", "rect", "polygon"].includes(mode) ? mode : "idle";
    if (next === this.mode) return this.snapshot();
    this.mode = next;
    this.draft = null;
    if (next === "rect") {
      // A rectangle replaces whatever ring is on screen.
      this.points = [];
      this.kind = null;
    }
    if (next === "polygon" && this.kind === "RECT") {
      this.points = [];
      this.kind = null;
    }
    this.revision += 1;
    return this.snapshot();
  }

  beginRect(point) {
    if (this.mode !== "rect") this.setMode("rect");
    this.draft = { kind: "rect", anchor: { ...point }, current: { ...point } };
    this.revision += 1;
    return this.snapshot();
  }

  updateRect(point) {
    if (!this.draft || this.draft.kind !== "rect") return this.snapshot();
    this.draft.current = { ...point };
    this.revision += 1;
    return this.snapshot();
  }

  endRect() {
    if (!this.draft || this.draft.kind !== "rect") return this.snapshot();
    const { anchor, current } = this.draft;
    const corners = rectCorners(anchor, current);
    this.draft = null;
    const width = Math.abs(corners[1].x_mm - corners[0].x_mm);
    const height = Math.abs(corners[2].y_mm - corners[1].y_mm);
    if (width < GRID_MM || height < GRID_MM) {
      this.points = [];
      this.kind = null;
      this.revision += 1;
      return this.snapshot();
    }
    this.points = corners;
    this.kind = "RECT";
    this.mode = "idle";
    this.revision += 1;
    return this.snapshot();
  }

  addVertex(point) {
    if (this.mode !== "polygon") this.setMode("polygon");
    if (this.points.length >= this.maxVertices) return this.snapshot();
    this.points = [...this.points, { ...point }];
    this.kind = "POLYGON";
    this.revision += 1;
    return this.snapshot();
  }

  moveVertex(index, point) {
    if (index < 0 || index >= this.points.length) return this.snapshot();
    this.points = this.points.map((row, position) =>
      position === index ? { ...point } : row);
    this.revision += 1;
    return this.snapshot();
  }

  undo() {
    if (!this.points.length) return this.snapshot();
    this.points = this.points.slice(0, -1);
    if (!this.points.length) this.kind = null;
    this.revision += 1;
    return this.snapshot();
  }

  clear() {
    this.points = [];
    this.kind = null;
    this.draft = null;
    this.revision += 1;
    return this.snapshot();
  }

  /** Closed ring without a duplicated last vertex, ready for P3. */
  toPolygonMm() {
    if (this.draft && this.draft.kind === "rect") {
      return rectCorners(this.draft.anchor, this.draft.current)
        .map((point) => [point.x_mm, point.y_mm]);
    }
    return this.points.map((point) => [point.x_mm, point.y_mm]);
  }

  /**
   * Local pre-checks only.  Everything geometric beyond vertex count and a
   * non-zero area (grid membership, free space, reachability) is answered by
   * P3 after submission; this function never claims a region is drivable.
   */
  validate() {
    const ring = this.toPolygonMm();
    if (ring.length < 3) {
      return { ok: false, code: "VERTICES_TOO_FEW",
        message: `至少需要 3 个顶点，当前 ${ring.length} 个。` };
    }
    if (this.kind === "POLYGON" && ring.length > this.maxVertices) {
      return { ok: false, code: "VERTICES_TOO_MANY",
        message: `最多 ${this.maxVertices} 个顶点。` };
    }
    if (polygonAreaMm2(this.points) <= 0) {
      return { ok: false, code: "AREA_ZERO", message: "选区面积为 0。" };
    }
    return { ok: true, code: "LOCAL_OK",
      message: "本地仅检查顶点数量与面积；成员、自由空间与可达性由 P3 编译判定。" };
  }

  snapshot() {
    const ring = this.toPolygonMm();
    const areaM2 = polygonAreaMm2(
      ring.map(([x, y]) => ({ x_mm: x, y_mm: y }))) / 1e6;
    return {
      mode: this.mode,
      kind: this.kind,
      revision: this.revision,
      vertices: this.points.map((point) => ({ ...point })),
      draft: this.draft ? { ...this.draft } : null,
      polygon_mm: ring,
      vertex_count: ring.length,
      area_m2: Math.round(areaM2 * 100) / 100,
      closed: this.points.length >= 3 && this.mode !== "rect",
      validation: this.validate(),
    };
  }
}

// --------------------------------------------------------------- DOM layer --
function svgEl(name, attrs = {}) {
  const node = document.createElementNS(NS, name);
  for (const [key, value] of Object.entries(attrs)) {
    if (value !== undefined && value !== null) node.setAttribute(String(key), String(value));
  }
  return node;
}

export class RegionSelection {
  constructor({ svg, context = () => null, onChange = null, maxVertices = MAX_VERTICES,
                standalone = false } = {}) {
    this.svg = svg;
    this.getContext = typeof context === "function" ? context : () => context;
    this.onChange = onChange;
    this.standalone = Boolean(standalone);
    this.grid = gridOf(this.getContext());
    this.model = new RegionModel({ grid: this.grid, maxVertices });
    this.layer = null;
    this._drag = null;
    this._handlers = {};
    this._mounted = false;
    this.mount();
  }

  mount() {
    if (!this.svg || this._mounted) return;
    if (this.standalone) {
      const grid = this.grid;
      if (grid.width && grid.height) {
        this.svg.setAttribute("viewBox", `0 0 ${grid.width} ${grid.height}`);
        this.svg.setAttribute("preserveAspectRatio", "none");
      }
    }
    this.layer = svgEl("g", { "data-c5-layer": "region-selection" });
    this.layer.append(svgEl("polygon", { class: "c5-region-fill" }));
    this.layer.append(svgEl("polygon", { class: "c5-region-outline" }));
    this.layer.append(svgEl("g", { class: "c5-region-handles" }));
    this.svg.append(this.layer);

    this._handlers.pointerdown = (event) => this._onPointerDown(event);
    this._handlers.pointermove = (event) => this._onPointerMove(event);
    this._handlers.pointerup = (event) => this._onPointerUp(event);
    this._handlers.dblclick = (event) => this._onDoubleClick(event);
    this._handlers.keydown = (event) => this._onKeyDown(event);
    this.svg.addEventListener("pointerdown", this._handlers.pointerdown);
    this.svg.addEventListener("pointermove", this._handlers.pointermove);
    this.svg.addEventListener("pointerup", this._handlers.pointerup);
    this.svg.addEventListener("dblclick", this._handlers.dblclick);
    this.svg.addEventListener("keydown", this._handlers.keydown);
    this._mounted = true;
    this._emit();
  }

  destroy() {
    if (!this._mounted) return;
    this.svg.removeEventListener("pointerdown", this._handlers.pointerdown);
    this.svg.removeEventListener("pointermove", this._handlers.pointermove);
    this.svg.removeEventListener("pointerup", this._handlers.pointerup);
    this.svg.removeEventListener("dblclick", this._handlers.dblclick);
    this.svg.removeEventListener("keydown", this._handlers.keydown);
    this.layer?.remove();
    this.layer = null;
    this._mounted = false;
  }

  /** Re-read the context grid after a map reload. */
  refreshContext() {
    this.grid = gridOf(this.getContext());
    this.model.setGrid(this.grid);
    if (this.standalone && this.grid.width && this.grid.height) {
      this.svg.setAttribute("viewBox", `0 0 ${this.grid.width} ${this.grid.height}`);
    }
    this._render();
    this._emit();
    return this.model.snapshot();
  }

  setMode(mode) {
    const snapshot = this.model.setMode(mode);
    this._render();
    this._emit(snapshot);
    return snapshot;
  }

  setRegion(ringMm, { kind = "POLYGON" } = {}) {
    this.model.clear();
    this.model.mode = "polygon";
    this.model.kind = kind;
    for (const point of ringMm || []) {
      const row = Array.isArray(point)
        ? { x_mm: snapToGrid(point[0]), y_mm: snapToGrid(point[1]) }
        : { x_mm: snapToGrid(point.x_mm), y_mm: snapToGrid(point.y_mm) };
      this.model.points.push(row);
    }
    if (!this.model.points.length) this.model.kind = null;
    this.model.mode = "idle";
    this.model.revision += 1;
    this._render();
    this._emit();
    return this.model.snapshot();
  }

  clear() {
    const snapshot = this.model.clear();
    this._render();
    this._emit(snapshot);
    return snapshot;
  }

  snapshot() {
    return this.model.snapshot();
  }

  // ------------------------------------------------------------- internals --
  _rect() {
    return this.svg.getBoundingClientRect();
  }

  _pointOf(event) {
    return screenToMm(event.clientX, event.clientY, this._rect(), this.grid);
  }

  _emit(snapshot) {
    const state = snapshot || this.model.snapshot();
    if (typeof this.onChange === "function") this.onChange(state, { final: !this.model.draft });
  }

  _onPointerDown(event) {
    if (this.model.mode === "idle") return;
    const point = this._pointOf(event);
    if (!point) return;
    const handle = event.target.closest?.("[data-c5-vertex]");
    if (handle) {
      this._drag = { kind: "vertex", index: Number(handle.dataset.c5Vertex) };
      this.svg.setPointerCapture?.(event.pointerId);
      event.preventDefault();
      event.stopPropagation();
      return;
    }
    event.preventDefault();
    event.stopPropagation();
    if (this.model.mode === "rect") {
      this._drag = { kind: "rect" };
      this.svg.setPointerCapture?.(event.pointerId);
      this.model.beginRect(point);
    } else if (this.model.mode === "polygon") {
      const first = this.model.points[0];
      if (first && this.model.points.length >= 3) {
        const a = mmToUser(first, this.grid);
        const b = mmToUser(point, this.grid);
        const rect = this._rect();
        const scaleX = rect.width / this.grid.width;
        const scaleY = rect.height / this.grid.height;
        const distance = Math.hypot((a.x - b.x) * scaleX, (a.y - b.y) * scaleY);
        if (distance <= CLOSE_TOLERANCE_PX) {
          this._closePolygon();
          return;
        }
      }
      this.model.addVertex(point);
    }
    this._render();
    this._emit();
  }

  _onPointerMove(event) {
    if (!this._drag && !this.model.draft) return;
    const point = this._pointOf(event);
    if (!point) return;
    event.preventDefault?.();
    event.stopPropagation?.();
    if (this._drag?.kind === "rect") {
      this.model.updateRect(point);
    } else if (this._drag?.kind === "vertex") {
      this.model.moveVertex(this._drag.index, point);
    } else {
      return;
    }
    this._render();
    this._emit();
  }

  _onPointerUp(event) {
    if (this._drag?.kind === "rect") {
      this.model.endRect();
      this._drag = null;
      this._render();
      this._emit();
    } else if (this._drag?.kind === "vertex") {
      this._drag = null;
      this._render();
      this._emit();
    }
    this.svg.releasePointerCapture?.(event.pointerId);
  }

  _onDoubleClick(event) {
    if (this.model.mode !== "polygon" || this.model.points.length < 3) return;
    event.preventDefault();
    event.stopPropagation();
    this._closePolygon();
  }

  _onKeyDown(event) {
    if (this.model.mode !== "polygon") return;
    if (event.key === "Enter" && this.model.points.length >= 3) {
      event.preventDefault();
      this._closePolygon();
    } else if (event.key === "Escape") {
      this.model.clear();
      this.model.setMode("idle");
      this._render();
      this._emit();
    }
  }

  _closePolygon() {
    this.model.mode = "idle";
    this.model.kind = "POLYGON";
    this.model.revision += 1;
    this._render();
    this._emit();
  }

  _render() {
    if (!this.layer || !this.grid.width) return;
    const [fill, outline] = this.layer.children;
    const handles = this.layer.querySelector(".c5-region-handles");
    const ring = this.model.draft
      ? rectCorners(this.model.draft.anchor, this.model.draft.current)
      : this.model.points;
    if (!ring.length) {
      fill.setAttribute("points", "");
      outline.setAttribute("points", "");
      handles.replaceChildren();
      return;
    }
    const text = ring.map((point) => {
      const mapped = mmToUser(point, this.grid);
      return `${mapped.x},${mapped.y}`;
    }).join(" ");
    fill.setAttribute("points", text);
    outline.setAttribute("points", text);
    handles.replaceChildren();
    if (this.model.mode === "idle") {
      ring.forEach((point, index) => {
        const mapped = mmToUser(point, this.grid);
        const node = svgEl("circle", {
          cx: mapped.x, cy: mapped.y, r: 1.6,
          class: "c5-region-handle", "data-c5-vertex": index,
        });
        handles.append(node);
      });
    }
    this.layer.classList.toggle("is-drawing", this.model.mode !== "idle");
  }
}

export default RegionSelection;
