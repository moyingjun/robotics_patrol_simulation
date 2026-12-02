/* W2.67 UI prototype — camera demo renderer.
 *
 * These canvases are explicitly synthetic.  No frame here comes from Gazebo,
 * the robot or the W2.66 gateway.  They exist so the operator layout can be
 * judged; the HTML labels every camera as 演示画面 and this renderer stamps
 * “DEMO · 模拟画面” into the frame.
 *
 * The observation scene mirrors the W2.57/W2.64 semantics: a front-facing
 * rack with four slots, geometric ArUco-style marker plates (rule detection,
 * not a learned model), and an explicit 未检出 state instead of treating a
 * missing marker as empty.
 */
(function () {
  "use strict";

  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
  function rr(ctx, x, y, w, h, r) {
    const radius = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + radius, y);
    ctx.lineTo(x + w - radius, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + radius);
    ctx.lineTo(x + w, y + h - radius);
    ctx.quadraticCurveTo(x + w, y + h, x + w - radius, y + h);
    ctx.lineTo(x + radius, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - radius);
    ctx.lineTo(x, y + radius);
    ctx.quadraticCurveTo(x, y, x + radius, y);
    ctx.closePath();
  }

  function hashString(s) {
    let h = 2166136261;
    for (let i = 0; i < s.length; i += 1) {
      h ^= s.charCodeAt(i);
      h = Math.imul(h, 16777619);
    }
    return h >>> 0;
  }

  function markerBits(id) {
    const seed = (id * 2654435761) >>> 0;
    const bits = [];
    for (let i = 0; i < 16; i += 1) {
      bits.push(((seed >> (i % 32)) ^ (seed >>> (i + 3))) & 1);
    }
    return bits;
  }

  function drawMarkerPlate(ctx, x, y, size, id, alpha) {
    ctx.save();
    ctx.globalAlpha = alpha == null ? 1 : alpha;
    ctx.fillStyle = "#e9edf0";
    ctx.fillRect(x, y, size, size);
    const border = Math.max(1, size * 0.09);
    ctx.fillStyle = "#101418";
    ctx.fillRect(x + border, y + border, size - border * 2, size - border * 2);
    const inner = size - border * 2 - Math.max(2, size * 0.10) * 2;
    const ox = x + border + Math.max(2, size * 0.10);
    const oy = y + border + Math.max(2, size * 0.10);
    const bits = markerBits(id);
    const cell = inner / 4;
    for (let r = 0; r < 4; r += 1) {
      for (let c = 0; c < 4; c += 1) {
        if (bits[r * 4 + c]) {
          ctx.fillStyle = "#e9edf0";
          ctx.fillRect(ox + c * cell, oy + r * cell, cell + 0.3, cell + 0.3);
        }
      }
    }
    ctx.restore();
  }

  function drawVignette(ctx, w, h) {
    const g = ctx.createRadialGradient(w / 2, h / 2, Math.min(w, h) * 0.28, w / 2, h / 2, Math.max(w, h) * 0.75);
    g.addColorStop(0, "rgba(0,0,0,0)");
    g.addColorStop(1, "rgba(0,0,0,.48)");
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, w, h);
  }

  function drawNoise(ctx, w, h, seed) {
    ctx.save();
    ctx.globalAlpha = 0.032;
    let s = seed | 0;
    for (let i = 0; i < 70; i += 1) {
      s = (Math.imul(s, 1664525) + 1013904223) | 0;
      const x = ((s >>> 8) % 1000) / 1000 * w;
      s = (Math.imul(s, 1664525) + 1013904223) | 0;
      const y = ((s >>> 8) % 1000) / 1000 * h;
      ctx.fillStyle = i % 2 ? "#ffffff" : "#000000";
      ctx.fillRect(x, y, 1, 1);
    }
    ctx.restore();
  }

  class CameraView {
    constructor(canvas, options) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.scene = (options && options.scene) || "fpv";
      this.view = "front";
      this.stationId = "A1";
      this.slots = [];
      this.scenarioLabel = "演示";
      this.phase = 0;
      this.motion = { linear: 0, angular: 0 };
      this.fault = false;
      this.frame = 0;
      this.dpr = 1;
      this.w = 0;
      this.h = 0;
      this._lastDraw = 0;
      this._loop = this._loop.bind(this);
      this._observe();
      this.resize();
      requestAnimationFrame(this._loop);
    }

    _observe() {
      if (typeof ResizeObserver !== "undefined") {
        this._observer = new ResizeObserver(() => this.resize());
        this._observer.observe(this.canvas.parentElement);
      } else {
        window.addEventListener("resize", () => this.resize());
      }
    }

    resize() {
      const rect = this.canvas.parentElement.getBoundingClientRect();
      const w = Math.round(rect.width);
      const h = Math.round(rect.height);
      if (w < 10 || h < 10) return;
      this.w = w;
      this.h = h;
      this.dpr = Math.min(2, window.devicePixelRatio || 1);
      this.canvas.width = Math.round(w * this.dpr);
      this.canvas.height = Math.round(h * this.dpr);
      this.canvas.style.width = w + "px";
      this.canvas.style.height = h + "px";
    }

    setObservation(stationId, slots, scenarioLabel) {
      this.stationId = stationId;
      this.slots = slots ? slots.slice(0, 4) : [];
      this.scenarioLabel = scenarioLabel || "演示";
    }

    setView(view) {
      this.view = view === "rear" ? "rear" : "front";
    }

    setMotion(linear, angular) {
      this.motion.linear = linear || 0;
      this.motion.angular = angular || 0;
    }

    setFault(on) { this.fault = !!on; }

    _loop(ts) {
      requestAnimationFrame(this._loop);
      if (!this.w || !this.h || this.canvas.offsetParent === null) return;
      if (ts - this._lastDraw < 33) return;
      this._lastDraw = ts;
      this.frame += 1;
      this.phase += 0.02 + Math.min(0.08, Math.abs(this.motion.linear) * 0.09);
      if (this.scene === "observation") this._drawObservation(ts);
      else this._drawFpv(ts);
    }

    _drawObservation(ts) {
      const ctx = this.ctx;
      const w = this.w;
      const h = this.h;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      // warehouse back wall + ceiling
      const bg = ctx.createLinearGradient(0, 0, 0, h);
      bg.addColorStop(0, "#1a232b");
      bg.addColorStop(0.45, "#121a20");
      bg.addColorStop(1, "#080d11");
      ctx.fillStyle = bg;
      ctx.fillRect(0, 0, w, h);
      // distant aisle glow
      const glow = ctx.createRadialGradient(w * 0.5, h * 0.18, 4, w * 0.5, h * 0.18, w * 0.7);
      glow.addColorStop(0, "rgba(215,228,238,.20)");
      glow.addColorStop(1, "rgba(215,228,238,0)");
      ctx.fillStyle = glow;
      ctx.fillRect(0, 0, w, h);
      // floor
      const floor = ctx.createLinearGradient(0, h * 0.80, 0, h);
      floor.addColorStop(0, "#202a31");
      floor.addColorStop(1, "#0d1318");
      ctx.fillStyle = floor;
      ctx.fillRect(0, h * 0.80, w, h * 0.20);
      // faint floor lane
      ctx.strokeStyle = "rgba(220,200,140,.14)";
      ctx.lineWidth = Math.max(2, w * 0.006);
      ctx.beginPath();
      ctx.moveTo(w * 0.1, h);
      ctx.lineTo(w * 0.34, h * 0.80);
      ctx.moveTo(w * 0.9, h);
      ctx.lineTo(w * 0.66, h * 0.80);
      ctx.stroke();

      const shelf = {
        x: w * 0.06,
        y: h * 0.16,
        w: w * 0.88,
        h: h * 0.70
      };
      // frame shadow
      ctx.save();
      ctx.shadowColor = "rgba(0,0,0,.65)";
      ctx.shadowBlur = 22;
      ctx.fillStyle = "#293640";
      ctx.fillRect(shelf.x, shelf.y, shelf.w, shelf.h);
      ctx.restore();
      // posts
      const posts = [shelf.x, shelf.x + shelf.w * 0.5, shelf.x + shelf.w];
      posts.forEach((px, i) => {
        const postW = Math.max(5, w * 0.012);
        const g = ctx.createLinearGradient(px, 0, px + postW, 0);
        g.addColorStop(0, i === 1 ? "#5c6c77" : "#475762");
        g.addColorStop(0.55, "#33434d");
        g.addColorStop(1, "#1e2a32");
        ctx.fillStyle = g;
        ctx.fillRect(px - postW / 2, shelf.y - h * 0.015, postW, shelf.h + h * 0.03);
      });
      // beams
      const levels = [shelf.y, shelf.y + shelf.h * 0.48, shelf.y + shelf.h];
      levels.forEach((ly, i) => {
        const beamH = Math.max(5, h * 0.016);
        const g = ctx.createLinearGradient(0, ly, 0, ly + beamH);
        g.addColorStop(0, i === 0 ? "#6c7d88" : "#55666f");
        g.addColorStop(1, "#26343d");
        ctx.fillStyle = g;
        ctx.fillRect(shelf.x - w * 0.008, ly - beamH / 2, shelf.w + w * 0.016, beamH);
      });
      // side panels
      ctx.fillStyle = "rgba(20,30,37,.75)";
      ctx.fillRect(shelf.x, shelf.y, w * 0.012, shelf.h);
      ctx.fillRect(shelf.x + shelf.w - w * 0.012, shelf.y, w * 0.012, shelf.h);

      const slotW = shelf.w * 0.5 - w * 0.02;
      const slotH = shelf.h * 0.48 - h * 0.035;
      const slots = this.slots.length ? this.slots : [
        { id: "A1-L1-C1", state: "occupied", bin: "BIN-101", marker: 20 },
        { id: "A1-L1-C2", state: "empty", bin: null, marker: null },
        { id: "A1-L2-C1", state: "occupied", bin: "BIN-102", marker: 21 },
        { id: "A1-L2-C2", state: "occupied", bin: "BIN-103", marker: 22 }
      ];
      const positions = [
        { x: shelf.x + w * 0.028, y: shelf.y + h * 0.035 },
        { x: shelf.x + shelf.w * 0.5 + w * 0.014, y: shelf.y + h * 0.035 },
        { x: shelf.x + w * 0.028, y: shelf.y + shelf.h * 0.48 + h * 0.024 },
        { x: shelf.x + shelf.w * 0.5 + w * 0.014, y: shelf.y + shelf.h * 0.48 + h * 0.024 }
      ];
      slots.forEach((slot, i) => {
        const pos = positions[i];
        this._drawSlot(ctx, pos.x, pos.y, slotW, slotH, slot, i, ts);
      });

      // scanner line
      const scanY = shelf.y + ((ts / 26) % (shelf.h * 0.98));
      const scanGrad = ctx.createLinearGradient(0, scanY - 10, 0, scanY + 10);
      scanGrad.addColorStop(0, "rgba(67,201,193,0)");
      scanGrad.addColorStop(0.5, "rgba(67,201,193,.09)");
      scanGrad.addColorStop(1, "rgba(67,201,193,0)");
      ctx.fillStyle = scanGrad;
      ctx.fillRect(shelf.x, scanY - 10, shelf.w, 20);
      // centre reticle
      ctx.strokeStyle = "rgba(230,242,248,.24)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(w / 2 - 12, h / 2); ctx.lineTo(w / 2 - 4, h / 2);
      ctx.moveTo(w / 2 + 4, h / 2); ctx.lineTo(w / 2 + 12, h / 2);
      ctx.moveTo(w / 2, h / 2 - 12); ctx.lineTo(w / 2, h / 2 - 4);
      ctx.moveTo(w / 2, h / 2 + 4); ctx.lineTo(w / 2, h / 2 + 12);
      ctx.stroke();

      drawVignette(ctx, w, h);
      drawNoise(ctx, w, h, this.frame * 17 + 3);
      this._stamp(w, h, "观察相机");
    }

    _drawSlot(ctx, x, y, w, h, slot, index, ts) {
      // cubby interior
      const inner = ctx.createLinearGradient(0, y, 0, y + h);
      inner.addColorStop(0, "#111a20");
      inner.addColorStop(1, "#0a1015");
      ctx.fillStyle = inner;
      ctx.fillRect(x, y, w, h);
      ctx.strokeStyle = "rgba(130,155,170,.16)";
      ctx.lineWidth = 1;
      ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);
      // back wall ribs
      ctx.strokeStyle = "rgba(150,175,190,.07)";
      for (let i = 1; i < 4; i += 1) {
        ctx.beginPath();
        ctx.moveTo(x + (w / 4) * i, y);
        ctx.lineTo(x + (w / 4) * i, y + h);
        ctx.stroke();
      }

      const state = slot.state || "unknown";
      const boxPad = w * 0.14;
      const boxX = x + boxPad;
      const boxW = w - boxPad * 2;
      const boxH = h * 0.64;
      const boxY = y + h - boxH - h * 0.08;
      const decoded = state !== "unknown" && slot.marker != null;
      const markerId = slot.marker != null ? slot.marker : (10 + index);

      if (state === "occupied" || (state === "unknown" && slot.bin)) {
        // plastic bin
        const binGrad = ctx.createLinearGradient(boxX, boxY, boxX, boxY + boxH);
        if (state === "unknown") {
          binGrad.addColorStop(0, "#3a444a");
          binGrad.addColorStop(1, "#222b30");
        } else {
          binGrad.addColorStop(0, "#46606f");
          binGrad.addColorStop(0.5, "#344c59");
          binGrad.addColorStop(1, "#22343e");
        }
        ctx.fillStyle = binGrad;
        rr(ctx, boxX, boxY, boxW, boxH, 3);
        ctx.fill();
        ctx.strokeStyle = "rgba(160,190,205,.25)";
        ctx.stroke();
        // bin lid rim
        ctx.fillStyle = "rgba(210,228,238,.12)";
        ctx.fillRect(boxX + 3, boxY + 3, boxW - 6, Math.max(2, boxH * 0.055));
        // label stripe
        ctx.fillStyle = "rgba(230,238,244,.10)";
        ctx.fillRect(boxX + boxW * 0.08, boxY + boxH * 0.68, boxW * 0.36, Math.max(2, boxH * 0.09));
        // marker plate on bin front
        const plate = Math.min(boxW * 0.34, boxH * 0.48);
        const px = boxX + boxW * 0.54;
        const py = boxY + boxH * 0.20;
        if (state === "unknown" && !slot.marker) {
          ctx.fillStyle = "rgba(8,12,15,.55)";
          rr(ctx, px - 4, py - 4, plate + 8, plate + 8, 2);
          ctx.fill();
        } else {
          drawMarkerPlate(ctx, px, py, plate, markerId, state === "unknown" ? 0.55 : 1);
        }
        if (state === "unknown") {
          // occlusion cloth
          ctx.save();
          ctx.globalAlpha = 0.88;
          ctx.fillStyle = "#1e272c";
          ctx.beginPath();
          ctx.moveTo(px - 8, py + plate * 0.35);
          ctx.lineTo(px + plate + 10, py - 6);
          ctx.lineTo(px + plate + 6, py + plate + 8);
          ctx.lineTo(px - 4, py + plate + 3);
          ctx.closePath();
          ctx.fill();
          ctx.restore();
        }
      } else if (state === "empty") {
        // empty cubby: slot sign on back wall
        const plate = Math.min(w * 0.20, h * 0.34);
        const px = x + w * 0.5 - plate / 2;
        const py = y + h * 0.16;
        ctx.fillStyle = "#202b32";
        ctx.fillRect(x + w * 0.34, y + h * 0.12, w * 0.32, plate + h * 0.10);
        drawMarkerPlate(ctx, px, py, plate, index % 4, 0.92);
        ctx.strokeStyle = "rgba(160,180,190,.18)";
        ctx.strokeRect(x + w * 0.34 + 0.5, y + h * 0.12 + 0.5, w * 0.32 - 1, plate + h * 0.10 - 1);
      } else {
        // unknown with no bin: empty rack + covered sign
        const plate = Math.min(w * 0.20, h * 0.34);
        const px = x + w * 0.5 - plate / 2;
        const py = y + h * 0.16;
        drawMarkerPlate(ctx, px, py, plate, 10 + index, 0.28);
        ctx.fillStyle = "rgba(24,31,35,.86)";
        ctx.beginPath();
        ctx.moveTo(px - 5, py + 3);
        ctx.lineTo(px + plate + 5, py - 2);
        ctx.lineTo(px + plate + 2, py + plate + 4);
        ctx.lineTo(px - 2, py + plate - 2);
        ctx.closePath();
        ctx.fill();
      }

      // detection overlay
      const label = state === "occupied"
        ? (slot.bin || "货箱") + " · 占用"
        : (state === "empty" ? "空位标牌 · 空置" : "未检出 · 状态未知");
      const color = decoded ? "rgba(67,201,193,.9)" : "rgba(240,178,63,.9)";
      const bx = x + w * 0.10;
      const by = y + h * 0.10;
      const bw = w * 0.80;
      const bh = h * 0.80;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.3;
      ctx.setLineDash(decoded ? [] : [4, 3]);
      const corner = 9;
      ctx.beginPath();
      // four corners only
      ctx.moveTo(bx, by + corner); ctx.lineTo(bx, by); ctx.lineTo(bx + corner, by);
      ctx.moveTo(bx + bw - corner, by); ctx.lineTo(bx + bw, by); ctx.lineTo(bx + bw, by + corner);
      ctx.moveTo(bx + bw, by + bh - corner); ctx.lineTo(bx + bw, by + bh); ctx.lineTo(bx + bw - corner, by + bh);
      ctx.moveTo(bx + corner, by + bh); ctx.lineTo(bx, by + bh); ctx.lineTo(bx, by + bh - corner);
      ctx.stroke();
      ctx.setLineDash([]);
      // text plate
      const text = label + (decoded ? "  ·  " + (slot.marker != null ? "ID " + slot.marker : "SIGN") : "");
      ctx.font = "500 9px 'Microsoft YaHei UI', sans-serif";
      const tw = ctx.measureText(text).width;
      const plateW = Math.min(bw, tw + 10);
      const plateH = 14;
      const pxx = bx;
      const pyy = Math.max(y + 2, by - plateH - 2);
      ctx.fillStyle = "rgba(6,12,16,.84)";
      ctx.fillRect(pxx, pyy, plateW, plateH);
      ctx.fillStyle = color;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(text, pxx + 5, pyy + plateH / 2 + 0.5);
      // decoded quality cue: side_px (ArUco rule detection, no confidence)
      if (decoded && this.scene === "observation") {
        const q = 46 + ((hashString(slot.id) % 23));
        ctx.font = "8px 'Bahnschrift', Consolas, monospace";
        ctx.fillStyle = "rgba(160,215,210,.62)";
        ctx.fillText("side " + q + " px", bx + 2, by + bh - 5);
      }
      ctx.restore();
      void ts;
    }

    _drawFpv(ts) {
      const ctx = this.ctx;
      const w = this.w;
      const h = this.h;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      const rear = this.view === "rear";
      ctx.save();
      if (rear) {
        ctx.translate(w, 0);
        ctx.scale(-1, 1);
      }
      const sway = Math.sin(this.phase) * w * 0.006 + this.motion.angular * w * 0.012;
      const vp = { x: w * 0.50 + sway, y: h * 0.40 + Math.cos(this.phase * 1.3) * h * 0.004 };
      // sky/ceiling
      const sky = ctx.createLinearGradient(0, 0, 0, vp.y);
      sky.addColorStop(0, "#0c1318");
      sky.addColorStop(0.55, "#1a242b");
      sky.addColorStop(1, "#26323a");
      ctx.fillStyle = sky;
      ctx.fillRect(0, 0, w, vp.y + 2);
      // floor
      const floor = ctx.createLinearGradient(0, vp.y, 0, h);
      floor.addColorStop(0, "#26323a");
      floor.addColorStop(0.35, "#1c272e");
      floor.addColorStop(1, "#0b1115");
      ctx.fillStyle = floor;
      ctx.fillRect(0, vp.y, w, h - vp.y);
      // aisle end door
      const doorW = w * 0.13;
      const doorH = h * 0.30;
      ctx.fillStyle = "rgba(110,150,168,.10)";
      ctx.fillRect(vp.x - doorW / 2, vp.y - doorH * 0.55, doorW, doorH);
      ctx.strokeStyle = "rgba(160,200,215,.15)";
      ctx.strokeRect(vp.x - doorW / 2, vp.y - doorH * 0.55, doorW, doorH);

      // overhead lights
      for (let i = 0; i < 4; i += 1) {
        const t = 0.16 + i * 0.22;
        const s = 1 / (1 + t * 2.4);
        const lx = vp.x + (w * 0.5 - vp.x) * s;
        const ly = vp.y - h * 0.34 * s;
        const lw = w * 0.30 * s;
        const lh = Math.max(2, h * 0.018 * s);
        const g = ctx.createRadialGradient(lx, ly, 0, lx, ly, lw * 0.8);
        g.addColorStop(0, "rgba(235,245,250,.26)");
        g.addColorStop(1, "rgba(235,245,250,0)");
        ctx.fillStyle = g;
        ctx.fillRect(lx - lw * 0.8, ly - lw * 0.5, lw * 1.6, lw);
        ctx.fillStyle = "rgba(232,244,250,.72)";
        ctx.fillRect(lx - lw / 2, ly, lw, lh);
      }

      this._drawRackSide(ctx, vp, w, h, "left", ts);
      this._drawRackSide(ctx, vp, w, h, "right", ts);

      // floor lane markings + light pools
      const laneColor = "rgba(230,205,140,.20)";
      ctx.strokeStyle = laneColor;
      ctx.lineWidth = Math.max(1.2, w * 0.003);
      [-0.20, 0.20].forEach((off) => {
        ctx.beginPath();
        ctx.moveTo(vp.x + w * off * 0.25, vp.y);
        ctx.lineTo(vp.x + w * off * 2.4, h);
        ctx.stroke();
      });
      for (let i = 0; i < 4; i += 1) {
        const t = 0.18 + i * 0.22;
        const y = vp.y + (h - vp.y) * (1 / (1 + t * 2.6));
        const alpha = 0.04 * (1 - t);
        ctx.fillStyle = "rgba(235,245,250," + alpha.toFixed(3) + ")";
        ctx.fillRect(w * 0.18, y, w * 0.64, Math.max(1, h * 0.012));
      }

      // motion speed streak at bottom
      if (Math.abs(this.motion.linear) > 0.01) {
        const speed = clamp(Math.abs(this.motion.linear) / 0.45, 0, 1);
        ctx.strokeStyle = "rgba(220,238,246," + (0.10 + speed * 0.12).toFixed(3) + ")";
        ctx.lineWidth = 1;
        for (let i = 0; i < 6; i += 1) {
          const y = h * (0.62 + i * 0.06);
          ctx.beginPath();
          ctx.moveTo(w * 0.24, y);
          ctx.lineTo(w * 0.24 - w * 0.04 * speed, y + h * 0.012);
          ctx.stroke();
        }
      }
      ctx.restore();

      // reticle (not mirrored)
      ctx.strokeStyle = "rgba(220,240,246,.25)";
      ctx.lineWidth = 1;
      const cx = w / 2;
      const cy = h / 2;
      ctx.beginPath();
      ctx.moveTo(cx - 14, cy); ctx.lineTo(cx - 5, cy);
      ctx.moveTo(cx + 5, cy); ctx.lineTo(cx + 14, cy);
      ctx.moveTo(cx, cy - 14); ctx.lineTo(cx, cy - 5);
      ctx.moveTo(cx, cy + 5); ctx.lineTo(cx, cy + 14);
      ctx.stroke();

      if (this.fault) this._drawFault(ctx, w, h, ts);
      drawVignette(ctx, w, h);
      drawNoise(ctx, w, h, this.frame * 13 + 7);
      this._stamp(w, h, rear ? "后视相机" : "前视相机");
    }

    _drawRackSide(ctx, vp, w, h, side, ts) {
      const dir = side === "left" ? -1 : 1;
      const innerNearX = vp.x + dir * w * 0.19;
      const innerFarX = vp.x + dir * w * 0.045;
      const outerNearX = side === "left" ? -w * 0.18 : w * 1.18;
      const outerFarX = vp.x + dir * w * 0.13;
      const topNearY = -h * 0.10;
      const topFarY = vp.y - h * 0.20;
      const bottomNearY = h * 1.10;
      const bottomFarY = h * 0.86;

      ctx.save();
      // rack body mass
      ctx.fillStyle = side === "left" ? "rgba(20,30,37,.92)" : "rgba(16,25,31,.94)";
      ctx.beginPath();
      ctx.moveTo(outerNearX, topNearY);
      ctx.lineTo(outerFarX, topFarY);
      ctx.lineTo(outerFarX, bottomFarY);
      ctx.lineTo(outerNearX, bottomNearY);
      ctx.closePath();
      ctx.fill();

      // rack face at aisle edge
      const face = ctx.createLinearGradient(innerNearX, 0, innerFarX, 0);
      face.addColorStop(0, "#31424d");
      face.addColorStop(1, "#1c2830");
      ctx.fillStyle = face;
      ctx.beginPath();
      ctx.moveTo(innerNearX, topNearY);
      ctx.lineTo(innerFarX, topFarY);
      ctx.lineTo(innerFarX, bottomFarY);
      ctx.lineTo(innerNearX, bottomNearY);
      ctx.closePath();
      ctx.fill();

      // levels and bins
      for (let depth = 0; depth < 3; depth += 1) {
        const t0 = depth * 0.30;
        const t1 = t0 + 0.30;
        const s0 = 1 / (1 + t0 * 2.3);
        const s1 = 1 / (1 + t1 * 2.3);
        const x0 = vp.x + (innerNearX - vp.x) * s0;
        const x1 = vp.x + (innerNearX - vp.x) * s1;
        const top0 = vp.y + (topNearY - vp.y) * s0;
        const top1 = vp.y + (topNearY - vp.y) * s1;
        const bot0 = vp.y + (bottomNearY - vp.y) * s0;
        const bot1 = vp.y + (bottomNearY - vp.y) * s1;
        // vertical posts
        ctx.strokeStyle = "rgba(120,145,158,.34)";
        ctx.lineWidth = Math.max(1, w * 0.004 * s0);
        ctx.beginPath();
        ctx.moveTo(x0, top0);
        ctx.lineTo(x0, bot0);
        ctx.stroke();
        // horizontal beams
        [0, 0.34, 0.66, 1].forEach((level) => {
          const y0 = top0 + (bot0 - top0) * level;
          const y1 = top1 + (bot1 - top1) * level;
          ctx.strokeStyle = level === 0.34 || level === 0.66
            ? "rgba(190,190,170,.20)" : "rgba(120,145,158,.30)";
          ctx.beginPath();
          ctx.moveTo(x0, y0);
          ctx.lineTo(x1, y1);
          ctx.stroke();
        });
        // bins on two levels
        if (depth < 2) {
          for (let row = 0; row < 2; row += 1) {
            const l0 = 0.06 + row * 0.33;
            const l1 = l0 + 0.28;
            const yTop0 = top0 + (bot0 - top0) * l0;
            const yTop1 = top1 + (bot1 - top1) * l0;
            const yBot0 = top0 + (bot0 - top0) * l1;
            const yBot1 = top1 + (bot1 - top1) * l1;
            const bx0 = x0 + (x1 - x0) * 0.18;
            const bx1 = x1 + (x0 - x1) * 0.18;
            ctx.fillStyle = row === 0 ? "rgba(58,79,92,.92)" : "rgba(47,66,78,.92)";
            ctx.beginPath();
            ctx.moveTo(bx0, yTop0);
            ctx.lineTo(bx1, yTop1);
            ctx.lineTo(bx1, yBot1);
            ctx.lineTo(bx0, yBot0);
            ctx.closePath();
            ctx.fill();
            ctx.strokeStyle = "rgba(160,190,205,.14)";
            ctx.stroke();
            // marker plate
            const mx = bx0 + (bx1 - bx0) * 0.62;
            const my = yTop0 + (yBot0 - yTop0) * 0.26;
            const size = Math.max(2, Math.abs(bx1 - bx0) * 0.34);
            if (depth === 0) {
              drawMarkerPlate(ctx, mx, my, size, 20 + row + (side === "left" ? 0 : 4), 0.9);
            } else {
              ctx.fillStyle = "rgba(228,235,238,.64)";
              ctx.fillRect(mx, my, size, size);
            }
          }
        }
      }
      ctx.restore();
      void ts;
    }

    _drawFault(ctx, w, h, ts) {
      ctx.save();
      ctx.fillStyle = "rgba(120,30,30,.08)";
      ctx.fillRect(0, 0, w, h);
      for (let i = 0; i < 5; i += 1) {
        const y = ((ts / 7 + i * 53) % h);
        ctx.fillStyle = "rgba(229,99,99," + (0.03 + (i % 2) * 0.02) + ")";
        ctx.fillRect(0, y, w, 1 + (i % 3));
      }
      ctx.strokeStyle = "rgba(229,99,99,.4)";
      ctx.lineWidth = 1;
      ctx.strokeRect(w * 0.18, h * 0.30, w * 0.64, h * 0.40);
      ctx.fillStyle = "rgba(255,190,190,.85)";
      ctx.font = "600 10px 'Microsoft YaHei UI', sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("定位异常 · 画面仅用于演示", w / 2, h * 0.30 - 8);
      ctx.restore();
    }

    _stamp(w, h, label) {
      const ctx = this.ctx;
      ctx.save();
      ctx.font = "8px 'Bahnschrift', Consolas, monospace";
      ctx.fillStyle = "rgba(220,235,242,.42)";
      ctx.textAlign = "left";
      ctx.textBaseline = "bottom";
      ctx.fillText("DEMO · 模拟画面 · NOT A REAL CAMERA", 10, h - 8);
      ctx.textAlign = "right";
      ctx.fillStyle = "rgba(220,235,242,.34)";
      ctx.fillText(label + " · " + this.scenarioLabel + " · FRAME " + String(this.frame % 10000).padStart(4, "0"), w - 10, h - 8);
      ctx.restore();
    }
  }

  window.W267Camera = { CameraView };
})();
