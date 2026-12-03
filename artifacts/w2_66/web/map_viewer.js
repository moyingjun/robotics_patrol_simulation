/*
 * W2.66 A2 read-only map viewer.
 *
 * This file mirrors src/w266_map_contract.py.  It never invents width,
 * height, resolution or origin; every value comes from /api/map/meta (or a
 * locally selected meta JSON).  It does not send navigation goals.
 */
(function () {
  "use strict";

  var FREE_RGB = [248, 248, 248];
  var UNKNOWN_RGB = [150, 160, 175];
  var OCCUPIED_RGB = [20, 20, 20];

  function finite(value, name) {
    var number = Number(value);
    if (!isFinite(number)) {
      throw new Error(name + " must be finite, got " + value);
    }
    return number;
  }

  function validateMeta(meta) {
    if (!meta || typeof meta !== "object") {
      throw new Error("metadata is not an object");
    }
    var width = Number(meta.width);
    var height = Number(meta.height);
    var resolution = Number(meta.resolution);
    if (!isFinite(width) || width <= 0 || Math.floor(width) !== width) {
      throw new Error("width must be a positive int");
    }
    if (!isFinite(height) || height <= 0 || Math.floor(height) !== height) {
      throw new Error("height must be a positive int");
    }
    if (!isFinite(resolution) || resolution <= 0) {
      throw new Error("resolution must be > 0");
    }
    if (!Array.isArray(meta.origin) || meta.origin.length !== 3) {
      throw new Error("origin must have exactly 3 elements");
    }
    finite(meta.origin[0], "origin[0]");
    finite(meta.origin[1], "origin[1]");
    finite(meta.origin[2], "origin[2]");
    return meta;
  }

  function mapToGrid(meta, x, y) {
    validateMeta(meta);
    var yaw = Number(meta.origin[2]);
    var c = Math.cos(yaw);
    var s = Math.sin(yaw);
    var dx = finite(x, "x") - Number(meta.origin[0]);
    var dy = finite(y, "y") - Number(meta.origin[1]);
    return { gx: c * dx + s * dy, gy: -s * dx + c * dy };
  }

  function gridToMap(meta, gx, gy) {
    validateMeta(meta);
    var yaw = Number(meta.origin[2]);
    var c = Math.cos(yaw);
    var s = Math.sin(yaw);
    return {
      x: Number(meta.origin[0]) + c * finite(gx, "gx") - s * finite(gy, "gy"),
      y: Number(meta.origin[1]) + s * gx + c * gy,
    };
  }

  function mapToDisplay(meta, x, y) {
    var grid = mapToGrid(meta, x, y);
    return {
      u: grid.gx / Number(meta.resolution),
      v: Number(meta.height) - grid.gy / Number(meta.resolution),
    };
  }

  function displayToMap(meta, u, v) {
    validateMeta(meta);
    var uu = finite(u, "u");
    var vv = finite(v, "v");
    if (uu < 0 || uu > Number(meta.width) || vv < 0 || vv > Number(meta.height)) {
      throw new Error("display point outside image: " + uu + "," + vv);
    }
    var gx = uu * Number(meta.resolution);
    var gy = (Number(meta.height) - vv) * Number(meta.resolution);
    return gridToMap(meta, gx, gy);
  }

  function displayCellToMap(meta, uCell, vCell) {
    var w = Number(meta.width);
    var h = Number(meta.height);
    if (uCell < 0 || uCell >= w || vCell < 0 || vCell >= h) {
      throw new Error("display cell outside image: " + uCell + "," + vCell);
    }
    var point = displayToMap(meta, uCell + 0.5, vCell + 0.5);
    point.displayCell = [uCell, vCell];
    point.mapCell = [uCell, h - 1 - vCell];
    return point;
  }

  function mapCellToDisplayCell(meta, i, j) {
    var w = Number(meta.width);
    var h = Number(meta.height);
    if (i < 0 || i >= w || j < 0 || j >= h) {
      throw new Error("map cell outside image: " + i + "," + j);
    }
    return [i, h - 1 - j];
  }

  function setupCanvas(canvas, meta) {
    var rect = canvas.getBoundingClientRect();
    var dpr = window.devicePixelRatio || 1;
    var cssWidth = Math.max(1, rect.width);
    var cssHeight = Math.max(1, rect.height);
    canvas.width = Math.round(cssWidth * dpr);
    canvas.height = Math.round(cssHeight * dpr);
    var scale = Math.min(cssWidth / Number(meta.width), cssHeight / Number(meta.height));
    var drawWidth = Number(meta.width) * scale;
    var drawHeight = Number(meta.height) * scale;
    return {
      dpr: dpr,
      cssWidth: cssWidth,
      cssHeight: cssHeight,
      scale: scale,
      dx: (cssWidth - drawWidth) / 2,
      dy: (cssHeight - drawHeight) / 2,
      drawWidth: drawWidth,
      drawHeight: drawHeight
    };
  }

  function eventToDisplay(canvas, meta, event) {
    var view = setupCanvas(canvas, meta);
    var rect = canvas.getBoundingClientRect();
    var u = (event.clientX - rect.left - view.dx) / view.scale;
    var v = (event.clientY - rect.top - view.dy) / view.scale;
    if (u < 0 || u >= Number(meta.width) || v < 0 || v >= Number(meta.height)) {
      return null;
    }
    return { u: u, v: v, view: view };
  }

  function draw(canvas, meta, image, markers) {
    validateMeta(meta);
    var view = setupCanvas(canvas, meta);
    var ctx = canvas.getContext("2d");
    ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
    ctx.clearRect(0, 0, view.cssWidth, view.cssHeight);
    ctx.imageSmoothingEnabled = false;
    if (image) {
      ctx.drawImage(image, view.dx, view.dy, view.drawWidth, view.drawHeight);
    }
    ctx.strokeStyle = "rgba(255,255,255,0.35)";
    ctx.lineWidth = 1;
    ctx.strokeRect(view.dx + 0.5, view.dy + 0.5, view.drawWidth - 1, view.drawHeight - 1);

    (markers || []).forEach(function (marker) {
      var p = mapToDisplay(meta, marker.x, marker.y);
      var px = view.dx + p.u * view.scale;
      var py = view.dy + p.v * view.scale;
      ctx.beginPath();
      ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fillStyle = "#ffcc00";
      ctx.fill();
      ctx.strokeStyle = "#1a1a1a";
      ctx.lineWidth = 1.5;
      ctx.stroke();
    });
    return view;
  }

  function classColor(className) {
    if (className === "FREE") return FREE_RGB;
    if (className === "UNKNOWN") return UNKNOWN_RGB;
    return OCCUPIED_RGB;
  }

  function setStatus(text, isError) {
    var el = document.getElementById("status");
    if (!el) return;
    el.textContent = text;
    el.className = isError ? "status error" : "status";
  }

  function setDetails(meta, extra) {
    var el = document.getElementById("details");
    if (!el) return;
    var lines = [
      "map_id: " + (meta.map_id || "(missing)"),
      "frame: " + (meta.frame_id || "(missing)"),
      "size: " + meta.width + " x " + meta.height,
      "resolution: " + meta.resolution + " m/cell",
      "origin: [" + meta.origin.map(function (v) { return Number(v).toFixed(3); }).join(", ") + "]",
      "stamp_ns: " + (meta.stamp_ns == null ? "(missing)" : meta.stamp_ns)
    ];
    if (extra) lines.push(extra);
    el.textContent = lines.join("\n");
  }

  function fetchJSON(url) {
    return fetch(url, { cache: "no-store" }).then(function (response) {
      if (!response.ok) throw new Error(url + " -> HTTP " + response.status);
      return response.json();
    });
  }

  function loadImage(url) {
    return new Promise(function (resolve, reject) {
      var image = new Image();
      image.onload = function () { resolve(image); };
      image.onerror = function () { reject(new Error("failed to load " + url)); };
      image.src = url;
    });
  }

  function readFileText(file) {
    return new Promise(function (resolve, reject) {
      var reader = new FileReader();
      reader.onload = function () { resolve(reader.result); };
      reader.onerror = function () { reject(reader.error || new Error("read failed")); };
      reader.readAsText(file);
    });
  }

  function readFileURL(file) {
    return URL.createObjectURL(file);
  }

  function boot() {
    var canvas = document.getElementById("map");
    if (!canvas) return null;
    var state = {
      meta: null,
      image: null,
      metaURL: null,
      pngURL: null,
      markers: [],
      localMeta: null,
      localImage: null,
      lastMapID: null
    };
    var params = new URLSearchParams(window.location.search);
    state.metaURL = params.get("meta") || "/api/map/meta";
    state.pngURL = params.get("png") || "/api/map.png";

    function redraw(extra) {
      if (!state.meta) return;
      draw(canvas, state.meta, state.localImage || state.image, state.markers);
      setDetails(state.meta, extra);
    }

    function applyMeta(meta) {
      validateMeta(meta);
      state.meta = meta;
      state.lastMapID = meta.map_id || null;
      setStatus("已加载 " + meta.width + "x" + meta.height + " 地图；只读，不发送导航目标");
      redraw();
    }

    function loadFromAPI() {
      setStatus("读取 " + state.metaURL + " ...");
      Promise.all([fetchJSON(state.metaURL), loadImage(state.pngURL)])
        .then(function (values) {
          state.localImage = null;
          state.image = values[1];
          applyMeta(values[0]);
        })
        .catch(function (error) {
          setStatus("无法读取 API：" + error.message + "；请用下方文件选择器加载 meta JSON 与 PNG。", true);
        });
    }

    function poll() {
      if (state.localMeta) return;
      if (!state.metaURL || state.metaURL.indexOf("/api/") !== 0) return;
      fetchJSON(state.metaURL)
        .then(function (meta) {
          validateMeta(meta);
          if (meta.map_id !== state.lastMapID) {
            setStatus("检测到地图版本变化，重新加载 ...");
            return Promise.all([loadImage(state.pngURL), Promise.resolve(meta)]);
          }
          return null;
        })
        .then(function (values) {
          if (!values) return;
          state.image = values[0];
          applyMeta(values[1]);
        })
        .catch(function (error) {
          setStatus("地图轮询失败：" + error.message, true);
        });
    }

    canvas.addEventListener("mousemove", function (event) {
      if (!state.meta || !state.localImage && !state.image) return;
      var hit = eventToDisplay(canvas, state.meta, event);
      if (!hit) {
        setDetails(state.meta);
        return;
      }
      var uCell = Math.floor(hit.u);
      var vCell = Math.floor(hit.v);
      var point = displayCellToMap(state.meta, uCell, vCell);
      setDetails(
        state.meta,
        "cursor display: (" + hit.u.toFixed(2) + ", " + hit.v.toFixed(2) + ")\n" +
        "cursor map: (" + point.x.toFixed(3) + ", " + point.y.toFixed(3) + ")\n" +
        "display cell: (" + uCell + ", " + vCell + ")  map cell: (" +
        point.mapCell[0] + ", " + point.mapCell[1] + ")"
      );
    });

    canvas.addEventListener("click", function (event) {
      if (!state.meta) return;
      var hit = eventToDisplay(canvas, state.meta, event);
      if (!hit) return;
      var uCell = Math.floor(hit.u);
      var vCell = Math.floor(hit.v);
      var point = displayCellToMap(state.meta, uCell, vCell);
      state.markers.push({ x: point.x, y: point.y });
      if (state.markers.length > 20) state.markers.shift();
      redraw(
        "clicked map: (" + point.x.toFixed(3) + ", " + point.y.toFixed(3) + ")\n" +
        "clicked cell: (" + point.mapCell[0] + ", " + point.mapCell[1] + ")\n" +
        "本页只读；点击不会发送 NavigateToPose。"
      );
    });

    var reload = document.getElementById("reload");
    if (reload) reload.addEventListener("click", loadFromAPI);

    var metaFile = document.getElementById("metaFile");
    var pngFile = document.getElementById("pngFile");
    function applyLocal() {
      if (!state.localMeta || !state.localImage) return;
      applyMeta(state.localMeta);
      setStatus("已加载本地 meta + PNG；只读，不发送导航目标");
    }
    if (metaFile) {
      metaFile.addEventListener("change", function () {
        var file = metaFile.files && metaFile.files[0];
        if (!file) return;
        readFileText(file).then(function (text) {
          state.localMeta = validateMeta(JSON.parse(text));
          applyLocal();
        }).catch(function (error) {
          setStatus("meta JSON 读取失败：" + error.message, true);
        });
      });
    }
    if (pngFile) {
      pngFile.addEventListener("change", function () {
        var file = pngFile.files && pngFile.files[0];
        if (!file) return;
        if (state.localImage && state.localImage.src) URL.revokeObjectURL(state.localImage.src);
        var url = readFileURL(file);
        loadImage(url).then(function (image) {
          state.localImage = image;
          applyLocal();
        }).catch(function (error) {
          setStatus("PNG 读取失败：" + error.message, true);
        });
      });
    }

    window.addEventListener("resize", function () { redraw(); });
    loadFromAPI();
    setInterval(poll, 2000);
    return state;
  }

  window.W266MapViewer = {
    mapToDisplay: mapToDisplay,
    displayToMap: displayToMap,
    displayCellToMap: displayCellToMap,
    mapCellToDisplayCell: mapCellToDisplayCell,
    draw: draw,
    classColor: classColor,
    boot: boot
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", boot);
  } else {
    boot();
  }
})();
