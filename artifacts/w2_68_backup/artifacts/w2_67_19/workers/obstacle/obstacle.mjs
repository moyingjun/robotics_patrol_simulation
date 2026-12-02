/**
 * Obstacle placement UI module (Worker C).
 *
 * A dependency-free ES module that turns map clicks into a pallet placement
 * preview + server confirmation flow.  It does not own the map, the spawn /
 * remove agent, Nav2, the arbiter or the STOP control: it only translates an
 * existing map click into a preview request, draws the footprint through the
 * supplied callback, and asks the server to confirm once the preview is
 * valid.
 *
 * Usage:
 *
 *   import { mountObstacle } from './obstacle.mjs';
 *
 *   const obstacle = mountObstacle({
 *     host: panelElement,
 *     check:  ({ pose_map, size_m }) => fetch(...),   // async preview
 *     place:  ({ x_m, y_m })         => fetch(...),   // async confirm
 *     remove: ()                      => fetch(...),  // async remove, optional
 *     drawFootprint: (preview) => { ... },            // null clears
 *   });
 *
 *   // The existing map click handler forwards its event payload:
 *   function onMapClick(point) {
 *     obstacle.selectPoint(point); // true when consumed
 *   }
 *
 *   // Server / UI status (mode, errors, removals) drives the widget state:
 *   obstacle.update(status);
 *
 * Point shape is the map event's `{ x_mm, y_mm }`; metres are derived by
 * dividing by 1000.  `size_m` is fixed at 0.8 (the pallet footprint).
 */

const SIZE_M = 0.8;

/** Status mode strings that mean "explicit obstacle selection is active". */
const MODE_ON = new Set([
  "obstacle",
  "obstacle-select",
  "obstacle_select",
  "obstacles",
  "select",
  "selecting",
  "placing",
]);

/** Status mode strings that mean "explicit obstacle selection is off". */
const MODE_OFF = new Set(["idle", "off", "none", "navigate", "patrol"]);

function isFiniteNumber(value) {
  return typeof value === "number" && Number.isFinite(value);
}

function errorMessage(error) {
  if (error && typeof error.message === "string" && error.message) {
    return error.message;
  }
  if (typeof error === "string" && error) return error;
  return "error";
}

function rejectionReason(result) {
  if (result && typeof result === "object") {
    if (typeof result.reason === "string" && result.reason) {
      return result.reason;
    }
    if (typeof result.error === "string" && result.error) {
      return result.error;
    }
  }
  return "rejected";
}

function isPreviewOk(result) {
  if (result === true) return true;
  return Boolean(result && typeof result === "object" && result.ok === true);
}

/**
 * Mount the obstacle placement widget.
 *
 * @param {object} options
 * @param {object} [options.host]         Element receiving data-state markers.
 * @param {Function} [options.check]      async ({pose_map,size_m}) => {ok,reason}
 * @param {Function} [options.place]      async ({x_m,y_m}) => {ok,reason}
 * @param {Function} [options.remove]     async () => {ok,reason}
 * @param {Function} [options.drawFootprint] ({pose_map,size_m,valid}|null) => void
 * @returns {{selectPoint: Function, update: Function, reset: Function, destroy: Function}}
 */
export function mountObstacle(options = {}) {
  const opts = options && typeof options === "object" ? options : {};
  const host = opts.host || null;
  const check = typeof opts.check === "function" ? opts.check : null;
  const place = typeof opts.place === "function" ? opts.place : null;
  const remove = typeof opts.remove === "function" ? opts.remove : null;
  const drawFootprint =
    typeof opts.drawFootprint === "function" ? opts.drawFootprint : null;

  /** "idle" | "checking" | "valid" | "invalid" | "placing" | "error" */
  let state = "idle";
  let selectionMode = false;
  /** @type {{x_mm:number,y_mm:number,x_m:number,y_m:number}|null} */
  let selected = null;
  /** @type {{ok:boolean,reason:string|null}|null} */
  let preview = null;
  let signature = null; // last drawn footprint for de-duplication
  let lastError = null;
  let busy = false;
  let destroyed = false;
  let requestToken = 0;

  function markHost() {
    if (host && typeof host.setAttribute === "function") {
      try {
        host.setAttribute("data-obstacle-state", state);
        host.setAttribute("data-obstacle-mode", selectionMode ? "on" : "off");
      } catch (_error) {
        /* host is decorative only */
      }
    }
  }

  function draw(valid) {
    markHost();
    if (!drawFootprint) return;
    let payload = null;
    if (selected) {
      const next = {
        pose_map: [selected.x_m, selected.y_m],
        size_m: SIZE_M,
        valid: Boolean(valid),
      };
      const nextSignature = JSON.stringify(next);
      if (nextSignature === signature) return;
      signature = nextSignature;
      payload = next;
    } else {
      if (signature === null) return;
      signature = null;
      payload = null;
    }
    try {
      drawFootprint(payload);
    } catch (_error) {
      /* a broken renderer must not wedge the state machine */
    }
  }

  function clearPreview() {
    selected = null;
    preview = null;
    try {
      if (drawFootprint) drawFootprint(null);
    } catch (_error) {
      /* ignore */
    }
    signature = null;
  }

  function discardPending() {
    requestToken += 1;
    busy = false;
  }

  function parsePoint(point) {
    if (!point || typeof point !== "object") return null;
    let xMm;
    let yMm;
    if (isFiniteNumber(point.x_mm) && isFiniteNumber(point.y_mm)) {
      xMm = point.x_mm;
      yMm = point.y_mm;
    } else if (isFiniteNumber(point.x) && isFiniteNumber(point.y)) {
      // Tolerate an already-metre point ({x,y}) from a different map adapter.
      xMm = point.x * 1000;
      yMm = point.y * 1000;
    } else {
      return null;
    }
    return { x_mm: xMm, y_mm: yMm, x_m: xMm / 1000, y_m: yMm / 1000 };
  }

  function canConfirm() {
    return (
      !destroyed &&
      state === "valid" &&
      preview !== null &&
      preview.ok === true &&
      selected !== null
    );
  }

  function sendPlacement() {
    if (!canConfirm()) return false;
    if (busy) return true; // duplicate confirmation is swallowed
    if (!place) {
      state = "error";
      lastError = "place_unavailable";
      draw(false);
      return false;
    }
    const point = selected;
    const token = ++requestToken;
    busy = true;
    state = "placing";
    lastError = null;
    markHost();

    let request;
    try {
      request = place({ x_m: point.x_m, y_m: point.y_m, size_m: SIZE_M });
    } catch (error) {
      busy = false;
      state = "error";
      lastError = errorMessage(error);
      draw(false);
      return false;
    }

    Promise.resolve(request).then(
      (result) => {
        if (destroyed || token !== requestToken) return; // stale reply
        busy = false;
        if (result && typeof result === "object" && result.ok === false) {
          state = "error";
          lastError = rejectionReason(result);
          draw(false);
          return;
        }
        // The server accepted the placement and now owns the obstacle;
        // drop the preview so a stale green footprint cannot linger.
        state = "idle";
        clearPreview();
      },
      (error) => {
        if (destroyed || token !== requestToken) return;
        busy = false;
        state = "error";
        lastError = errorMessage(error);
        draw(false);
      },
    );
    return true;
  }

  function startPreview(point) {
    selected = point;
    preview = null;
    state = "checking";
    lastError = null;
    busy = true;
    const token = ++requestToken;
    draw(false);

    if (!check) {
      busy = false;
      state = "error";
      lastError = "check_unavailable";
      draw(false);
      return;
    }

    let request;
    try {
      request = check({ pose_map: [point.x_m, point.y_m], size_m: SIZE_M });
    } catch (error) {
      busy = false;
      state = "error";
      lastError = errorMessage(error);
      draw(false);
      return;
    }

    Promise.resolve(request).then(
      (result) => {
        if (destroyed || token !== requestToken) return; // stale reply
        busy = false;
        if (isPreviewOk(result)) {
          state = "valid";
          preview = { ok: true, reason: null };
          draw(true);
        } else {
          state = "invalid";
          lastError = rejectionReason(result);
          preview = { ok: false, reason: lastError };
          draw(false);
        }
      },
      (error) => {
        if (destroyed || token !== requestToken) return; // stale reply
        busy = false;
        state = "error";
        lastError = errorMessage(error);
        draw(false);
      },
    );
  }

  /**
   * Consume a map click.  Returns true when the click was used by the
   * obstacle widget (i.e. explicit obstacle selection is active).
   *
   * First click on a spot previews it; clicking the same valid spot again
   * confirms the placement (sending only the selected metres).  While a
   * request is in flight further clicks are swallowed to avoid duplicates,
   * and stale async replies are ignored via a request token.
   */
  function selectPoint(point) {
    if (destroyed) return false;
    if (!selectionMode) return false;

    const parsed = parsePoint(point);
    if (!parsed) return false;

    // Duplicate requests are disabled while one is outstanding.
    if (busy) return true;

    if (
      canConfirm() &&
      selected !== null &&
      selected.x_mm === parsed.x_mm &&
      selected.y_mm === parsed.y_mm
    ) {
      sendPlacement();
      return true;
    }

    startPreview(parsed);
    return true;
  }

  function readMode(status) {
    if (!status || typeof status !== "object") return null;
    let next = null;
    if (typeof status.mode === "string") {
      const mode = status.mode.toLowerCase();
      if (MODE_ON.has(mode)) next = true;
      else if (MODE_OFF.has(mode)) next = false;
    }
    if (typeof status.selecting === "boolean") next = status.selecting;
    if (typeof status.obstacle_mode === "boolean") next = status.obstacle_mode;
    if (typeof status.obstacle_select === "boolean") {
      next = status.obstacle_select;
    }
    return next;
  }

  /**
   * Apply a status snapshot from the UI/server:
   *   { mode, selecting?, error?, removed?, obstacle? }
   */
  function update(status) {
    if (destroyed) return;
    if (!status || typeof status !== "object") return;

    const nextMode = readMode(status);
    if (nextMode !== null && nextMode !== selectionMode) {
      selectionMode = nextMode;
      if (!selectionMode) {
        discardPending();
        clearPreview();
        state = "idle";
        lastError = null;
      }
      markHost();
    }

    if (status.removed === true || status.obstacle === null) {
      discardPending();
      clearPreview();
      state = "idle";
      lastError = null;
      markHost();
      return;
    }

    if (status.error !== undefined && status.error !== null &&
        status.error !== false && status.error !== "") {
      lastError =
        typeof status.error === "string"
          ? status.error
          : rejectionReason(status.error);
      discardPending();
      state = "error";
      if (selected) draw(false);
      else markHost();
      return;
    }

    if (status.confirm === true) {
      sendPlacement();
      return;
    }

    if (status.preview && typeof status.preview === "object" && selected) {
      // A server-echoed preview for our current point supersedes the local
      // one, but only when it names the point or has no point attached.
      const echoed = status.preview;
      const echoedPose = Array.isArray(echoed.pose_map)
        ? echoed.pose_map
        : null;
      const matches =
        echoedPose === null ||
        (isFiniteNumber(echoedPose[0]) &&
          isFiniteNumber(echoedPose[1]) &&
          Math.abs(echoedPose[0] - selected.x_m) < 1e-6 &&
          Math.abs(echoedPose[1] - selected.y_m) < 1e-6);
      if (matches) {
        if (isPreviewOk(echoed)) {
          state = "valid";
          preview = { ok: true, reason: null };
          draw(true);
        } else {
          state = "invalid";
          lastError = rejectionReason(echoed);
          preview = { ok: false, reason: lastError };
          draw(false);
        }
      }
    }
  }

  /** Cancel any pending selection/preview (mode stays as-is). */
  function reset() {
    if (destroyed) return;
    discardPending();
    clearPreview();
    state = "idle";
    lastError = null;
    markHost();
  }

  /** Tear the widget down; further calls are inert. */
  function destroy() {
    if (destroyed) return;
    destroyed = true;
    selectionMode = false;
    discardPending();
    clearPreview();
    state = "idle";
    lastError = null;
    markHost();
  }

  markHost();

  return { selectPoint, update, reset, destroy };
}

export default mountObstacle;
