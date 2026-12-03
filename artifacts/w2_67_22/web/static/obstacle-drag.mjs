/**
 * Obstacle drag adapter (dependency-free ES module).
 *
 * Wires pointer gestures on a fixed SVG overlay (`layer`) to the existing
 * W2.67-19 obstacle map contract.  The adapter never talks to the network and
 * never spawns/confirms anything itself: it only turns a completed drag into a
 * single `commitAt(point)` call so the lead can run the normal placement check.
 *
 * Callbacks:
 *   enabled()      -> boolean, checked when a gesture starts and on every move.
 *   pointAt(event) -> { x_mm, y_mm } (safe integers) or null.
 *   previewAt(pt)  -> update the local unvalidated 0.8 m ghost.
 *   commitAt(pt)   -> check placement (called at most once per gesture).
 *   cancelPreview()-> restore the original checked point / clear the ghost.
 *
 * Click suppression choice (documented contract):
 *   A handled drag arms ONE bounded one-shot click record.  The click is
 *   consumed only when its pointerId matches the gesture that armed it (or the
 *   click carries no pointerId, which is the synthetic-click case) AND, when
 *   both timestamps are available, it arrives within 750 ms.  The record is
 *   cleared after the first click is inspected, so unrelated later clicks are
 *   not suppressed.  This lets the lead keep its existing click short-circuit
 *   while ensuring the synthetic click that follows a drag cannot select or
 *   place anything a second time.
 */

const DRAG_THRESHOLD_PX = 4;
const CLICK_SUPPRESS_WINDOW_MS = 750;
const DRAG_ATTRIBUTE = 'data-obstacle-drag';
const CAPTURE = true;

export const OBSTACLE_DRAG_LIMITS = Object.freeze({
  dragThresholdPx: DRAG_THRESHOLD_PX,
  clickSuppressWindowMs: CLICK_SUPPRESS_WINDOW_MS,
});

function blockEvent(event) {
  if (!event) return;
  if (typeof event.preventDefault === 'function') event.preventDefault();
  if (typeof event.stopImmediatePropagation === 'function') {
    event.stopImmediatePropagation();
  } else if (typeof event.stopPropagation === 'function') {
    event.stopPropagation();
  }
}

function isSafePoint(value) {
  return (
    value !== null &&
    typeof value === 'object' &&
    Number.isSafeInteger(value.x_mm) &&
    Number.isSafeInteger(value.y_mm)
  );
}

function readPoint(pointAt, event) {
  let value;
  try {
    value = pointAt(event);
  } catch {
    return null;
  }
  if (!isSafePoint(value)) return null;
  return { x_mm: value.x_mm, y_mm: value.y_mm };
}

function findDragHandle(layer, target) {
  let node = target;
  while (node && node !== layer) {
    if (typeof node.getAttribute === 'function') {
      if (node.getAttribute(DRAG_ATTRIBUTE) === 'true') return node;
    }
    if (node.dataset && node.dataset.obstacleDrag === 'true') return node;
    node = node.parentNode || node.parentElement || null;
  }
  return null;
}

export function mountObstacleDrag({
  layer,
  enabled = () => true,
  pointAt,
  previewAt = () => {},
  commitAt = () => {},
  cancelPreview = () => {},
} = {}) {
  if (!layer || typeof layer.addEventListener !== 'function' || typeof layer.removeEventListener !== 'function') {
    throw new TypeError('mountObstacleDrag requires an EventTarget-like layer');
  }
  if (typeof pointAt !== 'function') {
    throw new TypeError('mountObstacleDrag requires a pointAt(event) callback');
  }

  let active = null; // one gesture per pointer at a time
  let capturedPointerId = null;
  let pendingClick = null; // bounded one-shot synthetic-click suppression
  let destroyed = false;

  function isEnabled() {
    try {
      return Boolean(enabled());
    } catch {
      return false;
    }
  }

  function preview(point) {
    try {
      previewAt(point);
    } catch {
      /* a lead-side preview failure must not strand the gesture */
    }
  }

  function cancelPreviewSafely() {
    try {
      cancelPreview();
    } catch {
      /* cleanup must complete even if the lead callback throws */
    }
  }

  function releaseCapture() {
    if (capturedPointerId === null) return;
    const id = capturedPointerId;
    capturedPointerId = null;
    if (typeof layer.releasePointerCapture === 'function') {
      try {
        layer.releasePointerCapture(id);
      } catch {
        /* capture may already have been released by the browser */
      }
    }
  }

  function cleanupActive({ release = true } = {}) {
    active = null;
    if (release) releaseCapture();
    else capturedPointerId = null;
  }

  function cancelActive() {
    const hadGesture = active !== null;
    cleanupActive();
    if (hadGesture) cancelPreviewSafely();
  }

  function beginGesture(event) {
    const startPoint = readPoint(pointAt, event);
    if (!startPoint) return false;
    if (typeof event.pointerId !== 'number') return false;

    active = {
      pointerId: event.pointerId,
      startClientX: event.clientX,
      startClientY: event.clientY,
      startPoint,
      moved: false,
    };

    if (typeof layer.setPointerCapture === 'function') {
      try {
        layer.setPointerCapture(event.pointerId);
        capturedPointerId = event.pointerId;
      } catch {
        capturedPointerId = null;
      }
    }
    return true;
  }

  function armClickSuppression(pointerId, timeStamp) {
    pendingClick = {
      pointerId,
      at: Number.isFinite(timeStamp) ? timeStamp : null,
    };
  }

  function onPointerDown(event) {
    if (destroyed) return;
    if (event.button !== undefined && event.button !== 0) return;
    if (event.isPrimary === false) return;
    if (typeof event.pointerId !== 'number') return;
    if (active) return;
    if (!isEnabled()) return;

    const handle = findDragHandle(layer, event.target);
    if (!handle) return;
    if (!beginGesture(event)) return;

    // Only a gesture we actually own blocks the map: stop the event before it
    // reaches map pan / native text selection handlers.
    blockEvent(event);
  }

  function onPointerMove(event) {
    if (destroyed || !active) return;
    if (event.pointerId !== active.pointerId) return;
    if (event.isPrimary === false) return;

    if (!isEnabled()) {
      // Disabled mid-drag: abandon the gesture and restore the checked point.
      blockEvent(event);
      cancelActive();
      return;
    }

    const dx = event.clientX - active.startClientX;
    const dy = event.clientY - active.startClientY;
    const distanceSquared = dx * dx + dy * dy;
    if (!active.moved && distanceSquared >= DRAG_THRESHOLD_PX * DRAG_THRESHOLD_PX) {
      active.moved = true;
    }

    if (active.moved) {
      const point = readPoint(pointAt, event);
      if (point) preview(point);
    }

    blockEvent(event);
  }

  function onPointerUp(event) {
    if (destroyed || !active) return;
    if (event.pointerId !== active.pointerId) return;
    if (event.isPrimary === false) return;

    const gesture = active;
    blockEvent(event);

    if (!gesture.moved) {
      // Tap / jitter below 4 CSS px: never submit, and never eat a real click.
      cleanupActive();
      return;
    }

    // The drag is over.  Clean up before callbacks so a lead callback that
    // calls reset()/destroy() cannot observe a half-finished gesture.
    cleanupActive();
    armClickSuppression(gesture.pointerId, event.timeStamp);

    if (!isEnabled()) {
      cancelPreviewSafely();
      return;
    }

    const point = readPoint(pointAt, event);
    if (point) commitAt(point);
    else cancelPreviewSafely();
  }

  function onPointerCancel(event) {
    if (destroyed || !active) return;
    if (event.pointerId !== active.pointerId) return;
    cancelActive();
  }

  function onLostPointerCapture(event) {
    if (destroyed || !active) return;
    if (event.pointerId !== active.pointerId) return;
    // Capture is already gone; do not ask the layer to release it again.
    const hadGesture = active !== null;
    cleanupActive({ release: false });
    if (hadGesture) cancelPreviewSafely();
  }

  function onLayerClick(event) {
    if (destroyed || !pendingClick) return;
    const record = pendingClick;
    // One-shot: inspect only the first click after the drag.
    pendingClick = null;

    const clickPointer = event.pointerId;
    const pointerMatches =
      typeof clickPointer === 'number' ? clickPointer === record.pointerId : true;

    const clickTime = event.timeStamp;
    const timeKnown = Number.isFinite(clickTime) && record.at !== null;
    const timeMatches =
      !timeKnown ||
      (clickTime >= record.at && clickTime - record.at <= CLICK_SUPPRESS_WINDOW_MS);

    if (pointerMatches && timeMatches) {
      blockEvent(event);
    }
  }

  layer.addEventListener('pointerdown', onPointerDown, CAPTURE);
  layer.addEventListener('pointermove', onPointerMove, CAPTURE);
  layer.addEventListener('pointerup', onPointerUp, CAPTURE);
  layer.addEventListener('pointercancel', onPointerCancel, CAPTURE);
  layer.addEventListener('lostpointercapture', onLostPointerCapture, CAPTURE);
  layer.addEventListener('click', onLayerClick, CAPTURE);

  function reset() {
    if (destroyed) return;
    pendingClick = null;
    cancelActive();
  }

  function destroy() {
    if (destroyed) return;
    cancelActive();
    pendingClick = null;
    destroyed = true;
    layer.removeEventListener('pointerdown', onPointerDown, CAPTURE);
    layer.removeEventListener('pointermove', onPointerMove, CAPTURE);
    layer.removeEventListener('pointerup', onPointerUp, CAPTURE);
    layer.removeEventListener('pointercancel', onPointerCancel, CAPTURE);
    layer.removeEventListener('lostpointercapture', onLostPointerCapture, CAPTURE);
    layer.removeEventListener('click', onLayerClick, CAPTURE);
  }

  return { reset, destroy };
}
