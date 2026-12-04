// B candidate: camera layout only. No motion API or camera transport lives here.
export function mountCameraPip({ card, stage, onManipulation = () => {} }) {
  const key = "w26717.camera.v1";
  const head = card.querySelector(".camera-pip-head");
  const expand = card.querySelector("#camera-expand");
  let saved = null;
  try { saved = JSON.parse(localStorage.getItem(key)); } catch { /* optional */ }
  let box = {
    width: Number.isFinite(saved?.width) ? saved.width : 280,
    x: Number.isFinite(saved?.x) ? saved.x : null,
    y: Number.isFinite(saved?.y) ? saved.y : null,
    collapsed: saved?.collapsed === true,
  };
  let gesture = null;
  let expanded = false;
  let normalWidth = box.width;

  function button(id, text, label) {
    const el = document.createElement("button");
    el.id = id;
    el.type = "button";
    el.className = "cam-btn";
    el.textContent = text;
    el.title = label;
    el.setAttribute("aria-label", label);
    head.append(el);
    return el;
  }
  expand.textContent = "＋";
  expand.title = "放大相机";
  expand.setAttribute("aria-label", "放大相机");
  const minimize = button("camera-minimize", "−", "收起相机");
  const reset = button("camera-reset", "↺", "复位相机位置和大小");
  const handle = document.createElement("button");
  handle.type = "button";
  handle.id = "camera-resize";
  handle.className = "camera-resize";
  handle.title = "拖动缩放；方向键调整大小";
  handle.setAttribute("aria-label", handle.title);
  handle.textContent = "◢";
  card.append(handle);
  head.tabIndex = 0;
  head.title = "拖动相机；聚焦后用方向键移动";
  head.setAttribute("aria-label", head.title);

  function limits() {
    const width = Math.max(0, stage.clientWidth);
    const height = Math.max(0, stage.clientHeight);
    const max = Math.max(80, Math.min(640, width - 16,
      Math.max(200, width * .5), Math.max(80, (height - 72) * 16 / 9)));
    return { width, height, max, min: Math.min(200, max) };
  }
  function persist() {
    try { localStorage.setItem(key, JSON.stringify(box)); } catch { /* optional */ }
  }
  function layout() {
    const bounds = limits();
    if (!bounds.width || !bounds.height) return;
    box.width = Math.max(bounds.min, Math.min(bounds.max, box.width));
    card.classList.toggle("is-collapsed", box.collapsed);
    card.style.width = `${box.width}px`;
    const h = card.offsetHeight;
    if (box.x === null) box.x = bounds.width - box.width - 12;
    if (box.y === null) box.y = bounds.height - h - 12;
    box.x = Math.max(4, Math.min(Math.max(4, bounds.width - box.width - 4), box.x));
    box.y = Math.max(4, Math.min(Math.max(4, bounds.height - h - 4), box.y));
    card.style.left = `${box.x}px`;
    card.style.top = `${box.y}px`;
    minimize.textContent = box.collapsed ? "□" : "−";
    const label = box.collapsed ? "恢复相机" : "收起相机";
    minimize.title = label;
    minimize.setAttribute("aria-label", label);
    minimize.setAttribute("aria-expanded", String(!box.collapsed));
    expand.dataset.expanded = String(expanded);
    expand.setAttribute("aria-pressed", String(expanded));
    expand.textContent = expanded ? "↙" : "＋";
    expand.title = expanded ? "恢复相机大小" : "放大相机";
    expand.setAttribute("aria-label", expand.title);
  }
  function change(reason, fn) {
    onManipulation(true, reason);
    try { fn(); layout(); persist(); } finally { onManipulation(false, reason); }
  }
  function end(event) {
    if (!gesture || (event && event.pointerId !== gesture.id)) return;
    const active = gesture;
    gesture = null;
    card.classList.remove("is-manipulating");
    try { active.target.releasePointerCapture(active.id); } catch { /* released */ }
    persist();
    onManipulation(false, "camera_pointer");
  }
  function begin(event, resize) {
    if (event.button !== 0 || gesture) return;
    if (!resize && event.target.closest("button")) return;
    event.preventDefault();
    event.stopPropagation();
    onManipulation(true, "camera_pointer");
    gesture = { id: event.pointerId, target: event.currentTarget, resize,
      cx: event.clientX, cy: event.clientY, x: box.x || 0, y: box.y || 0, width: box.width };
    event.currentTarget.setPointerCapture(event.pointerId);
    card.classList.add("is-manipulating");
  }
  function move(event) {
    if (!gesture || event.pointerId !== gesture.id) return;
    event.preventDefault();
    event.stopPropagation();
    const dx = event.clientX - gesture.cx;
    const dy = event.clientY - gesture.cy;
    if (gesture.resize) {
      // Project pointer movement onto the 16:9 resize diagonal.
      box.width = gesture.width + (dx + dy * 9 / 16) / (1 + (9 / 16) ** 2);
      expanded = false;
      expand.dataset.expanded = "false";
      expand.setAttribute("aria-pressed", "false");
    } else { box.x = gesture.x + dx; box.y = gesture.y + dy; }
    layout();
  }
  head.addEventListener("pointerdown", (event) => begin(event, false));
  handle.addEventListener("pointerdown", (event) => begin(event, true));
  for (const target of [head, handle]) {
    target.addEventListener("pointermove", move);
    target.addEventListener("pointerup", end);
    target.addEventListener("pointercancel", end);
    target.addEventListener("lostpointercapture", end);
  }
  // Keep gestures and right clicks in this window, away from map navigation.
  card.addEventListener("pointerdown", (event) => event.stopPropagation());
  card.addEventListener("click", (event) => event.stopPropagation());
  card.addEventListener("contextmenu", (event) => { event.preventDefault(); event.stopPropagation(); });
  card.addEventListener("wheel", (event) => event.stopPropagation());
  for (const target of [head, handle]) {
    target.addEventListener("keydown", (event) => {
      if (event.target !== target || !event.key.startsWith("Arrow")) return;
      event.preventDefault();
      event.stopPropagation();
      const step = event.shiftKey ? 24 : 8;
      change("camera_keyboard", () => {
        if (target === handle) {
          expanded = false;
          box.width += ["ArrowLeft", "ArrowUp"].includes(event.key) ? -step : step;
        } else {
          if (event.key === "ArrowLeft") box.x -= step;
          if (event.key === "ArrowRight") box.x += step;
          if (event.key === "ArrowUp") box.y -= step;
          if (event.key === "ArrowDown") box.y += step;
        }
      });
    });
  }
  function setExpanded(value) {
    change("camera_expand", () => {
      if (value && !expanded) normalWidth = box.width;
      expanded = Boolean(value);
      box.width = expanded ? limits().max : normalWidth;
      box.collapsed = false;
      expand.dataset.expanded = String(expanded);
      expand.setAttribute("aria-pressed", String(expanded));
      expand.textContent = expanded ? "↙" : "＋";
      expand.title = expanded ? "恢复相机大小" : "放大相机";
      expand.setAttribute("aria-label", expand.title);
    });
  }
  expand.addEventListener("click", () => setExpanded(!expanded));
  minimize.addEventListener("click", () => change("camera_minimize", () => { box.collapsed = !box.collapsed; }));
  reset.addEventListener("click", () => change("camera_reset", () => {
    box = { width: 280, x: null, y: null, collapsed: false };
    expanded = false;
    expand.dataset.expanded = "false";
    expand.setAttribute("aria-pressed", "false");
    expand.textContent = "＋";
  }));
  window.addEventListener("blur", () => end());
  window.addEventListener("pagehide", () => end());
  document.addEventListener("visibilitychange", () => { if (document.hidden) end(); });
  const observer = new ResizeObserver(layout);
  observer.observe(stage);
  layout();
  return { setExpanded, layout };
}
