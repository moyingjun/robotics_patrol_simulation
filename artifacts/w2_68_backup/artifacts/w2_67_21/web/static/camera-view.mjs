// This shows native JPEGs only; it never derives image labels from older observations.
const MAX_FRAME_AGE_S = 2.5;
const REQUEST_TIMEOUT_MS = 1800;
const EMPTY = { state: 'NOT_AVAILABLE', text: '无实时相机' };
const validAge = (value) => Number.isFinite(value) && value >= 0;

export function cameraFreshness({online, source, age, backendOk, lastAge, failed = false}) {
  if (!online) return {state: 'DISCONNECTED', text: '相机连接已断开'};
  if (source !== 'LIVE') return EMPTY;
  if (!validAge(lastAge)) return {state: 'NOT_AVAILABLE', text: '等待新相机帧'};
  if (failed || backendOk !== true || !validAge(age) || Math.max(age, lastAge) > MAX_FRAME_AGE_S) {
    return {state: 'STALE', text: `上一帧 · ${lastAge.toFixed(1)} 秒前`};
  }
  return {state: 'LIVE', text: `实时帧 · ${lastAge.toFixed(1)} 秒`};
}

export function createCameraView({image, empty, stamp, fetchFrame = fetch, clock = () => performance.now()}) {
  let run = null, pending = null, url = null, capturedAt = null, lastAttempt = -Infinity;
  let current = null, statusAt = null, failed = false;
  function currentAge() {
    const age = current?.camera?.age_s;
    return validAge(age) ? age + (clock() - statusAt) / 1000 : null;
  }
  function usable(status) {
    return status?.source === 'LIVE' && typeof status.run_id === 'string' && !!status.run_id;
  }
  function paint() {
    const latest = current?.camera || {};
    const status = cameraFreshness({online: Boolean(current), source: current?.source, age: currentAge(),
      backendOk: latest.ok, lastAge: capturedAt === null ? null : (clock() - capturedAt) / 1000, failed});
    stamp.textContent = status.text;
    stamp.dataset.state = status.state;
    image.hidden = !url || !['LIVE', 'STALE'].includes(status.state);
    empty.hidden = !image.hidden;
    if (image.hidden) empty.textContent = status.text;
  }
  function clear() {
    pending?.abort();
    pending = null;
    if (url) URL.revokeObjectURL(url);
    image.removeAttribute('src');
    url = null;
    capturedAt = null;
    failed = false;
    lastAttempt = -Infinity;
  }
  async function load(status) {
    const controller = new AbortController();
    pending = controller;
    const time = statusAt - status.camera.age_s * 1000;
    const timeout = setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
    let next = null;
    try {
      const response = await fetchFrame(`/api/w2/camera?${new URLSearchParams({run_id: status.run_id})}`, {
        signal: controller.signal, cache: 'no-store',
      });
      if (!response.ok || response.headers.get('content-type')?.split(';', 1)[0] !== 'image/jpeg') {
        throw new Error('相机帧不可用');
      }
      const data = await response.blob();
      if (pending !== controller || controller.signal.aborted) return;
      next = URL.createObjectURL(data);
      const photograph = new Image();
      photograph.src = next;
      const cancelled = new Promise((resolve) => controller.signal.addEventListener('abort', resolve, {once: true}));
      await Promise.race([photograph.decode(), cancelled]);
      if (pending !== controller || controller.signal.aborted || run !== status.run_id) return;
      const previous = url;
      url = next;
      next = null;
      capturedAt = time;
      failed = false;
      image.src = url;
      if (previous) URL.revokeObjectURL(previous);
    } catch {
      if (pending === controller) failed = true;
    } finally {
      clearTimeout(timeout);
      if (next) URL.revokeObjectURL(next);
      if (pending === controller) {
        if (controller.signal.aborted) failed = true;
        pending = null;
        paint();
      }
    }
  }
  return {
    update(status, online) {
      const next = online ? status : null;
      if (current !== next) statusAt = clock();
      current = next;
      const nextRun = usable(current) ? current.run_id : null;
      if (run !== nextRun) { clear(); run = nextRun; }
      paint();
      const age = currentAge();
      if (!run || pending || current?.camera?.ok !== true || age === null || age > MAX_FRAME_AGE_S
          || clock() - lastAttempt < 240) return;
      lastAttempt = clock();
      void load(current);
    },
    refresh: paint,
    reset() { current = null; run = null; clear(); paint(); },
  };
}
