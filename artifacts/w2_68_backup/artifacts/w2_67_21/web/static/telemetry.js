import { evaluateLayer } from './provenance.mjs';

const SPECS = {
  latest: ['latest', 200, 1500, '位姿/TF'],
  scan: ['scan', 200, 1200, 'LaserScan'],
  plan: ['plan', 300, 20000, '全局路径'],
  mppi: ['mppi', 250, 1200, 'MPPI'],
  candidates: ['candidates', 500, 2000, '候选采样'],
  costmapLocal: ['costmap/local', 500, 2500, '局部代价'],
  costmapGlobal: ['costmap/global', 1500, 4000, '全局代价'],
  map: ['map', 1500, 4000, '地图版本'],
  diagnostics: ['diagnostics', 1000, 3000, '诊断'],
  obstacle: ['obstacle', 400, 2000, '动态障碍'],
};
const DEFAULT_LAYERS = ['latest', 'scan', 'plan', 'mppi', 'obstacle', 'map'];
const SOURCES = ['LIVE', 'ARCHIVE', 'MOCK'];
export const LAYER_LABELS = Object.fromEntries(Object.entries(SPECS).map(([name, spec]) => [name, spec[3]]));

export function formatAge(ms) {
  if (ms === null || ms === undefined || !Number.isFinite(Number(ms))) return '—';
  const value = Math.max(0, Number(ms));
  if (value < 1000) return `${Math.round(value)} ms`;
  if (value < 10000) return `${(value / 1000).toFixed(1)} s`;
  return `${Math.round(value / 1000)} s`;
}

function layerContract(name, payload) {
  if (!payload || typeof payload !== 'object' || Array.isArray(payload)) return payload;
  const normalized = { ...payload };
  // C6 defines mode only for maps. Regular packets still require explicit source.
  if (name !== 'map' && !Object.hasOwn(payload, 'mode')) normalized.mode = payload.source;
  if (name === 'map' && payload.mode === 'SLAM_ONLINE') normalized.mode = 'LIVE';
  if (name === 'latest' && payload.source === 'LIVE') {
    // The document heartbeat can keep advancing after the TF sample stops.
    const poseAge = payload.pose?.age_ms;
    if (!Number.isFinite(poseAge) || poseAge < 0) normalized.available = false;
    else if (payload.data_age_ms == null) normalized.data_age_ms = poseAge;
    else if (Number.isFinite(payload.data_age_ms) && payload.data_age_ms >= 0) {
      normalized.data_age_ms = Math.max(poseAge, payload.data_age_ms);
    }
  }
  return normalized;
}

export class TelemetryClient {
  constructor({ onLayer = () => {}, onOverall = () => {}, onRunChange = () => {} } = {}) {
    this.onLayer = onLayer;
    this.onOverall = onOverall;
    this.onRunChange = onRunChange;
    this.entries = {};
    this.timers = {};
    this.enabled = new Set(DEFAULT_LAYERS);
    this.runId = null;
    this.source = null;
    this.connected = false;
    this.stopped = true;
    this.binding = 0;
    this.pending = new Map();
    this.candidatesWanted = false;
    this.configApplied = null;
    this.configTriedAt = -Infinity;
    this.onVisible = () => { if (!document.hidden) this.refreshAll(); };
  }

  start() {
    if (!this.stopped) return;
    this.stopped = false;
    document.addEventListener('visibilitychange', this.onVisible);
    this.refreshAll();
  }

  stop() {
    this.stopped = true;
    document.removeEventListener('visibilitychange', this.onVisible);
    this.invalidate();
  }

  bindStatus(status) {
    const source = status?.source;
    const runId = typeof status?.run_id === 'string' && status.run_id.trim() && SOURCES.includes(source)
      ? status.run_id : null;
    const connected = Boolean(status);
    if (this.connected === connected && this.runId === runId && this.source === (runId ? source : null)) return;
    const previous = this.runId;
    this.connected = connected;
    this.runId = runId;
    this.source = runId ? source : null;
    this.invalidate();
    this.onRunChange(runId, previous);
    this.onOverall(this.overall());
    this.refreshAll();
  }

  invalidate() {
    this.binding += 1;
    for (const controller of this.pending.values()) controller.abort();
    this.pending.clear();
    for (const timer of Object.values(this.timers)) clearTimeout(timer);
    this.timers = {};
    this.entries = {};
    this.configApplied = null;
    this.configTriedAt = -Infinity;
  }

  setEnabled(name, enabled) {
    if (!Object.hasOwn(SPECS, name) || this.enabled.has(name) === Boolean(enabled)) return;
    if (enabled) {
      this.enabled.add(name);
      this.schedule(name, 0);
    } else {
      this.enabled.delete(name);
      clearTimeout(this.timers[name]);
      delete this.timers[name];
      this.pending.get(name)?.abort();
      this.pending.delete(name);
    }
  }

  setCandidates(enabled) {
    this.candidatesWanted = Boolean(enabled);
    this.setEnabled('candidates', enabled);
    this.syncConfig();
  }

  get(name) { return this.entries[name] || null; }

  ageMs(name) {
    const entry = this.entries[name];
    return Number.isFinite(entry?.baseAgeMs) ? entry.baseAgeMs + (performance.now() - entry.receivedPerf) : null;
  }

  layerState(name) {
    if (!this.connected) return 'DISCONNECTED';
    const entry = this.entries[name];
    if (!entry) return 'NOT_AVAILABLE';
    return entry.state === 'LIVE' && this.ageMs(name) > SPECS[name][2] ? 'STALE' : entry.state;
  }

  overall() {
    const latest = this.entries.latest;
    return { state: this.layerState('latest'), error: latest?.error ?? null,
      ageMs: this.ageMs('latest'), runId: this.runId, source: latest?.source ?? null };
  }

  refreshAges() {
    for (const [name, entry] of Object.entries(this.entries)) {
      const state = this.layerState(name);
      if (state !== entry.state) {
        const aged = { ...entry, state };
        this.entries[name] = aged;
        this.onLayer(name, aged);
      }
    }
    this.onOverall(this.overall());
  }

  refreshAll() {
    for (const name of this.enabled) this.schedule(name, 0);
  }

  schedule(name, delay) {
    if (this.stopped || !this.runId || !this.enabled.has(name)) return;
    clearTimeout(this.timers[name]);
    this.timers[name] = setTimeout(() => {
      delete this.timers[name];
      void this.pollLayer(name);
    }, delay);
  }

  async pollLayer(name) {
    if (this.stopped || !this.runId || !this.enabled.has(name) || this.pending.has(name)) return;
    const [path, interval] = SPECS[name];
    if (document.hidden) { this.schedule(name, interval * 4); return; }
    const controller = new AbortController();
    this.pending.set(name, controller);
    const current = () => this.pending.get(name) === controller;
    const timeout = setTimeout(() => controller.abort(), 2500);
    const cached = this.entries[name];
    const tag = name === 'map' && cached?.state === 'STATIC' ? cached.etagTag : null;
    try {
      const response = await fetch(`/api/w2/telemetry/${path}`, {
        cache: 'no-store', signal: controller.signal, headers: tag ? { 'If-None-Match': tag } : {},
      });
      if (!current()) return;
      if (response.status === 304) {
        // Keep the static receipt as-is, and discard any unsolicited 304.
        if (!tag || response.headers.get('ETag') !== tag) this.unavailable(name, 'unexpected_304');
      } else if ([409, 503].includes(response.status)) {
        this.unavailable(name, `HTTP ${response.status}`);
      } else if (!response.ok) {
        this.unavailable(name, `HTTP ${response.status}`, 'DISCONNECTED');
      } else {
        const payload = await response.json();
        if (current()) this.accept(name, payload, response.headers.get('ETag'));
      }
    } catch (error) {
      if (current()) this.unavailable(name, String(error?.message || error), 'DISCONNECTED');
    } finally {
      clearTimeout(timeout);
      if (current()) {
        this.pending.delete(name);
        if (name === 'latest') {
          this.onOverall(this.overall());
          this.syncConfig();
        }
        this.schedule(name, interval);
      }
    }
  }

  accept(name, payload, etagTag) {
    const validation = evaluateLayer(layerContract(name, payload), {
      name, runId: this.runId, pageSource: this.source, staleMs: SPECS[name][2],
    });
    if (!validation.ok) { this.unavailable(name, validation.reason); return; }
    const sequence = payload.sequence ?? payload.layer_sequence ?? payload.version ?? null;
    let key = sequence ?? payload.hash ?? null;
    if (name === 'obstacle' && key === null) key = JSON.stringify([payload.status, payload.active, payload.pose_map]);
    if (name === 'map') key = JSON.stringify([key, payload.mode, payload.publishers]);
    const entry = {
      name, key, sequence, data: payload, runId: this.runId, source: validation.source,
      state: validation.state, baseAgeMs: validation.ageMs, receivedPerf: performance.now(),
      etagTag: validation.state === 'STATIC' ? etagTag : null, error: null,
    };
    const previous = this.entries[name];
    this.entries[name] = entry;
    if (!previous || previous.key !== key || previous.state !== entry.state || name === 'latest') this.onLayer(name, entry);
  }

  unavailable(name, reason, state = 'NOT_AVAILABLE') {
    const previous = this.entries[name];
    const entry = { name, state, data: null, source: null, baseAgeMs: null, error: reason };
    this.entries[name] = entry;
    if (previous?.state !== state || previous.error !== reason) this.onLayer(name, entry);
  }

  syncConfig() {
    if (this.stopped || this.source !== 'LIVE' || this.configApplied === this.candidatesWanted) return;
    const now = performance.now();
    if (now - this.configTriedAt < 2000) return;
    this.configTriedAt = now;
    const wanted = this.candidatesWanted;
    const binding = this.binding;
    fetch('/api/w2/telemetry/config', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ run_id: this.runId, mppi_candidates: wanted }),
      signal: AbortSignal.timeout(2500),
    }).then((response) => response.ok ? response.json() : null)
      .then((payload) => { if (binding === this.binding && payload?.ok) this.configApplied = wanted; })
      .catch(() => { /* retry on the next eligible latest poll */ });
  }
}

export default TelemetryClient;
