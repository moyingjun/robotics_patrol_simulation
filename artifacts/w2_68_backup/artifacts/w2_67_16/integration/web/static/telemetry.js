// C6 read-only telemetry client.
//
// Every layer is an atomic JSON document produced by the host-side collector
// from real ROS 2 subscriptions.  The client never invents motion: on a fetch
// failure it keeps the last frame but marks it DISCONNECTED, stops the trail
// sampler, and resumes only after a successful poll of the same run_id.
//
// run_id binding: the first payload adopts its run_id; a different run_id
// clears every layer and fires onRunChange so the page drops old trails/goals.
// Data age = server-measured file age at response time + local elapsed time.

const SPECS = {
  latest: { path: "/api/w2/telemetry/latest", interval: 200, staleMs: 1500, label: "位姿/TF" },
  scan: { path: "/api/w2/telemetry/scan", interval: 200, staleMs: 1200, label: "LaserScan" },
  plan: { path: "/api/w2/telemetry/plan", interval: 300, staleMs: 20000, label: "全局路径" },
  mppi: { path: "/api/w2/telemetry/mppi", interval: 250, staleMs: 1200, label: "MPPI" },
  candidates: { path: "/api/w2/telemetry/candidates", interval: 500, staleMs: 2000, label: "候选采样" },
  costmapLocal: { path: "/api/w2/telemetry/costmap/local", interval: 500, staleMs: 2500, label: "局部代价" },
  costmapGlobal: { path: "/api/w2/telemetry/costmap/global", interval: 1500, staleMs: 4000, label: "全局代价" },
  map: { path: "/api/w2/telemetry/map", interval: 1500, staleMs: 0, etag: true, label: "地图版本" },
  diagnostics: { path: "/api/w2/telemetry/diagnostics", interval: 1000, staleMs: 3000, label: "诊断" },
  obstacle: { path: "/api/w2/telemetry/obstacle", interval: 400, staleMs: 2000, label: "动态障碍" },
};

// Layer polling starts only for what the page shows; costmaps, candidate
// samples and the diagnostics document are demand-driven so an idle page does
// not add load to Nav2/Gazebo.
const DEFAULT_ENABLED = {
  latest: true, scan: true, plan: true, mppi: true, obstacle: true, map: true,
  candidates: false, costmapLocal: false, costmapGlobal: false, diagnostics: false,
};

export const LAYER_LABELS = Object.fromEntries(
  Object.entries(SPECS).map(([name, spec]) => [name, spec.label]));

export function formatAge(ms) {
  if (ms === null || ms === undefined || !Number.isFinite(Number(ms))) return "—";
  const value = Math.max(0, Number(ms));
  if (value < 1000) return `${Math.round(value)} ms`;
  if (value < 10000) return `${(value / 1000).toFixed(1)} s`;
  return `${Math.round(value / 1000)} s`;
}

export class TelemetryClient {
  constructor({ onLayer = () => {}, onOverall = () => {}, onRunChange = () => {} } = {}) {
    this.onLayer = onLayer;
    this.onOverall = onOverall;
    this.onRunChange = onRunChange;
    this.entries = {};
    this.timers = {};
    this.enabled = { ...DEFAULT_ENABLED };
    this.runId = null;
    this.source = null;
    this.stopped = true;
    this.downStreak = 0;
    this.lastError = null;
    this.candidatesWanted = false;
    this.configApplied = null;
    this._configTriedAt = 0;
    this._overallAt = 0;
    this._pending = new Set();
    this._visibilityBound = false;
    this._onVisible = () => {
      if (document.hidden) return;
      for (const name of Object.keys(SPECS)) {
        if (this.enabled[name]) this._schedule(name, 0);
      }
    };
  }

  start() {
    if (!this.stopped) return;
    this.stopped = false;
    if (!this._visibilityBound) {
      document.addEventListener("visibilitychange", this._onVisible);
      this._visibilityBound = true;
    }
    for (const name of Object.keys(SPECS)) {
      if (this.enabled[name]) this._schedule(name, 0);
    }
  }

  stop() {
    this.stopped = true;
    for (const name of Object.keys(this.timers)) {
      clearTimeout(this.timers[name]);
      delete this.timers[name];
    }
    if (this._visibilityBound) {
      document.removeEventListener("visibilitychange", this._onVisible);
      this._visibilityBound = false;
    }
  }

  setEnabled(name, enabled) {
    if (!(name in SPECS)) return;
    const next = Boolean(enabled);
    if (this.enabled[name] === next) return;
    this.enabled[name] = next;
    if (next) {
      this._schedule(name, 0);
    } else {
      clearTimeout(this.timers[name]);
      delete this.timers[name];
    }
  }

  /** MPPI candidates exist only while a subscriber is attached; ask the
   *  collector to subscribe when the layer is on, release it when off. */
  setCandidates(enabled) {
    this.candidatesWanted = Boolean(enabled);
    this.setEnabled("candidates", Boolean(enabled));
    this._syncConfig();
  }

  get(name) {
    return this.entries[name] || null;
  }

  ageMs(name) {
    const entry = this.entries[name];
    if (!entry) return null;
    return entry.baseAgeMs + (performance.now() - entry.receivedPerf);
  }

  layerState(name) {
    const entry = this.entries[name];
    if (!entry) return "NOT_AVAILABLE";
    if (entry.state === "LIVE" && !SPECS[name]?.etag) {
      const age = this.ageMs(name);
      if (age !== null && age > (SPECS[name]?.staleMs || 0)) return "STALE";
    }
    return entry.state;
  }

  overall() {
    if (this.downStreak >= 2) {
      return { state: "DISCONNECTED", error: this.lastError,
               ageMs: this.ageMs("latest"), runId: this.runId, source: this.source };
    }
    const latest = this.entries.latest;
    if (!latest) {
      return { state: this.lastError ? "DISCONNECTED" : "NOT_AVAILABLE",
               error: this.lastError, ageMs: null, runId: this.runId, source: null };
    }
    return {
      state: this.layerState("latest"),
      error: this.lastError,
      ageMs: this.ageMs("latest"),
      runId: this.runId,
      source: latest.source,
    };
  }

  // ------------------------------------------------------------- internals --
  _schedule(name, delay) {
    if (this.stopped || !this.enabled[name]) return;
    clearTimeout(this.timers[name]);
    this.timers[name] = setTimeout(() => {
      delete this.timers[name];
      this._poll(name);
    }, Math.max(0, delay));
  }

  async _poll(name) {
    if (this.stopped || !this.enabled[name]) return;
    if (document.hidden) {
      this._schedule(name, SPECS[name].interval * 4);
      return;
    }
    const spec = SPECS[name];
    let result;
    try {
      result = await this._fetch(spec, this.entries[name]?.etagTag);
    } catch (error) {
      this._fail(name, error);
      this._schedule(name, Math.max(spec.interval, 500));
      return;
    }
    if (result.notModified) {
      const previous = this.entries[name];
      if (previous) {
        const entry = {
          ...previous,
          state: "LIVE",
          receivedPerf: performance.now(),
          receivedEpoch: Date.now(),
          fetchedAt: Date.now(),
          notModified: true,
          error: null,
        };
        this.entries[name] = entry;
        this.onLayer(name, entry);
      }
    } else if (result.errorPayload) {
      const previous = this.entries[name];
      const entry = {
        name,
        state: result.errorPayload.state || "NOT_AVAILABLE",
        data: previous?.data ?? null,
        sequence: previous?.sequence ?? null,
        source: previous?.source ?? null,
        baseAgeMs: previous ? previous.baseAgeMs + (performance.now() - previous.receivedPerf) : 0,
        receivedPerf: performance.now(),
        receivedEpoch: Date.now(),
        fetchedAt: Date.now(),
        error: result.errorPayload.error || `HTTP ${result.status}`,
      };
      this.entries[name] = entry;
      if (previous?.state !== entry.state || !previous) this.onLayer(name, entry);
    } else {
      try {
        this._accept(name, result.payload, result.etagTag);
      } catch (error) {
        this._fail(name, error);
      }
    }
    if (name === "latest") {
      this.lastError = null;
      this.downStreak = 0;
    }
    this._emitOverall();
    this._schedule(name, spec.interval);
  }

  _accept(name, payload, etagTag) {
    if (!payload || typeof payload !== "object") {
      throw new Error("empty telemetry payload");
    }
    const runId = payload.run_id;
    if (runId && this.runId && runId !== this.runId) {
      this._adoptRun(runId);
    } else if (runId && !this.runId) {
      this._adoptRun(runId);
    }
    const entry = {
      name,
      state: "LIVE",
      data: payload,
      runId: payload.run_id || this.runId,
      sequence: payload.sequence ?? payload.layer_sequence ?? payload.version ?? null,
      source: payload.source || "LIVE",
      frame_id: payload.frame_id || payload.frame || null,
      stamp_sim: payload.stamp_sim_s ?? payload.sim_now_s ?? null,
      produced_at: payload.produced_at ?? payload.served_at ?? null,
      baseAgeMs: Math.max(Number(payload.served_file_age_ms ?? 0),
                          Number(payload.data_age_ms ?? 0)),
      receivedPerf: performance.now(),
      receivedEpoch: Date.now(),
      fetchedAt: Date.now(),
      etagTag: etagTag || null,
      error: null,
    };
    const spec = SPECS[name];
    if (!spec.etag && entry.baseAgeMs > spec.staleMs) entry.state = "STALE";
    // Data identity: the collector's own sequence/version/hash.  Obstacle
    // status has no sequence, so its short status+pose tuple is the identity.
    entry.key = payload.sequence ?? payload.layer_sequence ?? payload.version
      ?? payload.hash
      ?? (name === "obstacle"
        ? `${payload.status}|${payload.active}|${payload.pose_map?.join?.(",") ?? ""}`
        : null);
    const previous = this.entries[name];
    const changed = !previous
      || previous.key !== entry.key
      || previous.state !== entry.state;
    this.entries[name] = entry;
    if (changed || name === "latest") this.onLayer(name, entry);
  }

  _fail(name, error) {
    const previous = this.entries[name];
    const entry = {
      name,
      state: "DISCONNECTED",
      data: previous?.data ?? null,
      sequence: previous?.sequence ?? null,
      source: previous?.source ?? null,
      baseAgeMs: previous
        ? previous.baseAgeMs + (performance.now() - previous.receivedPerf)
        : 0,
      receivedPerf: performance.now(),
      receivedEpoch: Date.now(),
      fetchedAt: Date.now(),
      error: String(error?.message || error),
      etagTag: previous?.etagTag || null,
    };
    this.entries[name] = entry;
    if (previous?.state !== "DISCONNECTED") this.onLayer(name, entry);
    if (name === "latest") {
      this.downStreak += 1;
      this.lastError = entry.error;
    }
    this._emitOverall();
  }

  _adoptRun(runId) {
    const previous = this.runId;
    this.runId = runId;
    this.entries = {};
    this.configApplied = null;
    this._configTriedAt = 0;
    this.onRunChange(runId, previous);
    this._syncConfig();
  }

  _emitOverall() {
    const now = performance.now();
    if (now - this._overallAt < 120) return;
    this._overallAt = now;
    this.onOverall(this.overall());
  }

  _syncConfig() {
    if (!this.runId) return;
    if (this.configApplied === this.candidatesWanted) return;
    const now = performance.now();
    if (now - this._configTriedAt < 2000) return;
    this._configTriedAt = now;
    const wanted = this.candidatesWanted;
    fetch("/api/w2/telemetry/config", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ run_id: this.runId, mppi_candidates: wanted }),
    }).then((response) => response.json().catch(() => ({})))
      .then((payload) => {
        if (payload?.ok) this.configApplied = wanted;
      })
      .catch(() => { /* retried on the next latest poll */ });
  }

  async _fetch(spec, etagTag) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 2500);
    try {
      const headers = {};
      if (spec.etag && etagTag) headers["If-None-Match"] = etagTag;
      const response = await fetch(spec.path, {
        cache: "no-store",
        headers,
        signal: controller.signal,
      });
      if (response.status === 304) {
        return { notModified: true };
      }
      let payload = null;
      try {
        payload = await response.json();
      } catch {
        payload = null;
      }
      if (response.status === 503) {
        return { errorPayload: payload || { state: "NOT_AVAILABLE" }, status: 503 };
      }
      if (!response.ok) {
        if (response.status === 409 && payload) {
          // Run changed under us: drop the binding and let the next poll
          // adopt the new run instead of displaying another run's data.
          this.runId = null;
          this.entries = {};
        }
        throw new Error(payload?.error || `HTTP ${response.status}`);
      }
      if (!payload) throw new Error("invalid JSON");
      return { payload, etagTag: response.headers.get("ETag") };
    } finally {
      clearTimeout(timer);
    }
  }

  /** Trigger one immediate poll of every enabled layer (used after a config
   *  change or by the acceptance driver). */
  refreshAll() {
    for (const name of Object.keys(SPECS)) {
      if (this.enabled[name]) this._schedule(name, 0);
    }
  }
}

export default TelemetryClient;
