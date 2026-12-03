// Bridge real run/task state transitions into the existing local announcer.
// Initial state is primed silently. UNKNOWN never means normal or confirmed anomaly.
const ACTIVE = new Set(["RUNNING", "RETURNING_HOME", "PAUSING", "PAUSED"]);
const PAUSED = (task) => task.pause_ready === true || task.home_paused === true || task.phase === "PAUSED";
const ARRIVED = new Set(["OBSERVING", "VISION_WAIT", "OBS_RETRY", "DONE", "SKIPPED_DONE"]);
const CONFIRMED = new Set(["WRONG_LOCATION", "DUPLICATE"]);
const keyOf = (row) => JSON.stringify([row.station, row.t0_sim, row.t1_sim, row.attempt, row.window_file]);
const stationId = (value) => String(value || "目标").replace(/^view:/, "").replace(/[^A-Za-z0-9_.-]/g, "_").slice(0, 32) || "target";

function snapshot(status) {
  const tasks = {};
  for (const mode of ["PATROL", "AI"]) {
    const row = status[mode === "AI" ? "ai" : "patrol"] || {};
    tasks[mode] = { ...row, phase: mode === "AI" ? row.phase
      : row.state === "RUNNING" && (row.engine_phase || row.phase) === "RETURNING_HOME" ? "RETURNING_HOME" : row.state,
      observations: structuredClone(row.observations || []),
      stations: { ...(row.stations || {}) }, legs: structuredClone(row.legs || []) };
  }
  return { run: status.run_id, ready: Boolean(status.system?.nav2 && status.system?.arbiter_ready),
    stop: status.system?.stop_latched === true, tasks,
    reports: new Set((status.reports || []).map((r) => `${r.run_id}/${r.task_id}`)),
    inventory: structuredClone(status.inventory || {}), mapSlots: status.mapSlots || [], clock: status.now };
}

export function createVoiceEvents({ announcer, onText = () => {} } = {}) {
  if (typeof announcer?.notify !== "function") throw new TypeError("announcer.notify required");
  let previous = null, sequence = 0, destroyed = false;
  function emit(type, run, task, station, data = {}, unique = "") {
    const event = { id: [run, task || "system", type, unique || ++sequence].join("/"),
      type, runId: run, data };
    if (station !== undefined) event.stationId = stationId(station);
    if (announcer.notify(event)) onText(event);
  }
  return {
    update(status) {
      if (destroyed || status?.source !== "LIVE" || !status.run_id) return;
      const next = snapshot(status);
      if (!previous || previous.run !== next.run) {
        announcer.stop?.();
        previous = next;
        sequence = 0;
        return;
      }
      if (next.ready && !previous.ready) emit("SYSTEM_READY", next.run, undefined, undefined, {}, "ready");
      for (const mode of ["PATROL", "AI"]) {
        const now = next.tasks[mode], old = previous.tasks[mode];
        if (!now.task_id) continue;
        if (now.task_id !== old.task_id) {
          // New task may already contain visits: do not replay them as arrivals.
          if (ACTIVE.has(now.phase)) emit("MISSION_STARTED", next.run, now.task_id, undefined, {}, "start");
          continue;
        }
        if (PAUSED(now) && !PAUSED(old) && !next.stop) emit("MISSION_PAUSED", next.run, now.task_id, undefined, {}, next.clock);
        if (!PAUSED(now) && PAUSED(old) && ACTIVE.has(now.phase) && !next.stop) emit("MISSION_RESUMED", next.run, now.task_id, undefined, {}, next.clock);
        if (now.phase !== old.phase) {
          if (now.phase === "RETURNING_HOME" && !PAUSED(now) && !old.home_paused) emit("RETURNING_HOME", next.run, now.task_id);
          if (now.phase === "COMPLETED" && !PAUSED(now)) emit("MISSION_COMPLETED", next.run, now.task_id, undefined, {}, "complete");
          if (["FAILED", "INCOMPLETE", "ABORTED_SAFE_HOME"].includes(now.phase)) emit("MISSION_FAILED", next.run, now.task_id);
        }
        if (now.phase === "STOPPED" && next.stop && (old.phase !== "STOPPED" || !previous.stop)) {
          emit("MISSION_STOPPED", next.run, now.task_id, undefined, {}, "stop");
        }
        if (mode === "PATROL") {
          for (const [station, phase] of Object.entries(now.stations)) {
            const prior = old.stations[station];
            const label = ({obs_A1: "A", obs_A2: "B", obs_B2: "C", obs_B1: "D"})[station] || station;
            if (phase === "OBSERVING" && !ARRIVED.has(prior) && !next.stop && !PAUSED(now)) {
              emit("STATION_CAPTURING", next.run, now.task_id, label, {}, `capture/${station}`);
            }
            const failed = ["FAILED_NAV", "NAV_FAILED", "OBS_DEGRADED"];
            if (failed.includes(phase) && !failed.includes(prior) && !next.stop) {
              emit("STATION_SKIPPED", next.run, now.task_id, label, {}, `skip/${station}`);
            }
            const rows = next.mapSlots.filter((slot) => slot.station === station);
            const resolved = (slots) => slots.length > 0 && slots.every(
              (slot) => ["EMPTY", "OCCUPIED", "REVIEW_REQUIRED"].includes(slot.observationStatus));
            if (resolved(rows) && !resolved(previous.mapSlots.filter((slot) => slot.station === station)) && !next.stop) {
              const inv = next.inventory;
              const occupied = rows.filter((slot) => slot.observationStatus === "OCCUPIED");
              const verified = inv.task_id === now.task_id && inv.run_id === next.run && occupied.length > 0
                && occupied.every((row) => inv.slots?.find((slot) => slot.slot_id === row.slotId)?.verification_w268?.state === "MATCHED");
              const type = rows.some((slot) => slot.observationStatus === "REVIEW_REQUIRED")
                ? "STATION_REVIEW" : verified ? "STATION_MATCHED" : "STATION_RESULT";
              emit(type, next.run, now.task_id, label, {}, `result/${station}`);
            }
            if (phase === "NAV_RETRY" && phase !== prior) emit("NAV_RETRY", next.run, now.task_id);
          }
        } else {
          for (const leg of now.legs.slice(old.legs.length)) {
            if (leg.ok && leg.goal?.kind !== "point") emit("STATION_ARRIVED", next.run, now.task_id,
              leg.goal?.id || `target_${leg.index}`, {}, `arrival/${leg.index}`);
          }
          if (now.return_home && now.index >= (now.goals || []).length && old.index < (old.goals || []).length) {
            emit("RETURNING_HOME", next.run, now.task_id);
          }
        }
        const before = new Set(old.observations.map(keyOf));
        for (const window of now.observations) {
          const scoped = (window.target_slots || []).map((id) => (next.inventory.slots || []).find((s) => s.slot_id === id));
          const unknown = next.inventory.task_id !== now.task_id || !scoped.length
            || scoped.some((s) => !s || !["OCCUPIED", "EMPTY"].includes(s.state));
          if (mode !== "PATROL" && !before.has(keyOf(window)) && window.ok === true) emit("OBSERVATION_COMPLETED", next.run, now.task_id,
            window.station, { status: unknown ? "UNKNOWN" : undefined }, keyOf(window));
        }
      }
      const inv = next.inventory;
      if (inv.run_id === next.run && inv.task_id && Object.values(next.tasks).some((t) => t.task_id === inv.task_id)) {
        const oldKeys = new Set((previous.inventory.task_id === inv.task_id ? previous.inventory.anomalies || [] : []).map((r) => JSON.stringify(r)));
        for (const row of inv.anomalies || []) {
          // Missing/unverified observations alone are not confirmation.
          const sid = row.observed_slot || row.slot_id;
          const slot = (inv.slots || []).find((s) => s.slot_id === sid);
          if (CONFIRMED.has(row.type) && slot?.state === "OCCUPIED" && slot.object_id
              && (!row.object_id || row.object_id === slot.object_id) && !oldKeys.has(JSON.stringify(row))) {
            emit("INVENTORY_ANOMALY_CONFIRMED", next.run, inv.task_id, sid, {}, JSON.stringify(row));
          }
        }
      }
      for (const report of status.reports || []) {
        const key = `${report.run_id}/${report.task_id}`;
        if (report.run_id === next.run && !previous.reports.has(key)
            && Object.values(next.tasks).some((t) => t.task_id === report.task_id)) {
          emit("REPORT_READY", next.run, report.task_id, undefined, {}, "report");
        }
      }
      previous = next;
    },
    reset() { previous = null; sequence = 0; announcer.stop?.(); },
    destroy() { destroyed = true; previous = null; announcer.stop?.(); },
  };
}
