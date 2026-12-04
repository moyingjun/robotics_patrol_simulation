/**
 * provenance.mjs -- pure provenance evaluation for live control-plane layers.
 *
 * No fetching, no DOM, no ROS. This module is a pure function that compares a
 * candidate packet (as delivered by the control plane / gateway) against the
 * authoritative status fields supplied by the caller.
 *
 * Public API:
 *   evaluateLayer(payload, { name, runId, pageSource, staleMs })
 *     -> { ok, state, source, ageMs, reason }
 *
 * Contract summary
 * ----------------
 * - The caller's `runId` is the authoritative run id. `payload.run_id` MUST be
 *   an explicit non-blank string equal to it. Missing/foreign -> rejected.
 * - `payload.source` MUST be one of LIVE | ARCHIVE | MOCK. `pageSource` MUST be
 *   that same value (page/source must agree). Missing/unknown/mismatch ->
 *   rejected.
 * - `payload.available === false` or `payload.state === 'NOT_AVAILABLE'` ->
 *   rejected ("not_available").
 * - `payload.mode` MUST be present and one of LIVE | ARCHIVE | MOCK | STATIC_MAP.
 *   Mode and source must agree (STATIC_MAP pairs with LIVE). Mismatch ->
 *   rejected.
 * - Static-map exception: only `name === 'map'` with `mode === 'STATIC_MAP'`
 *   yields `state === 'STATIC'` (age is optional / null allowed). Any other
 *   name with STATIC_MAP is rejected.
 * - ARCHIVE / MOCK successes NEVER report LIVE state; they report their own
 *   source as the state. Age is optional (invalid/null ages are simply omitted,
 *   never coerced to zero).
 * - A valid LIVE dynamic layer needs at least one finite, non-negative numeric
 *   `served_file_age_ms` or `data_age_ms`. When both are valid the higher is
 *   used. `null`/`undefined` are "absent" (never zero); any *supplied* non-null,
 *   invalid age (NaN, string, boolean, negative, Infinity) is rejected.
 * - LIVE dynamic state is STALE when the chosen age strictly exceeds the
 *   caller's `staleMs`, otherwise LIVE. `staleMs` must be a finite non-negative
 *   number; an invalid threshold fails closed (rejected).
 * - Online SLAM map is dynamic even when it advertises ETag/304, because its
 *   mode is LIVE, not STATIC_MAP.
 *
 * Rejections always return:
 *   { ok: false, state: 'NOT_AVAILABLE', source: null, ageMs: null, reason }
 * where `reason` is a stable string (see REASONS).
 * Successes return `reason: null`.
 */

const SOURCES = new Set(['LIVE', 'ARCHIVE', 'MOCK']);

/**
 * Expected `source` for each known `payload.mode`.
 * A static map is served from the live control plane, hence STATIC_MAP -> LIVE.
 */
const MODE_SOURCE = new Map([
  ['LIVE', 'LIVE'],
  ['ARCHIVE', 'ARCHIVE'],
  ['MOCK', 'MOCK'],
  ['STATIC_MAP', 'LIVE'],
]);

/** Stable rejection reason strings. */
export const REASONS = Object.freeze({
  MISSING_PAYLOAD: 'missing_payload',
  MISSING_RUN_ID: 'missing_run_id',
  FOREIGN_RUN_ID: 'foreign_run_id',
  MISSING_SOURCE: 'missing_source',
  UNKNOWN_SOURCE: 'unknown_source',
  SOURCE_MISMATCH: 'source_mismatch',
  NOT_AVAILABLE: 'not_available',
  MISSING_MODE: 'missing_mode',
  UNKNOWN_MODE: 'unknown_mode',
  MODE_NOT_ALLOWED: 'mode_not_allowed',
  MODE_SOURCE_MISMATCH: 'mode_source_mismatch',
  MISSING_AGE: 'missing_age',
  INVALID_AGE: 'invalid_age',
  INVALID_STALE_MS: 'invalid_stale_ms',
});

const AGE_KEYS = ['served_file_age_ms', 'data_age_ms'];

function reject(reason) {
  return { ok: false, state: 'NOT_AVAILABLE', source: null, ageMs: null, reason };
}

function isNonBlankString(value) {
  return typeof value === 'string' && value.trim() !== '';
}

function isPresent(value) {
  return value !== null && value !== undefined;
}

function isValidAge(value) {
  return typeof value === 'number' && Number.isFinite(value) && value >= 0;
}

/**
 * Collect the valid ages from a packet for the LIVE dynamic path.
 * Returns { age } or { error }.
 */
function evaluateLiveAge(payload) {
  const ages = [];
  for (const key of AGE_KEYS) {
    const raw = payload[key];
    if (!isPresent(raw)) continue; // absent/null is not zero
    if (!isValidAge(raw)) return { error: REASONS.INVALID_AGE };
    ages.push(raw);
  }
  if (ages.length === 0) return { error: REASONS.MISSING_AGE };
  return { age: Math.max(...ages) };
}

/**
 * Best-effort age for ARCHIVE / MOCK, where age is optional. Invalid or absent
 * ages are omitted (null) rather than treated as zero or causing rejection.
 */
function optionalAge(payload) {
  const ages = [];
  for (const key of AGE_KEYS) {
    const raw = payload[key];
    if (isPresent(raw) && isValidAge(raw)) ages.push(raw);
  }
  if (ages.length === 0) return null;
  return Math.max(...ages);
}

/**
 * Evaluate a layer packet against the authoritative status.
 *
 * @param {object} payload candidate packet
 * @param {{name?: string, runId?: string, pageSource?: string, staleMs?: number}} options
 * @returns {{ok: boolean, state: string, source: (string|null), ageMs: (number|null), reason: (string|null)}}
 */
export function evaluateLayer(payload, options = {}) {
  const opts = options || {};
  const { name, runId, pageSource, staleMs } = opts;

  // 1. Payload shape + authoritative run id.
  if (!payload || typeof payload !== 'object' || Array.isArray(payload)) {
    return reject(REASONS.MISSING_PAYLOAD);
  }
  if (!isNonBlankString(runId)) return reject(REASONS.MISSING_RUN_ID);
  if (!isNonBlankString(payload.run_id)) return reject(REASONS.MISSING_RUN_ID);
  if (payload.run_id !== runId) return reject(REASONS.FOREIGN_RUN_ID);

  // 2. Source is known and the page agrees with the packet.
  const source = payload.source;
  if (!isPresent(source)) return reject(REASONS.MISSING_SOURCE);
  if (typeof source !== 'string' || !SOURCES.has(source)) {
    return reject(REASONS.UNKNOWN_SOURCE);
  }
  if (source !== pageSource) return reject(REASONS.SOURCE_MISMATCH);

  // 3. Explicit unavailability from the control plane.
  if (payload.available === false || payload.state === 'NOT_AVAILABLE') {
    return reject(REASONS.NOT_AVAILABLE);
  }

  // 4. Mode must be known and agree with the source.
  const mode = payload.mode;
  if (!isPresent(mode)) return reject(REASONS.MISSING_MODE);
  if (typeof mode !== 'string' || !MODE_SOURCE.has(mode)) {
    return reject(REASONS.UNKNOWN_MODE);
  }

  // 5. Static-map exception: only for the map layer, and only STATIC_MAP mode.
  if (mode === 'STATIC_MAP') {
    if (name !== 'map') return reject(REASONS.MODE_NOT_ALLOWED);
    if (MODE_SOURCE.get(mode) !== source) {
      return reject(REASONS.MODE_SOURCE_MISMATCH);
    }
    return { ok: true, state: 'STATIC', source, ageMs: null, reason: null };
  }

  if (MODE_SOURCE.get(mode) !== source) {
    return reject(REASONS.MODE_SOURCE_MISMATCH);
  }

  // 6. ARCHIVE / MOCK: never LIVE state; age optional.
  if (source === 'ARCHIVE' || source === 'MOCK') {
    return { ok: true, state: source, source, ageMs: optionalAge(payload), reason: null };
  }

  // 7. LIVE dynamic: requires a valid age and a valid stale threshold.
  const ageResult = evaluateLiveAge(payload);
  if (ageResult.error) return reject(ageResult.error);
  if (!(typeof staleMs === 'number' && Number.isFinite(staleMs) && staleMs >= 0)) {
    return reject(REASONS.INVALID_STALE_MS);
  }
  const age = ageResult.age;
  return {
    ok: true,
    state: age > staleMs ? 'STALE' : 'LIVE',
    source: 'LIVE',
    ageMs: age,
    reason: null,
  };
}

export default evaluateLayer;
