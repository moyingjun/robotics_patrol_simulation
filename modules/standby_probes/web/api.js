// Contract adapter for the frozen W2.67-15-S2 API (v1).
// Only the paths listed in S2_API_CONTRACT.md are called.  Optional display
// fields that the contract does not currently return are treated as absent,
// never invented as backend endpoints.

const API_ROOT = "/api/s2";

export const BINDING_FIELDS = [
  "run_id",
  "task_id",
  "revision",
  "map_digest",
  "compile_id",
  "cost_epoch",
  "matrix_digest",
  "route_digest",
  "path_archive_digest",
  "permit_generation",
];

export class ApiError extends Error {
  constructor(status, payload, fallback) {
    const code = payload?.error?.code ?? `HTTP_${status}`;
    const message = payload?.error?.message ?? fallback ?? "请求失败";
    super(`${code} · ${message}`);
    this.name = "ApiError";
    this.status = status;
    this.code = code;
    this.payload = payload;
  }
}

async function request(path, options = {}) {
  const response = await fetch(API_ROOT + path, {
    cache: "no-store",
    ...options,
    signal: AbortSignal.timeout(options.timeoutMs ?? 10000),
  });
  let payload = null;
  try {
    payload = await response.json();
  } catch {
    throw new ApiError(response.status, null, `服务器响应不是有效 JSON（HTTP ${response.status}）`);
  }
  if (!response.ok) throw new ApiError(response.status, payload);
  return payload;
}

function post(path, body) {
  return request(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
}

const asArray = (value) => (Array.isArray(value) ? value : []);
const asInt = (value, fallback = 0) => (Number.isFinite(Number(value)) ? Math.round(Number(value)) : fallback);
const asNumber = (value, fallback = null) => (
  value === null || value === undefined || value === ""
    ? fallback
    : (Number.isFinite(Number(value)) ? Number(value) : fallback)
);
const asText = (value, fallback = "") => (typeof value === "string" ? value : fallback);

export function normalizePoint(point) {
  if (!point || typeof point !== "object") return null;
  const x = point.x_mm ?? point.x;
  const y = point.y_mm ?? point.y;
  if (!Number.isFinite(Number(x)) || !Number.isFinite(Number(y))) return null;
  return { x_mm: Math.round(Number(x)), y_mm: Math.round(Number(y)) };
}

export function normalizePose(pose) {
  const point = normalizePoint(pose) ?? { x_mm: 0, y_mm: 0 };
  return { ...point, yaw_urad: asInt(pose?.yaw_urad ?? pose?.yaw ?? 0) };
}

export function normalizePolygon(value) {
  const source = Array.isArray(value) ? value : asArray(value?.points);
  return source.map(normalizePoint).filter(Boolean);
}

export function normalizeMap(raw) {
  if (!raw || typeof raw !== "object") throw new Error("地图数据缺失");
  const width = asInt(raw.width);
  const height = asInt(raw.height);
  const resolution = asInt(raw.resolution_mm, 50);
  if (!width || !height || !resolution) throw new Error("地图尺寸或分辨率无效");
  return {
    frameId: asText(raw.frame_id, "map"),
    mapDigest: asText(raw.map_digest ?? raw.digest, ""),
    width,
    height,
    resolutionMm: resolution,
    originXmm: asInt(raw.origin_x_mm),
    originYmm: asInt(raw.origin_y_mm),
    occupancy: asArray(raw.occupancy).map((value) => asInt(value, -1)),
  };
}

export function normalizeContext(raw) {
  if (!raw || typeof raw !== "object") throw new Error("场景上下文为空");
  const map = normalizeMap(raw.map);
  const rawStations = asArray(raw.stations);
  const rawSlots = asArray(raw.slots);
  const stations = rawStations.map((station, index) => {
    const label = asText(station.label) || String.fromCharCode(65 + index);
    return {
      id: asText(station.id),
      internalId: asText(station.internal_id, asText(station.id)),
      label,
      name: asText(station.name, `${label} 货架观察站`),
      rackId: asText(station.rack_id, ""),
      displayOrder: asInt(station.display_order, index + 1),
      pose: normalizePose(station.pose),
      slotIds: asArray(station.slot_ids).map(String),
    };
  }).filter((station) => station.id);
  const slots = rawSlots.map((slot, index) => {
    const slotId = asText(slot.slot_id ?? slot.id);
    const stationId = asText(slot.station_id);
    const station = stations.find((item) => item.id === stationId || item.slotIds.includes(slotId));
    return {
      index,
      slotId,
      rackId: asText(slot.rack_id, slotId.split("-")[0] ?? ""),
      level: asText(slot.level, slotId.split("-")[1] ?? ""),
      column: asText(slot.column, slotId.split("-")[2] ?? ""),
      stationId: stationId || station?.id || "",
      pose: normalizePose(slot.pose ?? slot.map_pose),
      displayOffsetYmm: asInt(slot.display_offset_y_mm),
      skuId: asText(slot.sku_id),
      skuName: asText(slot.sku_name, "未登记 SKU"),
      rackFootprint: slot.rack_footprint ?? null,
    };
  }).filter((slot) => slot.slotId);
  const racks = asArray(raw.racks).map((rack) => ({
    rackId: asText(rack.rack_id ?? rack.id),
    label: asText(rack.label, asText(rack.rack_id ?? rack.id)),
    footprint: rack.footprint ?? null,
    center: rack.center ? normalizePoint(rack.center) : null,
  })).filter((rack) => rack.rackId);
  let examplePolygon = normalizePolygon(raw.example_polygon);
  if (!examplePolygon.length) {
    // A rectangular fallback is only used when the backend did not send the
    // contract's full-region example; it is displayed as an editable draft.
    examplePolygon = [
      { x_mm: 450, y_mm: -2150 },
      { x_mm: 4750, y_mm: -2150 },
      { x_mm: 4750, y_mm: 2150 },
      { x_mm: 450, y_mm: 2150 },
    ];
  }
  return {
    raw,
    schema: asText(raw.schema),
    evidenceLevel: asText(raw.evidence_level, "UNKNOWN"),
    runId: asText(raw.run_id),
    mapDigest: asText(raw.map_digest, map.mapDigest),
    map,
    home: normalizePose(raw.home),
    examplePolygon,
    racks,
    slots,
    stations,
    extensions: raw.ui ?? {},
  };
}

export function normalizeInventorySlot(raw, catalog = {}) {
  const slotId = asText(raw?.slot_id ?? catalog.slotId);
  return {
    slotId,
    rackId: asText(raw?.rack_id, catalog.rackId),
    level: asText(raw?.level, catalog.level),
    column: asText(raw?.column, catalog.column),
    stationId: asText(raw?.station_id, catalog.stationId),
    state: ["OCCUPIED", "EMPTY", "UNKNOWN"].includes(raw?.state) ? raw.state : "UNKNOWN",
    checked: Boolean(raw?.checked),
    observing: Boolean(raw?.observing),
    objectId: raw?.object_id ?? null,
    skuId: asText(raw?.sku_id, catalog.skuId),
    skuName: asText(raw?.sku_name, catalog.skuName ?? "未登记 SKU"),
    markerId: raw?.marker_id ?? null,
    placardMarkerId: raw?.placard_marker_id ?? null,
    unknownReason: raw?.unknown_reason ?? null,
    lastSeenSim: asNumber(raw?.last_seen_sim),
    lastDecidableSim: asNumber(raw?.last_decidable_sim),
    lastObservedAt: raw?.last_observed_at ?? null,
    anomalyTypes: asArray(raw?.anomaly_types).map(String),
    evidence: raw?.evidence ?? null,
  };
}

export function normalizeInventory(raw) {
  if (!raw || typeof raw !== "object") return null;
  const slots = asArray(raw.slots).map((slot) => normalizeInventorySlot(slot));
  const counts = raw.counts && typeof raw.counts === "object" ? {
    OCCUPIED: asInt(raw.counts.OCCUPIED),
    EMPTY: asInt(raw.counts.EMPTY),
    UNKNOWN: asInt(raw.counts.UNKNOWN),
    CHECKED: asInt(raw.counts.CHECKED, slots.filter((slot) => slot.checked).length),
    TOTAL: asInt(raw.counts.TOTAL, slots.length),
  } : {
    OCCUPIED: slots.filter((slot) => slot.checked && slot.state === "OCCUPIED").length,
    EMPTY: slots.filter((slot) => slot.checked && slot.state === "EMPTY").length,
    UNKNOWN: slots.filter((slot) => slot.checked && slot.state === "UNKNOWN").length,
    CHECKED: slots.filter((slot) => slot.checked).length,
    TOTAL: slots.length,
  };
  return {
    ...raw,
    scenario: asText(raw.scenario),
    counts,
    anomalies: asArray(raw.anomalies),
    slots,
    framesUsed: raw.frames_used ?? null,
    source: asText(raw.source, "未提供"),
  };
}

export function normalizeStatus(raw) {
  if (!raw || typeof raw !== "object") throw new Error("任务状态为空");
  const stations = asArray(raw.stations).map((station) => ({
    id: asText(station.id),
    label: asText(station.label),
    name: asText(station.name),
    orderIndex: asInt(station.order_index, 0),
    state: asText(station.state, "PENDING"),
    navStatus: asText(station.nav_status, "NOT_STARTED"),
    observationStatus: asText(station.observation_status, "NOT_STARTED"),
    slotsTotal: asInt(station.slots_total, 4),
    slotsObserved: asInt(station.slots_observed, 0),
    observationWindowS: asNumber(station.observation_window_s),
    arrivalSimS: asNumber(station.arrival_sim_s),
    slotIds: asArray(station.slot_ids).map(String),
  })).filter((station) => station.id);
  const current = raw.current_station && typeof raw.current_station === "object" ? {
    id: asText(raw.current_station.id),
    label: asText(raw.current_station.label),
    name: asText(raw.current_station.name),
    state: asText(raw.current_station.state),
    orderIndex: asInt(raw.current_station.order_index, 0),
  } : null;
  const robot = raw.robot && typeof raw.robot === "object" ? {
    pose: normalizePose(raw.robot.pose),
    source: asText(raw.robot.source),
    note: asText(raw.robot.note),
  } : null;
  const progressRaw = raw.progress && typeof raw.progress === "object" ? raw.progress : {};
  const progress = {
    stationsTotal: asInt(progressRaw.stations_total, 4),
    stationsDone: asInt(progressRaw.stations_done, 0),
    stationsRemaining: asInt(progressRaw.stations_remaining, 4),
    slotsTotal: asInt(progressRaw.slots_total, 16),
    slotsChecked: asInt(progressRaw.slots_checked, 0),
    slotsDecided: asInt(progressRaw.slots_decided, 0),
    percent: asInt(progressRaw.percent, 0),
  };
  const perception = raw.perception && typeof raw.perception === "object" ? {
    ...raw.perception,
    records: asArray(raw.perception.records).map((record) => ({
      ...record,
      recordId: asText(record.record_id ?? record.id),
      stationId: asText(record.station_id),
      label: asText(record.label),
      stationName: asText(record.station_name),
      status: asText(record.status, "UNKNOWN"),
      framesProcessed: asInt(record.frames_processed, 0),
      markers: asInt(record.markers, 0),
      decidableSlots: asInt(record.decidable_slots, 0),
      slotsTotal: asInt(record.slots_total, 4),
      anomalies: asArray(record.anomalies),
      cameraUrl: asText(record.camera_url),
    })),
  } : { records: [] };
  const camera = raw.camera && typeof raw.camera === "object" ? {
    url: asText(raw.camera.url),
    stationId: asText(raw.camera.station_id),
    label: asText(raw.camera.label),
    source: asText(raw.camera.source),
    capturedSim: asNumber(raw.camera.captured_sim),
    current: Boolean(raw.camera.current),
  } : null;
  return {
    raw,
    schema: asText(raw.schema),
    evidenceLevel: asText(raw.evidence_level, "UNKNOWN"),
    runId: asText(raw.run_id),
    status: asText(raw.status, "IDLE"),
    phase: asText(raw.phase, ""),
    binding: raw.binding && typeof raw.binding === "object" ? raw.binding : null,
    executionId: raw.execution_id ? String(raw.execution_id) : null,
    currentStation: current,
    home: raw.home ? normalizePose(raw.home) : null,
    mapDigest: asText(raw.map_digest),
    stations,
    robot,
    progress,
    inventory: normalizeInventory(raw.inventory),
    perception,
    camera,
    anomalies: asArray(raw.anomalies),
    evidence: raw.evidence && typeof raw.evidence === "object" ? raw.evidence : null,
    error: raw.error && typeof raw.error === "object" ? raw.error : null,
    stop: raw.stop && typeof raw.stop === "object" ? raw.stop : null,
    pause: raw.pause && typeof raw.pause === "object" ? raw.pause : null,
    checkpoint: raw.checkpoint && typeof raw.checkpoint === "object" ? raw.checkpoint : null,
    startedAt: raw.started_at ?? null,
    finishedAt: raw.finished_at ?? null,
    updatedAt: raw.updated_at ?? null,
    mock: raw.mock ?? null,
  };
}

export function normalizePreview(raw) {
  if (!raw || typeof raw !== "object" || !raw.binding) throw new Error("预览响应缺少 binding");
  const routeRaw = raw.route;
  if (!routeRaw || typeof routeRaw !== "object") throw new Error("预览响应缺少 route");
  const legs = asArray(routeRaw.legs).map((leg, index) => ({
    legId: asText(leg.leg_id, `leg-${index + 1}`),
    index: asInt(leg.index, index + 1),
    from: asText(leg.from),
    to: asText(leg.to),
    role: asText(leg.role, "VISIT"),
    lengthMm: asInt(leg.length_mm),
    points: asArray(leg.points).map(normalizePoint).filter(Boolean),
    navStatus: asText(leg.nav_status, "SUCCEEDED"),
    evidenceRef: asText(leg.evidence_ref),
  }));
  if (!legs.length) throw new Error("预览路线没有分段");
  const stations = asArray(raw.stations).map((station, index) => ({
    id: asText(station.id),
    internalId: asText(station.internal_id, asText(station.id)),
    label: asText(station.label, String.fromCharCode(65 + index)),
    name: asText(station.name, `${String.fromCharCode(65 + index)} 观察站`),
    pose: normalizePose(station.pose),
    slotIds: asArray(station.slot_ids).map(String),
  })).filter((station) => station.id);
  const edges = asArray(raw.matrix?.edges);
  return {
    raw,
    schema: asText(raw.schema),
    evidenceLevel: asText(raw.evidence_level, "UNKNOWN"),
    status: asText(raw.status, "PREVIEWED"),
    expiresInS: asNumber(raw.expires_in_s, 120),
    binding: raw.binding,
    stations,
    matrix: {
      ...(raw.matrix ?? {}),
      edges,
      digest: asText(raw.matrix?.digest),
      counts: raw.matrix?.counts ?? null,
    },
    route: {
      algorithm: asText(routeRaw.algorithm, "EXACT_DP"),
      algorithmVersion: asText(routeRaw.algorithm_version),
      costBasis: asText(routeRaw.cost_basis, "UNKNOWN"),
      source: asText(routeRaw.source, "UNKNOWN"),
      order: asArray(routeRaw.order).map(String),
      legs,
      totalLengthMm: asInt(routeRaw.total_length_mm, legs.reduce((sum, leg) => sum + leg.lengthMm, 0)),
      inputDigest: asText(routeRaw.input_digest),
      outputDigest: asText(routeRaw.output_digest),
      matrixDigest: asText(routeRaw.matrix_digest),
      pathArchiveDigest: asText(routeRaw.path_archive_digest),
      trail: asArray(routeRaw.trail).map(normalizePoint).filter(Boolean),
    },
    archiveRef: raw.archive_ref ?? null,
    notes: asArray(raw.notes).map(String),
  };
}

export function sameBinding(left, right) {
  return Boolean(left && right && BINDING_FIELDS.every((key) => left[key] !== undefined && left[key] === right[key]));
}

export const api = {
  getContext: () => request("/context"),
  getStatus: () => request("/status"),
  preview: (body) => post("/preview", body),
  confirm: (binding) => post("/confirm", { binding }),
  execute: (binding, confirmationId) => post("/execute", {
    binding,
    confirmation_id: confirmationId,
  }),
  pause: (runId, executionId) => post("/pause", { run_id: runId, execution_id: executionId }),
  resume: (runId, executionId) => post("/resume", { run_id: runId, execution_id: executionId }),
  stop: (runId) => post("/stop", { run_id: runId }),
  finish: (runId) => post("/finish", { run_id: runId }),
};
