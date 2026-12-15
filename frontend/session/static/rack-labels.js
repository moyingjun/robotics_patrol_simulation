// ABCD are display names. APIs, map data and evidence use the internal IDs.
const DISPLAY_RACK = { A1: "A", A2: "B", B2: "C", B1: "D" };

export function rackLabel(id) {
  return typeof id === "string" && Object.hasOwn(DISPLAY_RACK, id) ? DISPLAY_RACK[id] : null;
}

function slotParts(id) {
  const match = typeof id === "string" && /^([A-Z][0-9])-L([12])-C([12])$/.exec(id);
  if (!match) return null;
  const [, rack, level, column] = match;
  const label = rackLabel(rack);
  return label ? {label, level, column} : null;
}

export function displaySlot(id) {
  const slot = slotParts(id);
  return slot ? `${slot.label}-L${slot.level}-C${slot.column}` : String(id || "");
}

export function describeSlot(id) {
  const slot = slotParts(id);
  if (!slot) return null;
  // Directions are relative to an observer facing the front of the rack.
  return `${slot.label} 架 · ${slot.level === "1" ? "下层" : "上层"}${slot.column === "1" ? "左" : "右"}格`;
}
