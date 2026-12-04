// Normalized evidence is the only source for these counts and photo links.
const terminalLabels = Object.freeze({
  COMPLETED: "巡检完成", INCOMPLETE: "巡检结束，部分货位未完成",
  ABORTED_SAFE_HOME: "导航受阻，已安全中止", STOPPED: "巡检已停止",
  FAILED: "巡检未完成", ERROR: "巡检未完成",
});
const statuses = Object.freeze({
  OCCUPIED: "有货", EMPTY: "空置", PENDING: "待确认",
  REVIEW_REQUIRED: "需复核", UNOBSERVED: "未观察",
});

export function summarizePatrol(status, snapshot) {
  if (!status || !snapshot?.task_id || snapshot.run_id !== status.run_id
      || snapshot.task_id !== status.task_id) return null;
  const patrol = status.patrol || {};
  if (patrol.home_paused && patrol.task_id === snapshot.task_id) return null;
  const report = status.reports?.find((row) => row.run_id === snapshot.run_id
    && row.task_id === snapshot.task_id && Object.hasOwn(terminalLabels, row.state));
  if (!report) return null;
  const counts = Object.fromEntries(Object.keys(statuses).map((code) => [code, 0]));
  for (const row of snapshot.slots || []) {
    if (Object.hasOwn(counts, row.status)) counts[row.status] += 1;
  }
  return {
    run_id: snapshot.run_id, task_id: snapshot.task_id, source: status.evidence_origin || status.source,
    title: terminalLabels[report.state], terminal: report.state, counts,
    windows: report.observation?.completed_windows ?? null,
    reason: report.mode === "PATROL" && patrol.task_id === snapshot.task_id ? patrol.terminal_note : null,
  };
}

export function mountPatrolSummary({host, onSelect, photoOf, stationLabel}) {
  let previous = "";
  function element(tag, text, className) {
    const node = document.createElement(tag);
    if (text) node.textContent = text;
    if (className) node.className = className;
    return node;
  }
  return (status, snapshot) => {
    const report = summarizePatrol(status, snapshot);
    const seen = new Set();
    const photos = [];
    if (report) {
      for (const row of snapshot.slots) {
        const photo = photoOf(row, snapshot);
        if (!photo || seen.has(photo.file)) continue;
        seen.add(photo.file);
        photos.push({slot: row.slot_id, station: stationLabel(photo.station_id), id: photo.capture_id});
      }
    }
    const signature = JSON.stringify([report, photos]);
    if (previous === signature) return;
    previous = signature;
    host.replaceChildren();
    host.hidden = !report;
    if (!report) return;
    host.dataset.terminal = report.terminal;
    const archived = report.source === "ARCHIVE";
    host.append(element("h2", archived ? "归档巡检简报" : "本次巡检简报"), element("p", report.title, "brief-outcome"));
    if (report.reason) host.append(element("p", report.reason));
    if (Number.isSafeInteger(report.windows) && report.windows >= 0) {
      host.append(element("p", `采集完成：${report.windows} 个观测窗口`));
    }
    const list = element("dl", null, "brief-counts");
    for (const [code, label] of Object.entries(statuses)) {
      const item = element("div");
      item.append(element("dt", label), element("dd", String(report.counts[code])));
      list.append(item);
    }
    host.append(list, element("h3", archived ? "归档观测照片" : "本次观测照片"));
    if (!photos.length) host.append(element("p", archived ? "暂无归档照片" : "暂无本次照片"));
    const links = element("div", null, "brief-photos");
    for (const photo of photos) {
      const button = element("button", `${photo.station} · ${photo.slot}`);
      button.type = "button";
      button.addEventListener("click", () => onSelect(photo.slot));
      links.append(button);
    }
    host.append(links);
  };
}
