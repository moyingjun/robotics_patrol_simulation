// A model may propose locations. Only the existing operator issues goals.
export function mountLlmPatrol({host, post, route, stationLabel}) {
  const section = document.createElement("details");
  section.id = "targeted-recheck";
  const title = document.createElement("summary");
  title.textContent = "文字指定巡检范围";
  const note = document.createElement("p");
  note.textContent = "输入区域或货架名称。已配置的模型生成目标建议，Nav2 计算路线，确认后执行。";
  const input = document.createElement("textarea");
  input.setAttribute("aria-label", "巡检要求");
  input.placeholder = "检查常温食品和办公用品货架，完成后返回 HOME。";
  input.maxLength = 200;
  input.rows = 2;
  const propose = document.createElement("button");
  propose.textContent = "生成路线预览";
  const confirm = document.createElement("button");
  confirm.textContent = "确认并执行";
  const result = document.createElement("p");
  result.setAttribute("role", "status");
  section.append(title, note, input, propose, confirm, result);
  host.append(section);
  let status, offer, busy = false, revision = 0;
  const allowed = () => status?.source === "LIVE" && status?.mode?.current === "PATROL"
    && !status.system?.stop_latched && !status.mode?.switch?.busy
    && !["RUNNING", "RETURNING_HOME", "PAUSED"].includes(status.patrol?.state);
  const render = () => {
    propose.disabled = busy || !allowed() || !input.value.trim();
    confirm.disabled = busy || !allowed() || !offer;
  };
  const invalidate = () => { revision++; offer = null; route(null); render(); };
  input.addEventListener("input", invalidate);
  propose.onclick = async () => {
    invalidate();
    const token = revision;
    busy = true;
    render();
    result.textContent = "模型正在选择观察站，随后计算返航路线…";
    try {
      const answer = await post("/api/w2/llm-patrol", {text: input.value.trim()});
      if (token !== revision) return;
      offer = answer;
      const legs = answer.preview.legs || [];
      const length = legs.reduce((sum, leg) => sum + Number(leg.length_m || 0), 0);
      result.textContent = `${answer.stations.map(stationLabel).join(" → ")} → HOME · ${length.toFixed(2)} 米。核对后确认。`;
      route(answer.preview);
    } catch (error) {
      result.textContent = error.message;
    } finally { busy = false; render(); }
  };
  confirm.onclick = async () => {
    if (!offer || !allowed()) return;
    const {preview, stations} = offer;
    busy = true;
    invalidate();
    try {
      const fields = Object.fromEntries(["task_id","preview_id","draft_id","revision","generation"].map(k => [k,preview[k]]));
      await post("/api/w2/patrol", {op:"start", ...fields, stations, label:"文字指定巡检范围"});
      result.textContent = "已通过巡检准入并提交，进度见任务面板。";
    } catch (error) {
      result.textContent = `${error.message}，请重新预览。`;
    } finally { busy = false; render(); }
  };
  render();
  return {
    update(next) {
      if (status?.run_id !== next?.run_id || status?.mode?.generation !== next?.mode?.generation) invalidate();
      status = next;
      render();
    },
    reset() { status = null; invalidate(); },
  };
}
