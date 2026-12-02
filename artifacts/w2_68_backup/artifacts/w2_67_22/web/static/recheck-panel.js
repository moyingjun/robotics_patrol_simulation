// One human confirmation of a server-generated, run-bound patrol receipt.
export function mountRecheck({host, post, get, stationLabel, onRoute, onSelect}) {
  const panel = document.createElement('section');
  panel.id = 'targeted-recheck';
  const title = document.createElement('h2');
  title.textContent = '定向补检';
  const note = document.createElement('p');
  const label = document.createElement('label');
  label.textContent = '补检要求（规则解析）';
  label.htmlFor = 'recheck-input';
  const input = document.createElement('textarea');
  input.id = label.htmlFor;
  input.rows = 2;
  input.maxLength = 200;
  input.placeholder = '复核 A1 货架上两个尚未确认的货位，完成后返回 HOME。';
  const preview = document.createElement('button');
  preview.id = 'recheck-preview';
  preview.type = 'button';
  preview.textContent = '解析并预览路线';
  const confirm = document.createElement('button');
  confirm.id = 'recheck-confirm';
  confirm.type = 'button';
  confirm.textContent = '确认执行补检';
  const summary = document.createElement('div');
  summary.id = 'recheck-summary';
  const message = document.createElement('p');
  message.id = 'recheck-status';
  message.setAttribute('role','status');
  const result = document.createElement('div');
  result.id = 'recheck-result';
  panel.append(title,note,label,input,preview,confirm,message,summary,result);
  host.append(panel);
  // Keep in sync with app.js SLOT_REASON_TEXT so the preview/result wording
  // matches the main workbench, including the SCN-B/C/D anomaly reasons.
  const reasons = {
    NOT_OBSERVED:'本次任务尚未观测该货位', NOT_DETECTED:'未解出货位标记',
    NO_MARKER:'未检出状态标记', LOW_QUALITY:'标记证据不足',
    OCCLUDED:'货位被遮挡，需要人工复核', OCCLUSION:'货位被遮挡，需要人工复核',
    CONTRADICTORY_MARKERS:'标记相互矛盾，需要人工复核',
    MULTIPLE_OBJECTS:'多个货箱归属同一货位，需要人工复核',
    WRONG_SLOT_PLACARD:'看到其他货位标牌', UNKNOWN_OBJECT:'货箱身份未登记',
    UNCONFIRMED:'本次证据不足以确认有货或空置',
    WRONG_LOCATION:'货箱位于其他货位', UNEXPECTED_ITEM:'发现清单外的货箱',
    OCCUPANCY_MISMATCH:'现场占用状态与清单不符',
    MISSING_ITEM:'本次观测未找到预期货箱',
    MISMATCHED_BIN_LABEL:'货箱标记与记录不符', EMPTY_MARKER:'空位标牌'};
  const reasonLabel = (reason) => reason ? (reasons[reason] || String(reason)) : '';
  const reasonLabels = (row) => [...new Set([row.reason, ...(row.reasons || [])].filter(Boolean))]
    .map(reasonLabel).join('、');
  let status = null, origin = null, epoch = 0, ticket = null, submitted = null, busy = false, resultKey = '';
  let checking = false, confirming = false;
  let acknowledged = false, submissionWarning = '';

  function canUse() {
    return ['LIVE','MOCK'].includes(origin) && status?.mode?.current === 'PATROL'
      && !status.system?.stop_latched && !status.mode.switch?.busy;
  }
  function render() {
    panel.dataset.origin = origin || 'OFFLINE';
    note.textContent = origin === 'ARCHIVE' ? '历史归档只读，不创建补检任务。'
      : origin === 'MOCK' ? 'MOCK 演示：路线为示意线，不调用 Nav2 或机器人。'
      : canUse() ? '从本次运行已归档的巡检记录选货位，经过观察站后返回 HOME。'
      : '切换到自动巡检模式并解除 STOP 后才可补检。';
    input.disabled = !canUse() || busy;
    preview.disabled = !canUse() || busy || !input.value.trim();
    confirm.disabled = !canUse() || busy || !ticket;
    confirm.hidden = !ticket;
  }
  function invalidate() {
    epoch += 1;
    ticket = null;
    busy = false;
    confirming = false;
    summary.replaceChildren();
    onRoute(null);
  }
  function line(host, text) { const row = document.createElement('p'); row.textContent = text; host.append(row); }
  function skippedText(row) {
    if (row.skip_reason === 'ALREADY_CONFIRMED') {
      return `${row.slot_id} · 已跳过 · 已确认${row.status.trim().toUpperCase() === 'EMPTY' ? '空置' : '有货'}，无需补检`;
    }
    const reason = reasonLabels(row);
    return `${row.slot_id} · 已跳过 · 原因不符合筛选条件${reason ? `（${reason}）` : ''}`;
  }
  function renderTargets(intent) {
    const rows = intent.target_results || intent.targets;
    line(summary, `请求 ${intent.requested_count ?? rows.length} 个货位 · 待补检 ${intent.targets.length} 个 · 跳过 ${rows.length - intent.targets.length} 个`);
    for (const row of rows) {
      const reason = reasonLabels(row);
      line(summary, row.disposition === 'SKIPPED' ? skippedText(row)
        : `${row.slot_id} · 待补检${reason ? ` · ${reason}` : ''}`);
    }
  }
  input.oninput = () => { invalidate(); message.textContent = ''; render(); };
  preview.onclick = async () => {
    if (preview.disabled) return;
    invalidate();
    const token = epoch;
    busy = true;
    message.textContent = '正在确认货位并规划路线…';
    render();
    try {
      const packet = await post({op:'preview',text:input.value.trim()});
      if (token !== epoch) return;
      if (!packet.ok || packet.origin !== origin || packet.preview?.run_id !== status.run_id) {
        const error = new Error(packet.error || '预览与当前运行不一致');
        error.payload = packet;
        throw error;
      }
      ticket = packet.preview.preview_id;
      renderTargets(packet.intent);
      line(summary, '观察站：'+packet.intent.stations.map(s=>stationLabel(s.id)).join(' → ')+' → HOME');
      line(summary, `${packet.planner === 'NAV2' ? 'Nav2 路径' : 'MOCK 示意线'}：${Number(packet.preview.length_m).toFixed(2)} 米`);
      line(summary, '按观察站一次采集；照片与货位结果在本次任务记录中查看。');
      onRoute(packet.preview);
      message.textContent = '核对摘要后，确认一次即可提交。';
    } catch (error) {
      if (token !== epoch) return;
      const packet = error.payload;
      if (packet?.status === 'NO_ACTION' && packet.origin === origin && packet.intent.run_id === status.run_id) {
        renderTargets(packet.intent);
      }
      message.textContent = error.message;
    }
    finally { if (token === epoch) { busy = false; render(); } }
  };
  confirm.onclick = async () => {
    if (confirm.disabled) return;
    const token = epoch, id = ticket;
    ticket = null;
    busy = true;
    confirming = true;
    submitted = null;
    acknowledged = false;
    submissionWarning = '';
    resultKey = '';
    result.replaceChildren();
    message.textContent = '正在提交补检…';
    render();
    try {
      const packet = await post({op:'confirm',preview_id:id});
      if (token !== epoch) return;
      if (!packet.ok || packet.origin !== origin || !packet.task_id) {
        const error = new Error(packet.error || '补检提交结果待确认');
        error.payload = packet;
        throw error;
      }
      submitted = packet.task_id;
      submissionWarning = packet.warning || '';
      message.textContent = '已提交，等待巡检执行器确认。';
      void refreshResult();
    } catch (error) {
      if (token === epoch) message.textContent = error.payload?.status === 'REJECTED'
        ? `巡检执行器拒绝：${error.message}` : error.message;
    }
    finally { if (token === epoch) { busy = false; confirming = false; onRoute(null); render(); } }
  };
  async function refreshResult() {
    if (!submitted || checking) return;
    const run = status.run_id, task = submitted;
    checking = true;
    try {
      const {execution, result: value} = await get();
      if (status?.run_id !== run || submitted !== task) return;
      if (execution?.run_id === run && execution.task_id === task && execution.origin === origin) {
        if (execution.status === 'REJECTED' || execution.status === 'UNCONFIRMED') {
          submitted = null;
          message.textContent = execution.status === 'REJECTED'
            ? `巡检执行器拒绝：${execution.error}` : execution.error;
          return;
        }
        if (execution.status === 'ACKNOWLEDGED' && !acknowledged) {
          acknowledged = true;
          message.textContent = submissionWarning || (origin === 'MOCK'
            ? 'MOCK 已确认，仅生成模拟结果。' : '巡检执行器已接收补检任务。');
        }
      }
      if (status?.task_id !== task || value?.run_id !== run || value.task_id !== task || value.origin !== origin) return;
      const key = JSON.stringify(value);
      if (key === resultKey) return;
      resultKey = key;
      result.replaceChildren();
      const label = {COMPLETED:'已完成', INCOMPLETE:'部分完成', STOPPED:'已停止',
        ABORTED_SAFE_HOME:'中止后返航', FAILED:'失败', ERROR:'失败'}[value.terminal] || '待完成';
      line(result, origin === 'MOCK' ? 'MOCK 结果 · 无真实照片' : `本次补检 · ${label}`);
      for (const row of value.target_results || value.targets) {
        if (row.disposition === 'SKIPPED') { line(result, skippedText(row)); continue; }
        if (row.disposition === 'AWAITING_OBSERVATION' || row.disposition === 'NO_OBSERVATION') {
          line(result, `${row.slot_id} · ${row.disposition === 'NO_OBSERVATION' ? '未取得本次观测' : '等待本次观测'}`);
          continue;
        }
        const state = {OCCUPIED:'有货', EMPTY:'空置', REVIEW_REQUIRED:'需复核',
          PENDING:'待确认', UNOBSERVED:'未观察'}[row.status] || '待确认';
        const why = reasonLabels(row);
        const text = `${row.slot_id} · ${state}${why ? ` · ${why}` : ''}`;
        if (!row.photo) { line(result, `${text} · 暂无本次照片`); continue; }
        const button = document.createElement('button');
        button.type = 'button';
        button.textContent = `${text} · 查看同任务照片`;
        button.onclick = () => onSelect(row.slot_id);
        result.append(button);
      }
    } catch { /* Existing task report stays visible; next status can retry. */ }
    finally { checking = false; }
  }
  render();
  return {update(next, source) {
    const runChanged = status?.run_id !== next?.run_id || origin !== source;
    const incompatible = runChanged || (!confirming && status?.task_id !== next?.task_id)
      || status?.map?.version !== next?.map?.version || status?.mode?.current !== next?.mode?.current
      || status?.system?.stop_latched !== next?.system?.stop_latched;
    status = next;
    origin = source;
    if (runChanged || (acknowledged && submitted && next?.task_id && submitted !== next.task_id && incompatible)) {
      submitted = null;
      result.replaceChildren();
    }
    if (incompatible && (ticket || busy)) {
      invalidate();
      message.textContent = '运行、地图、任务或安全状态已变化。';
    }
    render();
    void refreshResult();
  }};
}
