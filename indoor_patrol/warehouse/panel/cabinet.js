/* Independent extension: real camera observations + ledger + bounded Laya trace.
 * No simulation truth is read here. Existing app.js owns navigation/manual UI.
 */
(() => {
  'use strict';
  const byId = id => document.getElementById(id);
  const colorNames = {red:'红', yellow:'黄', blue:'蓝', green:'绿', empty:'空', unknown:'未知'};
  const choiceNames = {continue:'继续', retry_observation:'重新观察', hold_review:'等待人工复核'};
  const statusNames = {normal:'核验通过', correct:'正确', mismatch:'颜色不符',
    color_mismatch:'颜色不符', empty:'空格', missing:'应有货物但为空',
    unexpected:'计划空格出现货物', unknown:'未知', unreadable:'不可读',
    identity_mismatch:'货柜码不符', incomplete:'观察不完整'};
  const phaseNames = {ready:'等待核验',observing_A:'A 柜观察中',observing_B:'B 柜观察中',
    observed_A:'A 柜已观察',observed_B:'B 柜已观察',completed:'核验完成',
    completed_with_anomalies:'完成并保留异常',canceled:'已取消',failed:'核验失败',stop_unconfirmed:'停车尚未确认'};
  let latestState = null, posting = false, selectedRecord = '', recordsKey = '', operationUntil = 0;
  let historyView = null, historyLoading = '', historyRequest = 0, historyKey = '', historyUpdatedAt = 0;

  function text(id, value) { byId(id).textContent = value ?? '—'; }
  function label(value) { return colorNames[value] || value || '未知'; }
  function node(tag, cls, content) {
    const element = document.createElement(tag);
    if (cls) element.className = cls;
    if (content !== undefined) element.textContent = content;
    return element;
  }
  function key(record, index) {
    return [record.round_id || '', record.cabinet_id || '', record.timestamp || '', record.raw_image || '', index].join('|');
  }
  function expectedCells(cabinet) {
    return cabinet?.cells || {};
  }
  function recordCells(record) {
    return record?.vision?.cells || {};
  }
  function numeric(value) { return typeof value === 'number' && Number.isFinite(value); }
  function modelSucceeded(model) {
    return model?.source === 'laya' && !model.error && model.model_response && model.proposed_choice;
  }
  function evidenceURL(record, file) {
    if (!record?.round_id || !file) return null;
    return '/cabinet-evidence/' + encodeURIComponent(record.round_id) + '/' + file.split('/').map(encodeURIComponent).join('/');
  }
  function renderCabinets(state, selected) {
    const cards = byId('cabinet-cards'); cards.replaceChildren();
    const plans = state.round?.plan?.cabinets || {};
    for (const cabinetId of ['A','B']) {
      const observations = (state.observations || []).filter(item => item.cabinet_id === cabinetId);
      const observation = selected?.cabinet_id === cabinetId ? selected : observations.at(-1);
      const expected = expectedCells(plans[cabinetId]);
      const cells = recordCells(observation);
      const card = node('article','cabinet-card');
      const heading = node('div','section-heading');
      heading.append(node('h3','', cabinetId + ' 货柜 · 2 × 4'), node('span','small',observation ?
        (statusNames[observation.vision?.status] || observation.vision?.status || '已观察') : '尚未观察'));
      card.append(heading);
      const grid = node('div','cabinet-grid');
      grid.setAttribute('aria-label', cabinetId + ' 柜期望与实际货格');
      for (let row=1; row<=2; row++) for (let column=1; column<=4; column++) {
        const name = 'r' + row + 'c' + column;
        const result = cells[name];
        const wanted = result?.expected ?? expected[name];
        const actual = result?.observed ?? 'unknown';
        const normalized = Object.hasOwn(colorNames,actual) ? actual : 'unknown';
        const mismatch = result && wanted !== undefined && actual !== 'unknown' && wanted !== actual;
        const cell = node('div','cabinet-cell ' + (mismatch ? 'cabinet-cell-alert' : actual === 'unknown' ? 'cabinet-cell-unknown' : ''));
        cell.dataset.cell = name;
        const title = node('span','cabinet-cell-name',row + '行' + column + '列');
        const swatch = node('span','cabinet-swatch cabinet-color-' + normalized,label(actual));
        const expectation = node('span','cabinet-cell-expect','期望 ' + (wanted === undefined ? '未登记' : label(wanted)));
        const outcome = node('span','cabinet-cell-status',result ?
          (statusNames[result.status] || result.status || (mismatch ? '不符' : '已观察')) : '未观察');
        cell.append(title,swatch,expectation,outcome); grid.append(cell);
      }
      card.append(grid);
      const vision = observation?.vision;
      const caption = node('p','help cabinet-completeness',observation ?
        (vision?.complete ? '本次观察完整' : '存在未知或不可读格，数量统计不完整') : '未知格不计为空格，也不计入已确认数量。');
      card.append(caption);
      const counts = node('div','cabinet-counts');
      for (const color of ['red','yellow','blue','green','empty','unknown']) {
        const expectedCount = vision?.expected_counts?.[color] ??
          (Object.keys(expected).length ? Object.values(expected).filter(value => value === color).length : undefined);
        const count = vision?.counts?.[color];
        const difference = vision?.count_differences?.[color];
        counts.append(node('div','', label(color) + '：观察 ' + (numeric(count) ? count : '—') +
          ' / 期望 ' + (numeric(expectedCount) ? expectedCount : '—') +
          (numeric(difference) ? ' / 差 ' + (difference > 0 ? '+' : '') + difference : '')));
      }
      card.append(counts); cards.append(card);
    }
  }
  function renderDecision(record) {
    byId('cabinet-decision').hidden = !record;
    byId('cabinet-raw-details').hidden = !record;
    if (!record) { text('cabinet-record-time','本轮尚无实际观测，不展示其他轮次的模型结果。'); return; }
    text('cabinet-record-time', '观察 ' + record.timestamp + ' · ' + record.cabinet_id + ' 柜 · 轮次 ' + record.round_id + '（所选保存记录）');
    const model = record.model || {};
    const succeeded = modelSucceeded(model);
    const inputs = byId('cabinet-model-input'); inputs.replaceChildren();
    const facts = model.model_request?.state;
    if (facts && typeof facts === 'object') {
      for (const [name,value] of Object.entries(facts)) {
        const row = node('div'); row.append(node('dt','',name),node('dd','',typeof value === 'object' ? JSON.stringify(value) : String(value))); inputs.append(row);
      }
    } else inputs.append(node('p','help','没有保存实际请求输入，不能推断模型看到了什么。'));
    text('cabinet-model-source', succeeded ? '实际本地 Laya 响应' +
      (numeric(model.http_wall_ms) ? ' · HTTP ' + model.http_wall_ms.toFixed(1) + ' ms' : '') :
      'Laya 调用失败或未调用：' + (model.error || model.source || '无响应记录') + '；程序按核验规则处理。');
    byId('cabinet-model-source').classList.toggle('cabinet-alert-text', !succeeded);
    const probabilities = byId('cabinet-probabilities'); probabilities.replaceChildren();
    for (const choice of ['continue','retry_observation','hold_review']) {
      const probability = model.probabilities?.[choice];
      const valid = succeeded && numeric(probability) && probability >= 0 && probability <= 1;
      const row = node('div','cabinet-probability' + (succeeded && model.proposed_choice === choice ? ' chosen' : ''));
      row.append(node('span','',choiceNames[choice]));
      const progress = node('progress'); progress.max=1; progress.value=valid ? probability : 0;
      progress.hidden=!valid; progress.setAttribute('aria-label',choiceNames[choice] + ' 候选概率');
      row.append(progress,node('span','',valid ? (probability*100).toFixed(2)+'%' : '未提供'));
      probabilities.append(row);
    }
    text('cabinet-model-result', '原始选择：' + (succeeded ? choiceNames[model.proposed_choice] || model.proposed_choice : '无有效模型选择'));
    const finalChoice = record.execution_choice;
    text('cabinet-final', '最终处置：' + (choiceNames[finalChoice] || finalChoice || '未提供'));
    byId('cabinet-final').classList.toggle('cabinet-alert-text', finalChoice !== 'continue');
    const reasons = byId('cabinet-validation'); reasons.replaceChildren();
    for (const reason of record.validation_reasons || []) reasons.append(node('li','',typeof reason === 'string' ? reason : JSON.stringify(reason)));
    if (!reasons.children.length) reasons.append(node('li','','未提供校验说明；不补写模型内部推理。'));
    if (succeeded && model.proposed_choice === 'continue' && finalChoice !== 'continue') reasons.prepend(node('li','cabinet-alert-text','模型建议继续，程序因实际核验结果阻止放行。'));
    for (const [id,file] of [['cabinet-raw',record.raw_image],['cabinet-annotated',record.annotated_image]]) {
      const url = evidenceURL(record,file), link=byId(id); link.hidden=!url;
      if (url) link.href=url; else link.removeAttribute('href');
    }
    text('cabinet-raw-json',JSON.stringify({observation_timestamp:record.timestamp,round_id:record.round_id,
      cabinet_id:record.cabinet_id,model_source:model.source,model_error:model.error,
      model_request:model.model_request,model_response:model.model_response,
      execution_choice:record.execution_choice,validation_reasons:record.validation_reasons,vision:record.vision},null,2));
  }
  function render(state) {
    latestState = state;
    const viewed = historyView || state;
    const robot = state.robot || {};
    const manual = Boolean(robot.manual);
    const otherGoal = Boolean(robot.active_actions?.length);
    const moving = robot.velocity?.some(value => Math.abs(value) > .025);
    const cameraUnavailable = !robot.ages || (robot.ages.camera ?? 999) > 1.5;
    const disabled = Boolean(historyView || historyLoading) || posting || state.busy || manual || otherGoal || moving || cameraUnavailable;
    byId('cabinet-run').disabled = disabled;
    byId('cabinet-observe').disabled = disabled;
    byId('cabinet-route').disabled = Boolean(historyView || historyLoading) || posting || state.busy;
    const phase=viewed.round?.phase || viewed.phase || '待核验';
    text('cabinet-phase',historyView ? '历史回看 · '+(phaseNames[phase]||phase) : state.busy ? '核验进行中' : (phaseNames[phase]||phase));
    byId('cabinet-phase').className='status ' + (historyView ? 'warn' : state.error ? 'error' : state.busy ? 'warn' : 'ok');
    text('cabinet-round',viewed.round ? '轮次 ' + viewed.round.round_id + ' · 建立时间 ' + viewed.round.created_at +
      ' · 台账与图像观测独立保存' : '尚无计划轮次');
    byId('cabinet-history-banner').hidden=!(historyView||historyLoading);
    byId('cabinet-history-return').hidden=!(historyView||historyLoading);
    if(historyLoading) text('cabinet-history-banner','正在读取保存轮次 '+historyLoading+'；核验动作已禁用，可随时返回当前轮次。');
    else if(historyView) text('cabinet-history-banner','历史回看：'+viewed.round.round_id+'。此处为已保存的台账、相机观测与模型调用，不代表当前现场。本模块导航/观察已禁用；上方机器人监控仍为实时。');
    if (historyView||historyLoading) text('cabinet-operation','正在查看保存记录；返回当前轮次后才能提交核验。');
    else if (state.error) text('cabinet-operation','核验提示：' + state.error);
    else if (manual) text('cabinet-operation','当前处于人工接管；请先退出手动控制后使用货柜核验。');
    else if (otherGoal || moving) text('cabinet-operation','存在导航目标或机器人尚在运动；核验入口暂不可用。');
    else if (cameraUnavailable) text('cabinet-operation','相机没有新鲜画面；不会提交导航或使用旧画面核验。');
    else if (!posting && Date.now() > operationUntil) text('cabinet-operation',state.busy ? '正在执行真实核验，停止任务仍使用右上角停止按钮。' : '可导航巡检 A/B，也可在已到达货柜前只观察一次。');
    const records = viewed.observations || [];
    const signature = records.map(key).join('\n');
    if (signature !== recordsKey) {
      const select=byId('cabinet-record'); select.replaceChildren();
      if (records.length) {
        select.add(new Option('跟随最新实际观测',''));
        records.forEach((record,index) => {
          const option = new Option(record.cabinet_id + ' 柜 · ' + record.timestamp + ' · ' +
            (statusNames[record.vision?.status] || record.vision?.status || '已保存'),key(record,index)); select.add(option);
        });
        if (selectedRecord && !records.some((record,index) => key(record,index) === selectedRecord)) selectedRecord='';
        select.value=selectedRecord;
      } else select.add(new Option('尚无实际观测',''));
      recordsKey=signature;
    }
    const selected=records.find((record,index) => key(record,index) === selectedRecord) || records.at(-1);
    renderCabinets(viewed,selected); renderDecision(selected);
  }
  async function refreshHistory() {
    if(Date.now()-historyUpdatedAt<5000)return;
    historyUpdatedAt=Date.now();
    try {
      const response=await fetch('/api/cabinet/history',{cache:'no-store'});
      if(!response.ok)return;
      const history=await response.json();
      if(!Array.isArray(history))return;
      const signature=JSON.stringify(history);
      if(signature===historyKey)return;
      const select=byId('cabinet-history-select');
      select.replaceChildren(new Option('当前轮次 · 实时状态',''));
      for(const entry of history) {
        if(!entry.round_id)continue;
        select.add(new Option(entry.round_id+' · '+(phaseNames[entry.phase]||entry.phase||'已保存')+' · '+(entry.observations_count??'—')+'次观测',entry.round_id));
      }
      select.value=historyLoading||historyView?.round?.round_id||'';
      historyKey=signature;
    } catch (_) { /* Live telemetry remains usable if history lookup fails. */ }
  }
  function returnCurrent() {
    historyRequest+=1;historyView=null;historyLoading='';selectedRecord='';recordsKey='';
    byId('cabinet-history-select').value='';
    if(latestState)render(latestState);
  }
  async function selectHistory(identity) {
    if(!identity){returnCurrent();return;}
    const request=++historyRequest;
    historyLoading=identity;
    if(latestState)render(latestState);
    try {
      const response=await fetch('/cabinet-evidence/'+encodeURIComponent(identity)+'/ledger.json',{cache:'no-store'});
      if(!response.ok)throw Error('保存轮次读取失败 '+response.status);
      const saved=await response.json();
      if(request!==historyRequest)return;
      if(saved.round?.round_id!==identity||!Array.isArray(saved.observations))throw Error('轮次记录格式不完整');
      historyLoading='';historyView=saved;selectedRecord='';recordsKey='';
      if(latestState)render(latestState);
    } catch(error) {
      if(request!==historyRequest)return;
      historyLoading='';
      if(latestState)render(latestState);
      operationUntil=Date.now()+8000;text('cabinet-operation',error.message);
      byId('cabinet-history-select').value=historyView?.round?.round_id||'';
    }
  }
  async function refresh() {
    try {
      const response=await fetch('/api/cabinet/state',{cache:'no-store'});
      if (!response.ok) throw Error('接口返回 ' + response.status);
      render(await response.json());
      refreshHistory();
    } catch (error) {
      text('cabinet-phase','核验接口未连接'); byId('cabinet-phase').className='status error';
      text('cabinet-operation','无法读取货柜核验服务：' + error.message + '。现有相机和手动入口由原模块管理。');
      byId('cabinet-run').disabled=true; byId('cabinet-observe').disabled=true;
    } finally { setTimeout(refresh,1000); }
  }
  async function submit(path,body) {
    if(historyView||historyLoading){text('cabinet-operation','历史模式不发送命令，请先返回当前轮次。');return;}
    if (posting) return;
    posting=true;
    if (latestState) render(latestState);
    text('cabinet-operation','正在提交…');
    try {
      const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      const result=await response.json();
      if (!response.ok) throw Error(result.error || '提交失败');
      returnCurrent();
      operationUntil=Date.now()+8000;
      text('cabinet-operation',path.endsWith('/run') ? '真实导航核验已提交；可用右上角停止任务。' : '已请求当前位置的新鲜相机核验；不会移动机器人。');
    } catch (error) { operationUntil=Date.now()+8000;text('cabinet-operation','操作未完成：' + error.message); }
    finally { posting=false; }
  }
  byId('cabinet-run').onclick=() => {
    const cabinets=[...document.querySelectorAll('#cabinet-route input:checked')].map(input => input.value);
    if (!cabinets.length) { text('cabinet-operation','请至少选择一个货柜。'); return; }
    submit('/api/cabinet/run',{cabinets,return_home:true});
  };
  byId('cabinet-observe').onclick=() => submit('/api/cabinet/observe',{cabinet_id:byId('cabinet-current').value});
  byId('cabinet-record').onchange=() => {selectedRecord=byId('cabinet-record').value;if(latestState) render(latestState);};
  byId('cabinet-history-select').onchange=() => selectHistory(byId('cabinet-history-select').value);
  byId('cabinet-history-return').onclick=returnCurrent;
  refresh();
})();
