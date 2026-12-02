/* Additive business-cycle UI. Scene truth never populates observed grids.
 * The server owns navigation, cancellation, action validation and closure.
 */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const colors = {red:'红',yellow:'黄',blue:'蓝',green:'绿',empty:'空',unknown:'未知'};
  const choices = {continue:'继续',retry_observation:'重新观察',hold_review:'等待人工复核'};
  const statuses = {idle:'等待开始',ready:'已准备',preparing:'准备本轮',placing:'模拟摆货',placement:'模拟摆货',
    inspecting:'机器人巡检',inspection:'机器人巡检',sorting:'模拟整理',repairing:'模拟整理',
    rechecking:'机器人复查',recheck:'机器人复查',identity_inspection:'身份核验',identity_recheck:'停车新图复查',completed:'本轮完成',finished:'本轮完成',
    completed_with_pending:'保留待处理异常',awaiting_manual:'等待人工处理',waiting_manual:'等待人工处理',
    pending_manual:'等待人工处理',failed:'本轮失败',canceling:'正在取消并停车',canceled:'已取消',
    stopped:'已停止',interval:'轮间等待',waiting_next:'轮间等待',interrupted:'运行被中断',
    open:'待处理',awaiting_recheck:'等待新图复查',recheck_failed:'复查仍不合格',recheck_unknown:'复查无法确认',
    closed:'复检通过，已销项',applied:'已执行，待复查',executed:'已执行，待复查',
    simulated_action_applied_pending_visual_recheck:'软件模拟已执行，待视觉复查',
    retained_for_manual_review:'保留人工处理'};
  const scenarioNames = {normal:'正常摆放',wrong_cabinet:'跨柜错放',missing:'少货',occluded:'遮挡',mixed:'组合情境',seeded:'固定种子随机',manual:'手动模拟摆货'};
  const orderNames = {wrong_material:'物料身份不符',misplaced:'颜色/货柜错放',missing:'缺货格',unexpected:'额外占用',unknown:'货格未知',
    identity_mismatch:'货柜码不符',unobserved:'未取得观察',invalid_evidence:'观察证据无效'};
  const taskNames = {relocate:'模拟归位',restock:'模拟补货',quarantine:'模拟移入暂存',manual_review:'保留人工处理',clear_occlusion:'模拟解除遮挡'};
  let live = null, history = null, loading = '', selectedModel = '', historySequence = 0;
  let posting = false, operationUntil = 0, lastHistory = 0, historySignature = '', modelSignature = '';
  let manualInitialized = false;
  const isNumber = value => typeof value === 'number' && Number.isFinite(value);
  function el(tag, className, value) {
    const item = document.createElement(tag);
    if (className) item.className = className;
    if (value !== undefined) item.textContent = value;
    return item;
  }
  function text(id, value) {$(id).textContent = value ?? '—';}
  function translated(value) {return statuses[value] || value || '—';}
  function identity(order) {return order.id || order.work_order_id || order.order_id || '未提供编号';}
  function location(value) {
    if (!value) return '—';
    if (typeof value === 'string') return value;
    if (value.location_code) return value.location_code;
    return (value.cabinet_id || value.cabinet || '—') + (value.cell ? ' / '+value.cell : ' / 整柜');
  }
  function phaseGroup(value) {
    value = String(value || '').toLowerCase();
    if (/recheck|reinspect|verif/.test(value)) return 'recheck';
    if (/sort|repair|reorgan|correct/.test(value)) return 'sorting';
    if (/inspect|patrol|observ/.test(value)) return 'inspection';
    if (/plac|prepar|layout/.test(value)) return 'placement';
    if (/complete|finish|settle|archiv|interval|next/.test(value)) return 'finished';
    return '';
  }
  function currentView() {return history || live?.cycle || null;}
  function pending(cycle) {
    if (cycle?.scope==='slot_identity') return false; // W2.21 has no automatic repair/closure action.
    if (['failed','canceled','interrupted','stopped','completed'].includes(cycle?.status)) return false;
    return /awaiting_manual|waiting_manual|pending_manual|completed_with_pending/.test(String(cycle?.status)+' '+String(cycle?.phase));
  }
  function observationSets(cycle) {
    const previous=Array.isArray(cycle?.recheck_history)?cycle.recheck_history:[];
    return [{phase:'首次巡检',records:cycle?.inspection?.observations || [],archivePath:cycle?.inspection?.archive_path},
      ...previous.map((stage,index)=>({phase:'第'+(index+1)+'次复查（历史）',records:stage?.observations||[],archivePath:stage?.archive_path})),
      {phase:'第'+(previous.length+1)+'次复查（最新）',records:cycle?.recheck?.observations || [],archivePath:cycle?.recheck?.archive_path}];
  }
  function observations(cycle) {
    return observationSets(cycle).flatMap(set => set.records.map(record => ({phase:set.phase,record,archivePath:set.archivePath})));
  }
  function key(item, index) {
    const r = item.record;
    return [item.phase,r.round_id,r.cabinet_id,r.timestamp,r.raw_image,index].join('|');
  }
  function evidenceURL(reference, kind='raw_image') {
    if (!reference?.round_id || !reference?.[kind]) return null;
    return '/cabinet-evidence/'+encodeURIComponent(reference.round_id)+'/'+String(reference[kind]).split('/').map(encodeURIComponent).join('/');
  }
  function referenceCell(reference) {
    const result = el('div','cycle-reference');
    if (!reference) {result.textContent='尚无合格证据';return result;}
    result.append(el('span','',reference.timestamp || ('仿真时刻 '+(reference.sensor_stamp ?? '未提供'))));
    if (reference.round_id) result.append(el('small','',reference.round_id));
    const url = evidenceURL(reference);
    if (url) {const link=el('a','','查看相机原图');link.href=url;link.target='_blank';link.rel='noopener';result.append(link);}
    return result;
  }
  function initializeManual(force=false) {
    if(manualInitialized&&!force)return true;
    const template=live?.plan_template;
    const valid=template?.cabinets && ['A','B'].every(cabinet=>
      Array.from({length:8},(_,index)=>'r'+(Math.floor(index/4)+1)+'c'+(index%4+1)).every(name=>
        ['red','yellow','blue','green','empty'].includes(template.cabinets[cabinet]?.cells?.[name])));
    if(!valid){text('cycle-layout-ready','独立计划模板尚未就绪，不能提交手动摆货。');return false;}
    const root=$('cycle-layout-cards');root.replaceChildren();
    for(const cabinet of ['A','B']) {
      const card=el('article','cycle-layout-card');card.append(el('h4','',cabinet+' 货柜 · 仿真摆货草稿'));
      const grid=el('div','cycle-layout-grid');
      for(let row=1;row<=2;row++)for(let column=1;column<=4;column++) {
        const name='r'+row+'c'+column,cell=el('div','cycle-layout-cell');
        const label=el('label','',row+'行'+column+'列'), select=el('select');
        select.id='cycle-editor-'+cabinet+'-'+name;select.dataset.cabinet=cabinet;select.dataset.cell=name;
        select.setAttribute('aria-label',cabinet+'柜'+row+'行'+column+'列模拟摆货颜色');
        for(const value of ['red','yellow','blue','green','empty'])select.add(new Option(colors[value],value));
        select.value=template.cabinets[cabinet].cells[name];label.htmlFor=select.id;
        const coverLabel=el('label','cycle-layout-cover'),cover=el('input');cover.type='checkbox';
        cover.id='cycle-cover-'+cabinet+'-'+name;cover.dataset.cabinet=cabinet;cover.dataset.cell=name;
        coverLabel.append(cover,el('span','','遮挡'));cell.append(label,select,coverLabel);grid.append(cell);
      }
      card.append(grid);root.append(card);
    }
    manualInitialized=true;text('cycle-layout-ready','草稿初始化来源：独立计划模板。可修改摆货，计划和实际观测网格不会随之改变。');return true;
  }
  function manualPayload() {
    if(!initializeManual())throw Error('请先等待独立计划模板，不能使用观测数据填充摆货草稿。');
    const overrides={A:{},B:{}},occluded={A:[],B:[]};
    for(const select of $('cycle-layout-cards').querySelectorAll('select[data-cell]'))overrides[select.dataset.cabinet][select.dataset.cell]=select.value;
    for(const input of $('cycle-layout-cards').querySelectorAll('input[type="checkbox"][data-cell]:checked'))occluded[input.dataset.cabinet].push(input.dataset.cell);
    return {overrides,occluded};
  }
  function controls() {
    const cycle = live?.cycle;
    const robot = live?.robot || {};
    const historyMode = Boolean(history || loading);
    const moving = Boolean(robot.active_actions?.length) || robot.velocity?.some(value => Math.abs(value) > .025);
    const stale = !robot.ages || ['camera','clock','odom','scan'].some(name => (robot.ages[name] ?? 999) > 1.5);
    const isManual=$('cycle-scenario').value==='manual';
    if(isManual)initializeManual();
    $('cycle-layout-editor').hidden=!isManual;
    const ownershipLock=Boolean(live?.busy||live?.reserved);
    const draftDisabled=Boolean(posting||historyMode||ownershipLock);
    for(const element of $('cycle-layout-cards').querySelectorAll('select,input'))element.disabled=draftDisabled;
    $('cycle-layout-reset').disabled=draftDisabled||!live?.plan_template;
    // A failed/canceled/interrupted historical cycle may retain next_blocked
    // as evidence. Only current ownership/manual-review locks a new start.
    const blocked = posting || historyMode || !live || ownershipLock || robot.manual || moving || stale || pending(cycle) || (isManual&&!manualInitialized);
    $('cycle-start').disabled=Boolean(blocked);
    for (const id of ['cycle-scenario','cycle-seed','cycle-rounds','cycle-interval']) $(id).disabled=Boolean(posting || historyMode || ownershipLock);
    const canResume = pending(cycle) && !live?.busy && !historyMode && !posting && !robot.manual && !moving && !stale && $('cycle-manual-note').value.trim();
    $('cycle-manual').hidden=!(pending(currentView()) && !historyMode);
    $('cycle-resume').disabled=!canResume;
    if (Date.now()>operationUntil) {
      let message='开始会先改变 Gazebo 可见货物，再导航巡检、模拟整理并用新相机图像复查。';
      if(historyMode) message='历史只读：不发送摆货、导航或整改命令；停止按钮针对当前实时循环。';
      else if(robot.manual) message='当前为人工接管；退出手动并确认停车后才能开始循环。';
      else if(pending(cycle)) message='本轮仍在等待人工处理，下一轮被阻止；先处理并取得合格复查证据。';
      else if(ownershipLock) message='当前循环正在执行或保留任务所有权；停止仍使用本区按钮或页面顶部停止。';
      else if(moving) message='仍有导航目标或机器人在运动，启动入口暂不可用。';
      else if(stale) message='传感器/相机没有新鲜数据；不会按旧画面开始循环。';
      else if(['failed','canceled','interrupted','stopped'].includes(cycle?.status)) message='上一轮未完成，错误与证据已保留；当前无任务所有权时可以开始新轮次，不会把旧异常标为已销项。';
      if(cycle?.error) message+=' 当前记录：'+cycle.error;
      text('cycle-operation',message);
    }
  }
  function renderSummary(cycle) {
    const summary=$('cycle-summary');summary.replaceChildren();
    const orders=cycle?.work_orders || [], closed=orders.filter(order=>order.status==='closed').length;
    for(const [title,value] of [['异常工单',orders.length],['尚未销项',orders.length-closed],['复检销项',closed],
      ['整理任务',(cycle?.repair_tasks||[]).length],['执行记录',(cycle?.repair_actions||[]).length]]) {
      const card=el('div');card.append(el('span','',title),el('strong','',String(value)));summary.append(card);
    }
  }
  function renderGrids(cycle) {
    const root=$('cycle-grids');root.replaceChildren();
    if(cycle?.scope==='slot_identity'){
      root.append(el('p','help','本轮为 A-01/A-02 身份核验；结果见上方“身份与 SKU 核验”。工单沿用本业务记录，未执行颜色整理；销项必须来自申请后的新图复查。'));
      return;
    }
    const collected=observations(cycle);
    for(const cabinet of ['A','B']) {
      const latest=collected.filter(item=>item.record.cabinet_id===cabinet).at(-1);
      const record=latest?.record, vision=record?.vision;
      const expected=cycle?.plan?.cabinets?.[cabinet]?.cells || {};
      const card=el('article','cabinet-card cycle-grid-card');card.dataset.cabinet=cabinet;
      const head=el('div','section-heading');head.append(el('h3','',cabinet+' 货柜 · 2 × 4'),el('span','small',latest?.phase || '尚未观察'));card.append(head);
      const grid=el('div','cabinet-grid');
      for(let row=1;row<=2;row++)for(let column=1;column<=4;column++) {
        const name='r'+row+'c'+column, result=vision?.cells?.[name];
        const actual=result?.observed || 'unknown', wanted=result?.expected ?? expected[name];
        const mismatch=actual!=='unknown'&&wanted!==undefined&&actual!==wanted;
        const cell=el('div','cabinet-cell '+(mismatch?'cabinet-cell-alert':actual==='unknown'?'cabinet-cell-unknown':''));
        cell.dataset.cell=name;cell.dataset.observed=actual;
        cell.append(el('span','cabinet-cell-name',row+'行'+column+'列'),
          el('span','cabinet-swatch cabinet-color-'+(Object.hasOwn(colors,actual)?actual:'unknown'),colors[actual]||'未知'),
          el('span','cabinet-cell-expect','期望 '+(colors[wanted]||'未登记')),
          el('span','cabinet-cell-status',result ? ({correct:'正确',empty:'空格',missing:'缺货格',unexpected:'额外占用',mismatch:'颜色不符',unknown:'未知'}[result.status]||result.status||'已观察') : '未观察'));
        grid.append(cell);
      }
      card.append(grid,el('p','help',record ? latest.phase+' · '+record.timestamp+(vision?.complete?' · 观察完整':' · 观察不完整，未知不计为空') : '尚未从机器人相机取得该柜观察。'));
      const counts=el('div','cabinet-counts');
      for(const color of ['red','yellow','blue','green','empty','unknown']) {
        const wanted=vision?.expected_counts?.[color] ?? (Object.keys(expected).length?Object.values(expected).filter(value=>value===color).length:undefined);
        const actual=vision?.counts?.[color],difference=vision?.count_differences?.[color];
        counts.append(el('div','',(colors[color]||color)+'：观察 '+(isNumber(actual)?actual:'—')+' / 期望 '+(isNumber(wanted)?wanted:'—')+(isNumber(difference)?' / 差 '+(difference>0?'+':'')+difference:'')));
      }
      card.append(counts);root.append(card);
    }
  }
  function renderOrders(cycle) {
    const root=$('cycle-orders');root.replaceChildren();const orders=cycle?.work_orders || [];
    text('cycle-order-count',orders.length?'共 '+orders.length+' 条 · 已销项 '+orders.filter(x=>x.status==='closed').length+' 条':'本轮尚无异常记录');
    if(!orders.length){root.append(el('p','help','只有真实巡检记录发现差异后才生成异常工单。'));return;}
    const table=el('table','cycle-table');
    const head=el('tr');for(const value of ['位置与事件','首次观察','处理状态','销项证据'])head.append(el('th','',value));
    const thead=el('thead');thead.append(head);table.append(thead);const body=el('tbody');
    for(const order of orders) {
      const row=el('tr');row.dataset.order=identity(order);row.dataset.status=order.status||'unknown';
      const info=el('td');info.append(el('strong','',location(order)),el('span','',(orderNames[order.type]||order.type||'事件')+' · '+(order.reason||'')),el('small','',identity(order)));
      if(order.observed!==undefined||order.expected!==undefined)info.append(el('small','','观察 '+(colors[order.observed]||order.observed||'未知')+' / 期望 '+(colors[order.expected]||order.expected||'未登记')));
      const source=el('td');source.append(referenceCell(order.source_evidence));
      const status=el('td');status.append(el('span','cycle-badge '+(order.status==='closed'?'closed':'pending'),translated(order.status)));
      const closure=el('td');closure.append(referenceCell(order.closure_evidence));
      row.append(info,source,status,closure);body.append(row);
    }
    table.append(body);root.append(table);
  }
  function renderRepairs(cycle) {
    const root=$('cycle-repairs'),opened=new Set([...root.querySelectorAll('details[open]')].map(item=>item.dataset.task));root.replaceChildren();
    const tasks=cycle?.repair_tasks || [],actions=cycle?.repair_actions || [];
    if(!tasks.length&&!actions.length){root.append(el('p','help','尚无来自巡检异常的整理任务。正常场景可以没有整理动作。'));return;}
    for(const [index,task] of tasks.entries()) {
      const id=task.task_id||task.id||String(index),action=actions.find(item=>(item.task_id||item.id)===id);
      const card=el('article','cycle-repair');const title=el('div','section-heading');
      title.append(el('strong','',taskNames[task.type]||task.type||'整理任务'),el('span','small',action ? (statuses[action.status]||(action.success===true?'软件执行成功，销项以复查为准':action.success===false?'软件执行失败或未确认':translated(action.status))) : task.type==='manual_review'?'待人工处理':'尚无执行记录'));
      card.append(title,el('p','help',(task.source?'从 '+location(task.source)+' ':'')+(task.target?'到 '+location(task.target)+' ':'')+(task.color?' / '+(colors[task.color]||task.color):'')),el('p','help','来源工单：'+(task.work_order_ids||[]).join('、')));
      const details=el('details','cycle-task-details');details.dataset.task=id;details.open=opened.has(id);
      details.append(el('summary','','查看计划和实际执行记录'),el('pre','',JSON.stringify({task,execution:action||null},null,2)));card.append(details);root.append(card);
    }
    for(const action of actions.filter(item=>!tasks.some(task=>(task.task_id||task.id)===(item.task_id||item.id)))) {
      const card=el('article','cycle-repair');card.append(el('strong','',taskNames[action.type]||action.type||'额外执行记录'),el('pre','',JSON.stringify(action,null,2)));root.append(card);
    }
  }
  function renderModel(cycle) {
    const records=observations(cycle), signature=records.map(key).join('\n');
    if(signature!==modelSignature) {
      const select=$('cycle-model-select');select.replaceChildren(new Option(records.length?'跟随最新实际观测':'尚无实际观测',''));
      records.forEach((item,index)=>select.add(new Option(item.phase+' · '+item.record.cabinet_id+' 柜 · '+item.record.timestamp,key(item,index))));
      if(selectedModel&&!records.some((item,index)=>key(item,index)===selectedModel))selectedModel='';select.value=selectedModel;modelSignature=signature;
    }
    const selected=records.find((item,index)=>key(item,index)===selectedModel)||records.at(-1), root=$('cycle-model');root.replaceChildren();
    if(!selected){text('cycle-model-meta','尚无真实相机观察，不补造模型结果。');text('cycle-model-json','尚无实际观测');return;}
    const record=selected.record,model=record.model||{},valid=model.source==='laya'&&!model.error&&model.model_response&&model.proposed_choice;
    text('cycle-model-meta',selected.phase+' · '+record.cabinet_id+' 柜 · '+record.timestamp+' · 轮次 '+(record.round_id||'未提供')+(selected.archivePath?' · 归档 '+selected.archivePath:''));
    const input=el('div','cycle-model-column');input.append(el('h4','','1 · 实际发送事实'));
    const facts=el('dl','cabinet-input');
    if(model.model_request?.state)for(const [name,value] of Object.entries(model.model_request.state)) {
      const row=el('div');row.append(el('dt','',name),el('dd','',typeof value==='object'?JSON.stringify(value):String(value)));facts.append(row);
    }else facts.append(el('p','help','没有实际请求记录，不能推断模型输入。'));
    input.append(facts);const links=el('div','cabinet-evidence-links');
    for(const [kind,title] of [['raw_image','相机原图'],['annotated_image','货格标注图']]){const url=evidenceURL(record,kind);if(url){const a=el('a','',title);a.href=url;a.target='_blank';a.rel='noopener';links.append(a);}}input.append(links);
    const suggestion=el('div','cycle-model-column');suggestion.append(el('h4','','2 · 原始建议与候选分数'),el('p','help '+(!valid?'cycle-alert':''),valid?'实际本地 Laya 响应'+(isNumber(model.http_wall_ms)?' · HTTP '+model.http_wall_ms.toFixed(1)+' ms':''):'调用失败或未调用：'+(model.error||model.source||'无响应记录')));
    for(const choice of ['continue','retry_observation','hold_review']){
      const probability=model.probabilities?.[choice],has=valid&&isNumber(probability)&&probability>=0&&probability<=1;
      const row=el('div','cabinet-probability'+(valid&&model.proposed_choice===choice?' chosen':''));row.append(el('span','',choices[choice]));
      const progress=el('progress');progress.max=1;progress.hidden=!has;if(has)progress.value=probability;row.append(progress,el('span','',has?(probability*100).toFixed(2)+'%':'未提供'));suggestion.append(row);
    }
    suggestion.append(el('p','cabinet-result','原始选择：'+(valid?choices[model.proposed_choice]||model.proposed_choice:'无有效模型选择')));
    const action=el('div','cycle-model-column');action.append(el('h4','','3 · 程序核验与最终处置'),el('p','cabinet-result '+(record.execution_choice!=='continue'?'cycle-alert':''),'最终处置：'+(choices[record.execution_choice]||record.execution_choice||'未提供')));
    const reasons=el('ul','cabinet-validation');for(const reason of record.validation_reasons||[])reasons.append(el('li','',typeof reason==='string'?reason:JSON.stringify(reason)));
    if(!reasons.children.length)reasons.append(el('li','','未提供核验理由，不补写模型内部推理。'));
    if(valid&&model.proposed_choice==='continue'&&record.execution_choice!=='continue')reasons.prepend(el('li','cycle-alert','模型建议继续，程序未放行已确认异常或未知。'));
    action.append(reasons,el('p','help','候选概率不是准确率；模型建议不直接修改场景或关闭工单。'));root.append(input,suggestion,action);
    text('cycle-model-json',JSON.stringify({phase:selected.phase,stage_archive_path:selected.archivePath||null,record},null,2));
  }
  function renderEvents(cycle) {
    const root=$('cycle-events');root.replaceChildren();
    const events=cycle?.events||[];
    if(!events.length){root.append(el('p','help','尚无本轮阶段事件。'));return;}
    for(const event of events.slice(-30).reverse()){
      const row=el('div','cycle-event');row.append(el('time','',event.timestamp||event.time||'时间未提供'),el('span','',translated(event.phase||event.event||event.type)+(event.message?' · '+event.message:event.detail?' · '+(typeof event.detail==='string'?event.detail:JSON.stringify(event.detail)):'')));root.append(row);
    }
  }
  function render() {
    if(!live)return;const cycle=currentView(),historyMode=Boolean(history||loading),phase=cycle?.phase||cycle?.status;
    text('cycle-phase',(historyMode?'历史回看 · ':'')+translated(phase));$('cycle-phase').className='status '+(cycle?.error?'error':live.busy&&!historyMode?'warn':'ok');
    $('cycle-history-banner').hidden=!historyMode;$('cycle-history-return').hidden=!historyMode;
    if(loading)text('cycle-history-banner','正在读取保存轮次 '+loading+'；启动和整改命令已禁用。');
    else if(history)text('cycle-history-banner','历史回看：'+history.cycle_id+'。这是保存的计划、相机观察与处理记录，不代表当前现场；启动和整改命令已禁用。');
    const info=cycle?'业务轮次 '+cycle.cycle_id+' · '+(scenarioNames[cycle.scenario]||cycle.scenario||'情境未提供')+' · seed '+(cycle.seed??'未提供')+' · 建立 '+(cycle.created_at||'未提供'):'尚无业务轮次。';
    text('cycle-round-info',info);
    const archive=$('cycle-archive');archive.classList.toggle('disabled',!cycle?.cycle_id);archive.setAttribute('aria-disabled',String(!cycle?.cycle_id));if(cycle?.cycle_id)archive.href='/api/cycle/archive/'+encodeURIComponent(cycle.cycle_id);else archive.removeAttribute('href');
    const active=phaseGroup(phase),stages=['placement','inspection','sorting','recheck','finished'];
    for(const item of $('cycle-stages').children){item.classList.toggle('active',item.dataset.stage===active);item.classList.toggle('done',active&&stages.indexOf(item.dataset.stage)<stages.indexOf(active));}
    controls();renderSummary(cycle);renderGrids(cycle);renderOrders(cycle);renderRepairs(cycle);renderModel(cycle);renderEvents(cycle);
  }
  async function historyList() {
    if(Date.now()-lastHistory<5000)return;lastHistory=Date.now();
    try{
      const response=await fetch('/api/cycle/history',{cache:'no-store'});if(!response.ok)return;
      const entries=await response.json();if(!Array.isArray(entries))return;const signature=JSON.stringify(entries);if(signature===historySignature)return;
      const select=$('cycle-history-select');select.replaceChildren(new Option('当前循环 · 实时状态',''));
      for(const entry of entries)if(entry.cycle_id)select.add(new Option(entry.cycle_id+' · '+translated(entry.status)+' · 待处理 '+(entry.open_orders??'—')+' / 已销项 '+(entry.closed_orders??'—'),entry.cycle_id));
      select.value=loading||history?.cycle_id||'';historySignature=signature;
    }catch(_){/* Live status remains independent from history availability. */}
  }
  function returnCurrent(){historySequence++;history=null;loading='';selectedModel='';modelSignature='';$('cycle-history-select').value='';render();}
  async function selectHistory(id){
    if(!id){returnCurrent();return;}const sequence=++historySequence;loading=id;render();
    try{
      const response=await fetch('/cycle-evidence/'+encodeURIComponent(id)+'/cycle.json',{cache:'no-store'});if(!response.ok)throw Error('历史读取失败 '+response.status);
      const result=await response.json(),cycle=result.cycle||result;if(sequence!==historySequence)return;
      if(cycle.cycle_id!==id)throw Error('保存轮次身份不一致');history=cycle;loading='';selectedModel='';modelSignature='';render();
    }catch(error){if(sequence!==historySequence)return;loading='';render();operationUntil=Date.now()+8000;text('cycle-operation',error.message);$('cycle-history-select').value=history?.cycle_id||'';}
  }
  async function submit(route,body){
    const stop=route==='/api/cycle/stop';
    if(!stop&&(history||loading||posting))return;
    if(!stop)posting=true;operationUntil=Date.now()+8000;controls();text('cycle-operation',stop?'已提交停止请求，等待停车与阶段取消确认…':'正在提交业务操作…');
    try{
      const response=await fetch(route,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}),result=await response.json();
      if(!response.ok)throw Error(result.error||'操作未接受');
      if(!stop)returnCurrent();if(route==='/api/cycle/resume')$('cycle-manual-note').value='';
      operationUntil=Date.now()+8000;text('cycle-operation',stop?'停止请求已接受；以实际阶段和停车结果为准。':'请求已接受；后续进度来自实际执行记录。');
    }catch(error){operationUntil=Date.now()+8000;text('cycle-operation','操作未完成：'+error.message);}finally{if(!stop)posting=false;controls();}
  }
  async function refresh(){
    try{const response=await fetch('/api/cycle/state',{cache:'no-store'});if(!response.ok)throw Error('接口返回 '+response.status);live=await response.json();render();historyList();}
    catch(error){text('cycle-phase','业务循环接口未连接');$('cycle-phase').className='status error';text('cycle-operation',error.message+'；原监控和停止入口仍独立可用。');$('cycle-start').disabled=true;$('cycle-resume').disabled=true;}
    finally{setTimeout(refresh,1500);}
  }
  $('cycle-controls').onsubmit=event=>{event.preventDefault();if($('cycle-start').disabled)return;
    const seed=Number($('cycle-seed').value),rounds=Number($('cycle-rounds').value),interval=Number($('cycle-interval').value);
    if(!Number.isInteger(seed)||seed<0||seed>2147483647||!Number.isInteger(rounds)||rounds<1||rounds>5||!Number.isInteger(interval)||interval<0||interval>300){operationUntil=Date.now()+8000;text('cycle-operation','请使用有效的种子、1–5轮和0–300秒轮间等待。');return;}
    const body={scenario:$('cycle-scenario').value,seed,rounds,interval_seconds:interval};
    if(body.scenario==='manual') {try{Object.assign(body,manualPayload());}catch(error){operationUntil=Date.now()+8000;text('cycle-operation',error.message);return;}}
    submit('/api/cycle/start',body);};
  $('cycle-stop').onclick=()=>submit('/api/cycle/stop',{});
  $('cycle-resume').onclick=()=>{const note=$('cycle-manual-note').value.trim();if(!note){operationUntil=Date.now()+8000;text('cycle-operation','请先填写模拟解除遮挡的处理说明。');return;}submit('/api/cycle/resume',{action:'clear_occlusion_and_recheck',note});};
  $('cycle-manual-note').oninput=controls;
  $('cycle-scenario').onchange=controls;
  $('cycle-layout-reset').onclick=()=>{initializeManual(true);controls();};
  $('cycle-history-select').onchange=()=>selectHistory($('cycle-history-select').value);
  $('cycle-history-return').onclick=returnCurrent;
  $('cycle-model-select').onchange=()=>{selectedModel=$('cycle-model-select').value;renderModel(currentView());};
  refresh();
})();
