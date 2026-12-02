/* Real A-rack scene control. No navigation goals and no plan ledger updates. */
(()=>{
  const $=id=>document.getElementById(id);
  let state=null,selected='A-01',posting=false,refreshEpoch=0,pendingRecoveryChecked=false;
  const sceneOps=new Set(['install','add','move','remove']);
  const settledSceneIds=new Set();
  let pendingScene=null;
  try{pendingScene=JSON.parse(sessionStorage.getItem('warehouse.pendingScene')||'null');}catch{}
  const keepPending=value=>{if(!value&&pendingScene)settledSceneIds.add(pendingScene.operation_id);pendingScene=value;if(value)sessionStorage.setItem('warehouse.pendingScene',JSON.stringify(value));else sessionStorage.removeItem('warehouse.pendingScene');};
  const message=text=>{$('slot-message').textContent=text;};
  const cell=(parent,tag,text)=>{const e=document.createElement(tag);e.textContent=text;parent.append(e);return e;};
  const orderStatus={open:'OPEN · 待处理',awaiting_recheck:'AWAITING_RECHECK · 等待复查',
    recheck_failed:'RECHECK_FAILED · 复查仍不合格',recheck_unknown:'RECHECK_UNKNOWN · 复查无法确认',closed:'CLOSED · 已通过新图复查'};
  function workOrders(data){
    const ready=data.recheck_version==='W2.22',pending=(data.recheck_tasks||[]).filter(x=>x.status==='awaiting_camera');
    $('slot-recheck-run').disabled=!ready||posting||!state.can_capture||!pending.length;
    $('slot-recheck-readiness').textContent=ready?'已申请待复查 '+pending.length+' 项；点击下方按钮采集申请之后的新原生 RGB，并逐工单判断。':'当前后端尚未加载 W2.22；申请与复查按钮禁用，原有核验功能仍可使用。';
    const root=$('slot-work-orders'),opened=new Set([...root.querySelectorAll('details[open]')].map(x=>x.dataset.order));root.replaceChildren();
    if(!data.work_orders.length){cell(root,'p','本轮尚无异常工单。');return;}
    const link=(parent,label,record)=>{if(!record?.raw_image)return;const a=cell(parent,'a',label);a.href=record.raw_image;a.target='_blank';a.rel='noopener';};
    for(const order of data.work_orders){
      const card=cell(root,'article','');card.className='slot-order-card';card.dataset.order=order.id;card.dataset.status=order.status;
      const head=cell(card,'div','');head.className='slot-heading';cell(head,'strong',order.location_code+' · '+order.id);
      const badge=cell(head,'span',orderStatus[order.status]||order.status);badge.className='slot-order-status '+order.status;
      cell(card,'p',order.type==='missing'?'原始异常：视觉确认空位，预期 '+order.expected_material+' / '+order.expected_sku:
        '原始异常：预期 '+order.expected_material+' / '+order.expected_sku+'，实际 '+order.actual_material+' / '+order.actual_sku);
      const refs=cell(card,'div','');refs.className='slot-order-links';link(refs,'原始异常图片',order.source_evidence);
      link(refs,order.status==='closed'?'通过复查图片':'最近复查图片',order.last_recheck_evidence);
      const task=(data.recheck_tasks||[]).find(x=>x.id===order.active_recheck_task_id);
      if(task)cell(card,'p','申请 '+task.id+' · '+task.requested_at+' · '+(task.note||'未填写说明'));
      if(order.recheck_reason)cell(card,'p',order.recheck_reason);
      const button=cell(card,'button',order.status==='awaiting_recheck'?'已申请，重复点击保持同一任务':'已整改，申请复查');
      button.id='slot-request-'+order.id;button.type='button';button.className='secondary';
      button.disabled=!ready||posting||!state.can_capture||order.status==='closed';
      button.addEventListener('click',()=>action('request_recheck',{order_id:order.id,note:$('slot-recheck-note').value}));
      const details=cell(card,'details','');details.dataset.order=order.id;details.open=opened.has(order.id);
      cell(details,'summary','查看原始证据、申请和复查记录');
      cell(details,'pre',JSON.stringify({original:order.source_evidence,requests:(data.recheck_tasks||[]).filter(x=>x.work_order_id===order.id),
        latest_recheck:order.last_recheck_evidence||null,closure:order.closure_evidence||null},null,2));
    }
  }
  function inventory(){
    const data=state.inventory,ready=Boolean(data?.version==='W2.21');
    $('slot-inspection-new').disabled=!ready||posting||!state.can_capture;
    $('slot-inspection-capture').disabled=!ready||posting||!state.can_capture;
    $('slot-inspection-repeat').disabled=!ready||posting||!state.can_capture||!state.last_capture||state.last_capture.inspection_id!==data.inspection_id;
    if(!ready)return;
    workOrders(data);
    const latest=data.last_observation;
    $('slot-inventory-phase').textContent=latest?'已核验 · '+data.work_orders.filter(x=>x.status!=='closed').length+' 条待处理':'尚未拍摄';
    $('slot-inventory-note').textContent='巡检 '+(data.inspection_id||'尚未建立')+' · 台账 '+data.plan_id+(latest?' · 新图时间 '+latest.sensor_stamp:' · 建轮后拍摄新图')+' · 仅用于演示库存';
    const root=$('slot-inventory-rows');root.replaceChildren();
    for(const item of data.results){
      const row=document.createElement('tr');row.dataset.slot=item.slot_id;row.dataset.verdict=item.status;
      cell(row,'td',item.slot_id+'\n'+item.location_code);
      cell(row,'td',item.expected_material+'\n'+item.expected_sku);
      cell(row,'td',(item.actual_material||'未确认')+'\n'+(item.actual_sku||'SKU 未知'));
      const verdict=cell(row,'td',item.status);verdict.className='slot-verdict '+item.status;
      cell(verdict,'small',item.occupancy_evidence?'占用：'+item.occupancy+' · 视觉外观：'+(item.occupancy_evidence.matched_appearance||'未确认'):'占用：历史记录未评估');
      cell(verdict,'small',item.reason||'');
      const tickets=cell(row,'td','');
      for(const id of item.work_order_ids||[])cell(tickets,'small',id+' · 保留待处理');
      if(!item.work_order_ids?.length)tickets.textContent='—';
      if(latest){const link=cell(tickets,'a','查看相机原图');link.href=latest.raw_image;link.target='_blank';link.rel='noopener';}
      root.append(row);
    }
  }
  function render(){
    if(!state)return;
    if(!posting&&!pendingRecoveryChecked&&state.scene_reliability_version==='W2.23'){
      // Recover once on page load. Do not adopt another client's in-flight
      // request during normal polling; the server still serializes all writes.
      pendingRecoveryChecked=true;
      if(!pendingScene&&state.pending_scene_operations?.length===1){
        const pending=state.pending_scene_operations[0];
        if(pending.request&&!settledSceneIds.has(pending.operation_id))keepPending({...pending.request,operation_id:pending.operation_id});
      }
    }
    inventory();
    const available=state.can_edit&&!posting&&!pendingScene;
    $('slot-reconcile').disabled=!pendingScene||posting||!state.can_reconcile||state.scene_reliability_version!=='W2.23';
    $('slot-reconcile').textContent=pendingScene?'核实/继续上次场景操作 · '+pendingScene.operation_id.slice(0,8):'核实/继续上次场景操作';
    $('slot-phase').textContent=state.busy?'正在操作':state.enabled?'A区已启用':'尚未启用';
    $('slot-target').textContent='目标货位：'+selected;
    $('slot-blocked').textContent=state.blocked_reason||'已确认停车；操作只改变Gazebo场景，不改变台账。';
    for(const slot of ['A-01','A-02']){
      const button=$('slot-target-'+slot),box=state.slots[slot];
      button.classList.toggle('selected',selected===slot);
      button.setAttribute('aria-pressed',String(selected===slot));
      button.querySelector('.slot-content').textContent=!state.enabled?'未启用 / 未回读':box||'当前无箱';
      button.querySelector('.slot-detail').textContent=box?'MAT:'+box+' · '+state.catalog[box].sku+' · 场景外观：'+(state.appearances?.[box]||'未回读'):'LOC:'+slot+' 固定在货架';
    }
    $('slot-install').disabled=!available||state.enabled;
    for(const id of ['slot-add','slot-move','slot-remove'])$(id).disabled=!available||!state.enabled;
    $('slot-appearance').disabled=!available||!state.enabled||!state.supported_appearances?.includes('yellow');
    $('slot-photo').disabled=posting||!state.can_capture;
    $('slot-source-note').textContent='仿真场景状态，非机器人识别结果 · 标签边长 '+state.label_side_mm+' mm';
    if(state.last_capture){
      const c=state.last_capture;
      $('slot-image').src=c.raw_image;
      $('slot-image').hidden=false;
      $('slot-vision').textContent=(c.at_inspection_a?'A点停车新图':'当前不在A点，不计作A区视觉验收')+' · 传感器时间 '+c.sensor_stamp+' · 实际解码：'+(c.decoded.map(x=>x.text).join('、')||'未读到身份');
      if(c.business_error)$('slot-vision').textContent+=' · 核验未完成：'+c.business_error;
    }
  }
  async function refresh(){
    const epoch=refreshEpoch;
    try{
      const response=await fetch('/api/slots/state',{cache:'no-store'});
      const value=await response.json();if(!response.ok)throw Error(value.error||'状态读取失败');
      // A poll started before a mutation finished must not resurrect its old pending state.
      if(epoch!==refreshEpoch)return;
      state=value;render();
    }catch(error){if(epoch===refreshEpoch)$('slot-blocked').textContent=String(error.message);}
  }
  async function action(operation,extra={}){
    if(posting)return;
    let body={operation,box:$('slot-box').value,slot:selected,...extra};
    if(operation==='add'&&!extra.operation_id)body.appearance=$('slot-appearance').value;
    const reliable=sceneOps.has(operation)&&state?.scene_reliability_version==='W2.23';
    if(reliable){
      if(pendingScene&&!extra.operation_id){message('上次结果尚待核实；请使用“核实/继续上次场景操作”，不要创建新请求。');return;}
      body.operation_id=extra.operation_id||crypto.randomUUID();keepPending(body);
    }
    refreshEpoch++;posting=true;render();message('正在执行并回读实际实体…');
    const controller=new AbortController(),timer=reliable?setTimeout(()=>controller.abort(),25000):null;
    try{
      const response=await fetch('/api/slots/action',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify(body),signal:controller.signal});
      const value=await response.json();
      if(!response.ok){
        if(reliable&&((response.status===409&&value.detail?.dispatch==='NOT_SENT')||value.detail?.historically_confirmed))keepPending(null);
        throw Error((value.operation_state?value.operation_state+' · ':'')+(value.error||'操作失败'));
      }
      if(reliable&&value.operation_state==='OPERATION_CONFIRMED')keepPending(null);
      if(value.state)state=value.state;
      message('操作完成：'+({install:'已启用A区双货位',add:'箱体已放入目标货位',move:'同一箱体已移动到目标货位',remove:'箱体已移除',capture:'已保存机器人原生RGB新图',begin_inspection:'已冻结新巡检台账；旧工单保留历史',submit_capture:'已重复提交；不会重复建单或销项',request_recheck:'已记录申请，尚未证明整改通过；等待新图复查',capture_recheck:'已保存新复查图，具体结论见各工单状态'}[operation]));
      if(value.result?.business_error)message('图像已保存，业务核验未完成：'+value.result.business_error);
      if(value.result?.replayed)message('上次操作已由实际 Scene 核实，未重复发送实体修改。');
      if(value.state_warning)message('实体操作已确认；当前状态展示异常：'+value.state_warning);
      $('slot-evidence').href=value.evidence;$('slot-evidence').hidden=false;
    }catch(error){message((reliable&&pendingScene?'结果待核实，未自动重发 · '+pendingScene.operation_id+' · ':'未完成：')+(error.name==='AbortError'?'HTTP等待结束，不能据此认定实体未改变':error.message));}
    finally{if(timer)clearTimeout(timer);refreshEpoch++;posting=false;await refresh();}
  }
  for(const slot of ['A-01','A-02'])$('slot-target-'+slot).addEventListener('click',()=>{selected=slot;render();});
  for(const [id,operation] of [['slot-install','install'],['slot-add','add'],['slot-move','move'],['slot-remove','remove'],['slot-photo','capture']])$(id).addEventListener('click',()=>action(operation));
  for(const [id,operation] of [['slot-inspection-new','begin_inspection'],['slot-inspection-capture','capture'],['slot-inspection-repeat','submit_capture']])$(id).addEventListener('click',()=>action(operation));
  $('slot-recheck-run').addEventListener('click',()=>action('capture_recheck'));
  $('slot-reconcile').addEventListener('click',()=>{if(pendingScene)action(pendingScene.operation,{...pendingScene});});
  refresh();setInterval(refresh,2500);
})();
