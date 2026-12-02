"use strict";
const $ = id => document.getElementById(id);
const state = {item: null, live: null, busy: false, parent: null, catalog: false};
const binding = ["mission_id", "run_id", "plan_hash", "map_version", "inventory_version", "confirmation_id"];
const labels = {PREVIEW:"待确认", EXECUTING:"执行中", COMPLETED:"已完成", FAILED:"执行失败", STOPPED:"已停止", REPLAN_REQUIRED:"待重新规划", STALE:"运行已结束，请重新规划", RUNNING:"巡检中", RETURNING_HOME:"返回 HOME",
  HOLDING:"可规划", PATROL:"准备库存", STARTING:"正在启动", PAUSED:"已暂停",
  occupancy:"占用", identity:"货物身份", anomaly:"异常"};
const baseMap = new Image();
baseMap.src = "/api/auto/map";
baseMap.onload = draw;

async function call(path, payload) {
  const options = payload ? {method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(payload)} : {};
  const res = await fetch(path, {...options, cache:"no-store"});
  const data = await res.json();
  if (!res.ok) throw Error(data.error || "本机服务暂不可用");
  return data;
}
function draw(){
  const canvas = $("map"), context = canvas.getContext("2d"), item = state.item;
  context.clearRect(0,0,canvas.width,canvas.height);
  if (baseMap.complete && baseMap.naturalWidth) context.drawImage(baseMap,0,0,canvas.width,canvas.height);
  if (!item || !item.map) return;
  const m=item.map, [ox,oy,yaw]=m.origin, c=Math.cos(yaw), s=Math.sin(yaw);
  function px([x,y]){
    const dx=x-ox,dy=y-oy;
    return [(dx*c+dy*s)*canvas.width/(m.width*m.resolution),
      canvas.height-(-dx*s+dy*c)*canvas.height/(m.height*m.resolution)];
  }
  for(const leg of item.route.legs){
    context.beginPath();context.lineWidth=5;context.strokeStyle=leg.to==="HOME"?"#a2500c":"#087d72";
    context.setLineDash(leg.to==="HOME"?[8,6]:[]);
    leg.points.forEach((point,i)=>{const p=px(point);if(i)context.lineTo(...p);else context.moveTo(...p);});
    context.stroke();
  }
  context.setLineDash([]);
  const trace = item.recovery || {};
  for (const [points, color] of [[trace.nav_path, "#5f42b1"], [trace.trajectory, "#bd541d"]]) {
    if (!points?.length) continue;
    context.beginPath();context.lineWidth=3;context.strokeStyle=color;
    points.forEach((point,i)=>{if(i)context.lineTo(...px(point));else context.moveTo(...px(point));});
    context.stroke();
  }
  const sites=[...item.target_observation_poses.map(p=>({label:p.name,xy:p.map})),{label:"HOME",xy:[item.home_pose.x,item.home_pose.y]}];
  const alt=trace.replacement?.replacement;
  if(alt) sites.push({label:"替代观察位",xy:alt.map,color:"#5f42b1",labelY:25});
  for(const site of sites){
    const [x,y]=px(site.xy);context.beginPath();context.arc(x,y,7,0,7);context.fillStyle=site.color||"#182f31";context.fill();
    context.font="bold 16px system-ui";context.fillText(site.label,x+10,y+(site.labelY??-8));
  }
}
function confirmationReady(item) {
  return item?.status==="PREVIEW" && !state.busy &&
    $("allow-recovery").checked===Boolean(item.navigation_authority?.allow_recovery);
}
function render(item, options=true){
  if(state.item?.mission_id!==item.mission_id) {
    $("allow-recovery").checked=Boolean(item.navigation_authority?.allow_recovery);
    $("instruction").value=item.instruction;
  }
  state.item=item;
  $("source").textContent=item.source;
  $("plan-info").hidden=false;
  $("route-summary").textContent=[ "当前位置",...item.route.order ].join(" → ") +
    "，全程 "+item.route.length_m.toFixed(3)+" m · "+(item.parser==="MODEL"?"模型解析":"规则解析");
  $("checks").textContent="检查 "+item.inspection_requirements.map(x=>labels[x]).join("、");
  $("map-version").textContent=item.map_version;
  $("plan-notes").textContent=[
    "目标 "+item.target_slots.length+" 个",
    item.random_seed!==null ? "随机种子 "+item.random_seed : "",
    item.completed_targets.length ? "保留已完成 "+item.completed_targets.length+" 个" : "",
    item.deferred_targets.length ? "延期 "+item.deferred_targets.length+" 个" : "",
    item.removed_targets.length ? "移除 "+item.removed_targets.length+" 个" : ""
  ].filter(Boolean).join(" · ");
  $("route-legs").replaceChildren(...item.route.legs.map(leg=>{
    const li=document.createElement("li");
    li.textContent=(leg.from==="START"?"当前位置":leg.from)+" → "+leg.to+" · "+leg.length_m.toFixed(3)+" m";
    return li;
  }));
  $("stock-version").textContent=item.inventory_version;
  $("confirm").disabled=!confirmationReady(item);
  $("select-plan").disabled=item.status!=="PREVIEW"||state.busy;
  if(options){
    const selected=new Set(item.target_slots.map(x=>x.slot_id));
    while($("slots").children.length>1) $("slots").lastChild.remove();
    for(const id of item.slot_options){
      const label=document.createElement("label"), checkbox=document.createElement("input");
      checkbox.type="checkbox";checkbox.value=id;checkbox.checked=selected.has(id);
      label.append(checkbox," "+id);$("slots").append(label);
    }
  }
  const progress=item.progress||{}, motion=item.motion||{};
  const activeStation=Object.values(progress.stations||{}).find(row=>["NAVIGATING","OBSERVING","NAV_RETRY"].includes(row.state));
  const target=progress.phase==="RETURNING_HOME"?"HOME":activeStation?.station;
  $("progress").textContent=(labels[item.status]||item.status) +
    (progress.phase && progress.phase!==item.status? " · "+(labels[progress.phase]||progress.phase):"") +
    (target?" · "+target:"");
  $("pause").disabled=item.status!=="EXECUTING"||item.pause_requested;
  $("resume").disabled=item.status!=="EXECUTING"||!item.pause_requested||!!motion.owner||!motion.restful;
  $("stop").disabled=item.status!=="EXECUTING";
  $("revise").disabled=item.status!=="EXECUTING"||!!item.revision_request;
  $("continue").hidden=!["REPLAN_REQUIRED","FAILED"].includes(item.status)||!!item.stop_request;
  $("revision").textContent=item.revision_request
    ? (item.status==="REPLAN_REQUIRED"
      ? "旧路线已停稳。完成目标会保留，调整剩余目标后需重新确认。"
      : "正在请求暂停并核对停稳，请等待。")
    : item.stop_request?.phase==="STOPPED_SETTLED" ? "收到取消及物理停稳证据。" : "";
  if(item.result){
    $("results").hidden=false;
    $("result-rows").replaceChildren(...item.result.target_slot_results.map(row=>{
      const li=document.createElement("li");li.textContent=[row.slot_id,row.state,row.object_id||row.sku_id].filter(Boolean).join(" · ");return li;
    }));
    const stop=item.result.stop;
    $("result-note").textContent=stop
      ? (stop.phase==="STOPPED_SETTLED"?"已收到取消及物理停稳证据。":"停止已请求，停稳证据尚未确认。")
      : "观察帧 "+(item.result.vision_frames||0)+"，异常 "+(item.result.anomalies||[]).length+" 项";
  } else $("results").hidden=true;
  renderRecovery(item);
  draw();
}
function renderRecovery(item) {
  const auth=item.navigation_authority, trace=item.recovery||{};
  const state=trace.current||{};
  const limits=Object.values(auth?.stations||{});
  const boundary=limits[0];
  $("authority").textContent=auth?.allow_recovery && boundary
    ? "授权本任务换位 · 单站 "+boundary.max_adjustments+" 次 · 全任务 "+auth.max_mission_adjustments+
      " 次 · 距确认点 "+boundary.radius_m+" m 内 · 朝向差 ≤ "+boundary.max_yaw_delta_rad+" rad · 同货架和同批货位"
    : "自主换位未授权";
  $("viewpoint").textContent=state.candidate
    ? state.candidate+(state.action_uuid ? " · Nav2 "+state.action_uuid.slice(0,8) : "") : "等待观察位";
  const alt=trace.replacement?.replacement;
  const scores=Object.values(alt?.coverage || item.target_observation_poses?.[0]?.coverage || {}).map(x=>x.quality);
  const formatPosition=point=>point.map(value=>value.toFixed(2)).join("，");
  $("path-key").hidden=!(trace.nav_path?.length || trace.trajectory?.length);
  $("replacement-points").textContent=alt ? "原观察位（"+formatPosition(trace.replacement.original.map)+
    "） → 替代观察位（"+formatPosition(alt.map)+"）" : "";
  $("coverage").textContent=scores.length
    ? (alt ? "替代位 "+alt.name+" · " : "")+"最低预测覆盖评分 "+Math.min(...scores).toFixed(2) : "";
  $("remaining").textContent=(trace.completed||[]).length+" / "+item.selected_targets.length+" 已完成"+
    (trace.remaining?.length ? " · 待巡 "+trace.remaining.join("、") : "")+
    (trace.home ? " · 已返回 HOME" : "");
  $("frontier").textContent=item.frontier_status||"本轮探索未运行";
  const phases={active_viewpoint_invalidated:"原目标持续占据",cancel_requested:"请求取消旧目标",
    cancel_ack:"收到取消回执",action_terminal:"Action 终态",STOPPED_SETTLED:"物理停稳",
    viewpoints_regenerated:"重新生成观察位",replacement_selected:"已重算路径并选中替代位",
    action_accepted:"Nav2 已接收目标",regeneration_denied:"超出确认范围",fail_closed_r3_stop:"请求 R3 安全停止"};
  $("recovery-events").replaceChildren(...(trace.timeline||[]).slice(-14).map(ev=>{
    const li=document.createElement("li");
    li.textContent=[phases[ev.event]||ev.event, ev.uuid?.slice(0,8), ev.replacement?.name||ev.candidate,
      ev.event==="action_terminal"?({4:"成功",5:"已取消",6:"已中止"}[ev.status]||ev.status):"",
      ev.event==="cancel_ack"?(ev.matched?"UUID 匹配":"UUID 未确认"):"",
      ev.event==="viewpoints_regenerated"?ev.reachable+" 个可达":""].filter(Boolean).join(" · ");
    return li;
  }));
}
async function prepare(event, selection){
  event.preventDefault();if(state.busy)return;
  state.busy=true;$("plan").disabled=true;$("confirm").disabled=true;
  $("message").textContent="正在核对库存并计算往返路线…";
  try{
    const data = {instruction:$("instruction").value,parser:"RULES"};
    const options={auto_recovery:$("allow-recovery").checked};
    if($("area").value) options.area=$("area").value;
    if($("level").value) options.level=Number($("level").value);
    if($("quantity").value) options.quantity=Number($("quantity").value);
    if($("priority").value) options.priority=$("priority").value;
    if($("seed").value) options.random_seed=Number($("seed").value);
    if($("random-targets").checked) options.random_targets=true;
    if($("random-order").checked) options.random_order=true;
    if(Object.keys(options).length) data.options=options;
    if(state.parent) data.parent_mission_id=state.parent;
    else if(selection&&state.item?.parent_mission_id) data.parent_mission_id=state.item.parent_mission_id;
    if(selection) data.slots=[...$("slots").querySelectorAll("input:checked")].map(x=>x.value);
    const item=await call("/api/mission/plan",data);
    state.busy=false;
    state.parent=null;
    history.replaceState(null,"","/ai/?id="+item.mission_id);
    render(item);
    $("message").textContent="请核对货位、访问顺序及 HOME 返回段。";
  }catch(error){$("message").textContent=error.message;}
  finally{state.busy=false;$("plan").disabled=false;}
}
$("draft").addEventListener("submit",event=>prepare(event,false));
$("select-plan").onclick=event=>prepare(event,true);
$("allow-recovery").addEventListener("change",()=>{
  if(state.item?.status!=="PREVIEW") return;
  const allowed=confirmationReady(state.item);
  $("confirm").disabled=!allowed;
  $("message").textContent=allowed ? "请核对预览中的任务和授权。" : "换位授权已改变，请重新生成路线。";
});
$("confirm").onclick=async()=>{
  if(!confirmationReady(state.item))return;
  const item=state.item, payload=Object.fromEntries(binding.map(key=>[key,item[key]]));payload.confirmed=true;
  state.busy=true;$("confirm").disabled=true;
  try{render(await call("/api/mission/confirm",payload),false);$("message").textContent="已确认，任务交给正式巡检系统。";}
  catch(error){$("message").textContent=error.message;}
  finally{state.busy=false;}
};
for(const action of ["pause","resume","stop","revise"]){
  $(action).onclick=async()=>{
    const item=state.item;
    try{await call("/api/mission/"+action,{mission_id:item.mission_id,run_id:item.run_id});$("message").textContent="已提交操作。";}
    catch(error){$("message").textContent=error.message;}
  };
}
$("continue").onclick=()=>{
  const item=state.item;
  state.parent=item.mission_id;
  $("instruction").value=item.instruction;
  $("instruction").focus();
  $("message").textContent="可更改指令增减货位。已完成的目标会自动剔除。";
};
async function refresh(){
  if(state.busy)return;
  try{
    if(!state.catalog){
      const catalog=await call("/api/mission/catalog");
      for(const [control, rows] of [["area",catalog.areas],["level",catalog.levels]]){
        for(const row of rows) $(control).append(new Option(row,row));
      }
      state.catalog=true;
    }
    const id = new URLSearchParams(location.search).get("id");
    if(id)render(await call("/api/mission/state?id="+encodeURIComponent(id)),!state.item);
    else{
      state.live=await call("/api/mission/state");
      $("progress").textContent=labels[state.live.phase]||"等待运行就绪";
      $("frontier").textContent=state.live.frontier_status||"本轮探索未运行";
    }
    const list=await call("/api/mission/history");
    $("history").replaceChildren(...list.items.map(item=>{
      const li=document.createElement("li"), a=document.createElement("a");
      a.href="/ai/?id="+item.mission_id;a.textContent=item.instruction+" · "+(labels[item.status]||item.status);li.append(a);return li;
    }));
  }catch(error){$("message").textContent="运行连接尚未就绪。";}
}
refresh();setInterval(refresh,1200);
