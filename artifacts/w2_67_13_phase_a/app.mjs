import {gridToMap,mapToScreen,screenToMap,screenCell,mapToWorld,zoomAt} from "./map-transform.mjs";

const $ = id=>document.getElementById(id);
const canvas=$("map");
const ctx=canvas.getContext("2d");
let meta=null, raster=null, state=null, view=null, mode="pan", gesture=null, aim=null, focus=null;
let loading=false, online=false, localMessage="", foldedCamera=false, shownCamera=null, lastSlotGroup="";
const setText=(id,text)=>{if($(id).textContent!==text)$(id).textContent=text;};
const phaseNames={offline:"等待连接",ready:"已停稳",draft:"等待审核",preview:"等待确认",dispatching:"正在交接",
  navigating:"正在导航",settling:"正在停稳",pausing:"正在暂停",arrived:"已到达并停稳",review_required:"需要重新审核",
  stopping:"正在安全停止",stopped:"已确认安全停稳",stop_failed:"停稳未确认"};
const active=()=>["dispatching","navigating","settling","pausing","stopping"].includes(state?.phase);
const locked=()=>!online||active()||["stopped","stop_failed"].includes(state?.phase);
const visualPoint=()=>state?.draft?.kind==="point" ? state.draft : state?.plan?.goal_pose;

async function request(path,body) {
  const response=await fetch(path, body===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json"},
    body:JSON.stringify({run_id:state?.run_id,...body})});
  const data=await response.json();
  if(!response.ok)throw Error(data.error||data.notice||"请求未完成，请稍后重试。");
  return data;
}

function installMap(next) {
  meta=next;
  raster=document.createElement("canvas");
  raster.width=meta.width;raster.height=meta.height;
  const rc=raster.getContext("2d"), pixels=rc.createImageData(meta.width,meta.height);
  for(let row=0;row<meta.height;row++) for(let i=0;i<meta.width;i++) {
    const v=meta.cells[(meta.height-1-row)*meta.width+i];
    const color=v<0?((row+i)%8<2?[164,177,186]:[180,192,200]):v>0?[52,69,79]:[246,249,250];
    pixels.data.set([...color,255],(row*meta.width+i)*4);
  }
  rc.putImageData(pixels,0,0);
  focus=null;
  fit();
}

function fit() {
  if(!meta)return;
  const w=canvas.clientWidth,h=canvas.clientHeight;
  const scale=Math.max(.4,Math.min((w-92)/meta.width,(h-56)/meta.height));
  view={x:(w-meta.width*scale)/2+20,y:(h-meta.height*scale)/2,scale};
  draw();
}
const bounds=()=>canvas.getBoundingClientRect();
const pointer=event=>{const b=bounds();return [event.clientX-b.left,event.clientY-b.top];};
const screen=xy=>mapToScreen(xy,meta,view);
function zoom(factor,point) {
  if(!view)return;
  view=zoomAt(view,point,Math.min(48,Math.max(.65,view.scale*factor)));
  draw();
}
const middle=()=>[canvas.clientWidth/2,canvas.clientHeight/2];

function line(points,color,width,dashes=[]) {
  if(!points||points.length<2)return;
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineJoin="round";ctx.lineCap="round";ctx.setLineDash(dashes);
  ctx.beginPath();
  points.forEach((point,index)=>index?ctx.lineTo(...screen(point)):ctx.moveTo(...screen(point)));
  ctx.stroke();ctx.setLineDash([]);
}
function label(text,x,y,color="#193947") {
  ctx.font="600 12px Microsoft YaHei UI, sans-serif";
  ctx.lineJoin="round";ctx.lineWidth=3;ctx.strokeStyle="#f5fafc";ctx.strokeText(text,x,y);
  ctx.fillStyle=color;ctx.fillText(text,x,y);
}
function pin(pose,color,isGoal=false) {
  const [x,y]=screen([pose.x,pose.y]);
  const heading=-(pose.yaw-meta.origin[2]);
  ctx.save();ctx.translate(x,y);ctx.rotate(heading);
  ctx.fillStyle=color;ctx.strokeStyle="#fff";ctx.lineWidth=2;
  ctx.beginPath();
  if(isGoal) {
    ctx.arc(0,0,5,0,Math.PI*2);
    ctx.moveTo(6,-2);ctx.lineTo(20,-2);ctx.lineTo(20,-6);ctx.lineTo(28,0);ctx.lineTo(20,6);
    ctx.lineTo(20,2);ctx.lineTo(6,2);ctx.closePath();
  } else {
    ctx.moveTo(13,0);ctx.lineTo(-8,-8);ctx.lineTo(-5,0);ctx.lineTo(-8,8);ctx.closePath();
  }
  ctx.stroke();ctx.fill();ctx.restore();
  return [x,y];
}
function draw() {
  if(!meta||!view||!raster)return;
  const dpr=window.devicePixelRatio,w=canvas.clientWidth,h=canvas.clientHeight;
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)) {
    canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
  }
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(raster,view.x,view.y,meta.width*view.scale,meta.height*view.scale);
  for(const rack of meta.racks) {
    const [x,y]=screen(rack.map),m=view.scale/meta.resolution;
    ctx.save();ctx.translate(x,y);ctx.rotate(-(rack.yaw-meta.origin[2]));
    ctx.fillStyle="rgba(39,89,108,.42)";ctx.strokeStyle="#456775";ctx.lineWidth=1;
    ctx.fillRect(-rack.width*m/2,-rack.depth*m/2,rack.width*m,rack.depth*m);
    ctx.strokeRect(-rack.width*m/2,-rack.depth*m/2,rack.width*m,rack.depth*m);ctx.restore();
    label(rack.id,x-8,y+4);
  }
  for(const slot of meta.slots) {
    const [x,y]=screen(slot.map);
    ctx.fillStyle=slot.level==="L1"?"#39667b":"#7195a2";
    ctx.fillRect(x-3,y+(slot.level==="L1"?-4:1),6,3);
  }
  ctx.fillStyle="rgba(177,74,83,.72)";
  for(const pt of state?.scan||[]) {
    const [x,y]=screen(pt);ctx.fillRect(x-1,y-1,2,2);
  }
  const home=screen([meta.home.x,meta.home.y]);
  ctx.strokeStyle="#4a6b7a";ctx.fillStyle="white";ctx.lineWidth=1.5;
  ctx.fillRect(home[0]-4,home[1]-4,8,8);ctx.strokeRect(home[0]-4,home[1]-4,8,8);
  label("起点",home[0]+9,home[1]-7);
  line(state?.plan?.path,"#2868a0",2.5);
  line(state?.actual_path,"#4786b6",1.2,[4,3]);
  line(state?.trajectory,"#a2581e",2.8);
  const target=state?.plan?.goal_pose||visualPoint();
  if(target) {
    const yaw=aim??target.yaw??Math.atan2(target.y-(state?.pose?.y||0),target.x-(state?.pose?.x||0));
    const pos=pin({...target,yaw},"#275ca6",true);
    label(state?.plan?.observation?"观察位":"导航目标",pos[0]+8,pos[1]+15);
  }
  if(state?.pose)pin(state.pose,"#066b71");
  if(focus&&document.activeElement===canvas) {
    const [x,y]=screen(focus);
    ctx.strokeStyle="#0b6f75";ctx.lineWidth=1;
    ctx.beginPath();ctx.moveTo(x-7,y);ctx.lineTo(x+7,y);ctx.moveTo(x,y-7);ctx.lineTo(x,y+7);ctx.stroke();
  }
  canvas.dataset.view=JSON.stringify(view);
}

function toggleMode(next) {
  mode=next;canvas.dataset.mode=mode;
  for(const id of ["pan","point","inspect"])$(id).setAttribute("aria-pressed",String(id===mode));
  render();
}

function reviewSlots() {
  const choice=state?.draft?.kind==="inspection"?state.draft.id:"";
  if(choice===lastSlotGroup)return;
  lastSlotGroup=choice;const root=$("slot-list");root.replaceChildren();
  const rack=meta?.slots.find(x=>x.id===choice)?.rack??choice;
  const slots=(meta?.slots||[]).filter(row=>row.rack===rack);
  $("selected-rack").hidden=!slots.length;
  for(const id of [rack,...slots.map(x=>x.id)]) {
    const button=document.createElement("button");button.textContent=id===rack?"整组货架":id;
    button.disabled=locked();button.setAttribute("aria-pressed",String(choice===id));
    button.addEventListener("click",()=>selectInspection(id));
    root.append(button);
  }
}

function render() {
  const status=online?state?.phase:"offline", plan=state?.plan, draft=state?.draft;
  setText("connection",online?"仿真已连接":"连接已中断");
  setText("robot-status",phaseNames[status]??"等待定位");
  setText("owner",!online?"控制权待确认":state?.owner?"导航持有控制权":"控制权空闲");
  setText("speed",online&&state?.velocity?`速度 ${Math.abs(state.velocity.linear).toFixed(2)} 米/秒`:"速度 —");
  const guidance={preview:"核对目标、朝向与路线后，再开始导航。",navigating:"可查看机器人位置和实际轨迹。",
    arrived:"已到达并停稳。可以查看结果或选择下一处。",review_required:"查看停稳结果，再重新计算路线。",
    stopped:"已确认安全停稳。本次运行的运动已锁定。",stop_failed:"物理停稳尚未确认。"};
  setText("review-help",guidance[status]??"先选择一个地面位置或货架。");
  setText("status-text",localMessage||(!online?"连接已中断，等待现场数据。":state?.notice)||"正在连接仿真。");
  setText("map-tip",!meta?"正在同步本次地图":locked()?"拖动平移 · 滚轮缩放":mode==="point"?
    (draft?.kind==="point"?"再点一次或拖动箭头来设置朝向":"点击地面来选择导航点"):
    mode==="inspect"?"点击要查看的货架":"拖动平移 · 滚轮缩放");
  setText("position",online&&state?.pose?`${state.pose.x.toFixed(2)}, ${state.pose.y.toFixed(2)} 米（地图）`:"等待定位");
  const target=plan?.goal_pose??(draft?.kind==="point"?draft:null);
  const world=target&&meta?mapToWorld([target.x,target.y],meta.datum):null;
  setText("goal",world?`${world[0].toFixed(2)}, ${world[1].toFixed(2)} 米`:draft?.id||"未选择");
  setText("heading",target?.yaw!=null?`${(target.yaw*180/Math.PI).toFixed(0)}°`:target?"自动确定":"—");
  setText("distance",plan?`${plan.length_m.toFixed(2)} 米`:"—");
  setText("eta",plan?`约 ${plan.eta_s} 秒`:"—");
  setText("reachable",plan?"可达":"待计算");
  setText("validity",status==="review_required"?"路线已失效":
    ["stopped","stop_failed","stopping"].includes(status)?"执行已停止":plan?"已核对当前路线":"待确认");
  setText("version",meta?.version??"—");
  setText("ending",plan?.end??"目标处");
  setText("risk",plan?.risk??"路线要通过当前地图、障碍和机器人通行范围检查。");
  $("cover-row").hidden=!plan?.observation;
  if(plan?.observation)setText("coverage",plan.observation.slots.join("、"));
  $("angle-line").hidden=draft?.kind!=="point"||locked();
  if(document.activeElement!==$("angle"))$("angle").value=draft?.yaw!=null?Math.round(draft.yaw*180/Math.PI):"";
  $("confirm").hidden=status!=="preview"||!plan;
  $("confirm").disabled=loading||locked()||!state?.restful||!!state?.owner;
  $("calculate").hidden=status==="preview";
  $("calculate").disabled=!draft||locked()||loading||!state?.restful;
  $("clear").disabled=!draft||locked()||loading;
  $("pause").hidden=status!=="navigating";
  $("stop").disabled=!online||["stopped","stopping","stop_failed"].includes(status);
  $("results").hidden=!state?.settle&&!state?.stop;
  if(state?.settle||state?.stop)setText("proof",(state.stop?.ok||state.settle?.joint_window_s)?
    `物理停稳已确认 · 联合观测 ${(state.stop?.joint_window_s??state.settle.joint_window_s).toFixed(2)} 秒`:"停稳尚未确认");
  const step=status==="arrived"?3:active()?2:status==="preview"?1:["stopped","stop_failed"].includes(status)?-1:0;
  [...$("steps").children].forEach((item,index)=>item.classList.toggle("current",step===index));
  reviewSlots();
  $("camera").hidden=foldedCamera||!state?.camera_stamp||!online;
  $("camera-message").hidden=foldedCamera;
  setText("camera-message",online&&state?.camera_stamp!=null?`实时画面 · 仿真 ${state.camera_stamp.toFixed(1)} 秒`:"实时画面不可用");
  if(!foldedCamera&&online&&state?.camera_stamp!=null&&shownCamera!==state.camera_stamp) {
    shownCamera=state.camera_stamp;$("camera").src="/api/camera?v="+shownCamera;
  }
  draw();
}

async function refresh() {
  try {
    const next=await request("/api/state");
    if(!meta||next.map_version!==meta.version||next.run_id!==meta.run_id) {
      const map=await request("/api/map");
      if(map.version!==next.map_version||map.run_id!==next.run_id)throw Error("等待地图版本同步。");
      installMap(map);
    }
    if(!state||next.run_id!==state.run_id||next.revision>state.revision
        ||(next.revision===state.revision&&next.sample_at>=(state.sample_at??0)))state=next;
    online=true;
  } catch {online=false;}
  render();
}

const act=async action=>{
  if(loading||locked())return;
  loading=true;localMessage="";render();
  try {await action();await refresh();}
  catch(error){localMessage=error.message;}
  finally{loading=false;aim=null;render();}
};

async function draft(target) {
  const next=await request("/api/draft",{map_version:meta.version,target});
  state={...state,...next,plan:null,phase:target?"draft":"ready"};
}
async function calculate() {
  localMessage="正在计算实际路线…";render();
  const {plan}=await request("/api/preview",{revision:state.revision});
  state={...state,plan,phase:"preview"};localMessage="";
}
const selectInspection=id=>act(async()=>{await draft({kind:"inspection",id});await calculate();});
function rackAt(point) {
  return meta.racks.find(r=>{
    const x=point[0]-r.map[0], y=point[1]-r.map[1];
    const c=Math.cos(r.yaw),s=Math.sin(r.yaw);
    return Math.abs(c*x+s*y)<=r.width/2&&Math.abs(-s*x+c*y)<=r.depth/2;
  });
}
function selectAt(screenPoint) {
  if(!meta||!view||locked())return;
  const cell=screenCell(screenPoint,meta,view);
  if(!cell){localMessage="请选择地图范围内的位置。";return render();}
  const p=screenToMap(screenPoint,meta,view), point=visualPoint();
  if(mode==="inspect"||mode==="pan") {
    const rack=rackAt(p);
    if(rack){toggleMode("inspect");return selectInspection(rack.id);}
    if(mode==="inspect"){localMessage="点击地图中标有编号的货架。";render();}
    return;
  }
  if(point&&state?.draft?.kind==="point") {
    if(Math.hypot(p[0]-point.x,p[1]-point.y)>.045) {
      act(()=>draft({...state.draft,yaw:Math.atan2(p[1]-point.y,p[0]-point.x)}));
    }
    return;
  }
  if(meta.cells[cell[1]*meta.width+cell[0]]!==0||rackAt(p)) {
    localMessage="此处不可通行，请选择已知的空地。";return render();
  }
  act(()=>draft({kind:"point",x:p[0],y:p[1],yaw:null}));
}

canvas.addEventListener("wheel",event=>{event.preventDefault();zoom(Math.exp(-event.deltaY*.00155),pointer(event));},{passive:false});
canvas.addEventListener("pointerdown",event=>{
  if(!meta||!view||event.button!==0)return;
  const at=pointer(event);canvas.setPointerCapture(event.pointerId);
  const p=visualPoint();
  const marker=p?screen([p.x,p.y]):null;
  gesture={at,last:at,moving:false,arrow:!locked()&&mode==="point"&&marker&&
    state?.draft?.kind==="point"&&Math.hypot(at[0]-marker[0],at[1]-marker[1])<=34};
});
canvas.addEventListener("pointermove",event=>{
  if(!gesture)return;
  const at=pointer(event),g=gesture;
  if(Math.hypot(at[0]-g.at[0],at[1]-g.at[1])>4)g.moving=true;
  if(g.moving) {
    if(g.arrow) {
      const p=screenToMap(at,meta,view),target=visualPoint();
      aim=Math.atan2(p[1]-target.y,p[0]-target.x);
    } else view={...view,x:view.x+at[0]-g.last[0],y:view.y+at[1]-g.last[1]};
    draw();
  }
  g.last=at;
});
canvas.addEventListener("pointerup",event=>{
  if(!gesture)return;
  const g=gesture;gesture=null;
  if(g.arrow&&g.moving&&aim!=null)act(()=>draft({...state.draft,yaw:aim}));
  else if(!g.moving)selectAt(pointer(event));
});
canvas.addEventListener("pointercancel",()=>{gesture=null;aim=null;draw();});
canvas.addEventListener("keydown",e=>{
  if(!meta||!view)return;
  if(e.key==="Escape"){toggleMode("pan");return;}
  const directions={ArrowUp:[0,1],ArrowDown:[0,-1],ArrowLeft:[-1,0],ArrowRight:[1,0]};
  if(directions[e.key]){
    e.preventDefault();
    const [dx,dy]=directions[e.key],base=focus??(state?.pose?[state.pose.x,state.pose.y]:gridToMap([meta.width/2,meta.height/2],meta));
    focus=screenToMap([screen(base)[0]+dx*view.scale,screen(base)[1]-dy*view.scale],meta,view);draw();
  } else if(e.key==="Enter"&&focus){e.preventDefault();selectAt(screen(focus));}
});
for(const id of ["pan","point","inspect"])$(id).onclick=()=>toggleMode(id);
$("zoom-in").onclick=()=>zoom(1.3,middle());
$("zoom-out").onclick=()=>zoom(1/1.3,middle());
$("fit").onclick=fit;
$("angle").onchange=()=>{const v=Number($("angle").value);if(Number.isFinite(v)&&Math.abs(v)<=180)
  act(()=>draft({...state.draft,yaw:v*Math.PI/180}));};
$("calculate").onclick=()=>act(calculate);
$("clear").onclick=()=>act(()=>draft(null));
$("confirm").onclick=()=>act(async()=>{
  const keys=["run_id","plan_hash","map_version","start_pose","goal_pose","plan_id","revision"];
  await request("/api/confirm",{...Object.fromEntries(keys.map(k=>[k,state.plan[k]])),confirmed:true});
});
$("pause").onclick=()=>request("/api/pause",{}).catch(error=>{localMessage=error.message;render();});
$("stop").onclick=async()=>{
  localMessage="已请求安全停止，正在等待停稳证明。";render();
  try{await request("/api/stop",{});localMessage="";await refresh();}
  catch(error){localMessage=error.message;render();}
};
$("toggle-drawer").onclick=()=>{
  const closed=$("drawer").hidden=!$("drawer").hidden;
  $("toggle-drawer").setAttribute("aria-expanded",String(!closed));
  setText("toggle-drawer",closed?"打开路线":"收起路线");
};
$("toggle-camera").onclick=()=>{
  foldedCamera=!foldedCamera;
  $("toggle-camera").setAttribute("aria-expanded",String(!foldedCamera));
  setText("toggle-camera",foldedCamera?"展开":"收起");render();
};
$("results").onclick=()=>{$("proof").hidden=!$("proof").hidden;};
new ResizeObserver(draw).observe(canvas);
let fetching=false;
setInterval(async()=>{if(fetching||loading)return;fetching=true;try{await refresh();}finally{fetching=false;}},300);
toggleMode("pan");
void refresh();
