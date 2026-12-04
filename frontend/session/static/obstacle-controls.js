import { mountObstacle } from '/static/obstacle.mjs';

const reasons = {
  outside_map: '占地超出地图边界', unknown_cell: '占地包含未知区域',
  occupied_cell: '占地与墙或其他占据格重叠', protected_circle: '离返航点、观察站或机器人太近',
  protected_rectangle: '占地与货架保护区重叠', malformed_grid: '占据栅格不可用',
};
const done = {spawn: ['obstacle_spawned', 'spawn_failed', 'spawn_unverified'], remove: ['obstacle_removed', 'remove_failed', 'remove_unverified']};
const coords = (point) => point.map(v => Number(v).toFixed(3)).join(', ');

export function mountObstacleControls({host, post, drawFootprint, ready}) {
  const panel = document.createElement('section');
  panel.id = 'w26719-obstacle';
  const title = document.createElement('strong');
  title.textContent = '地图定点障碍';
  const controls = document.createElement('div');
  const [select, confirm, remove] = ['地图选点', '确认放置', '移除当前障碍'].map((label) => {
    const btn = document.createElement('button');
    btn.textContent = label;
    btn.type = 'button';
    controls.append(btn);
    return btn;
  });
  const coordinate = document.createElement('p');
  coordinate.dataset.obstacleCoordinates = '';
  const hint = document.createElement('p');
  hint.setAttribute('role','status');
  panel.append(title, controls, coordinate, hint);
  host.prepend(panel);
  let selecting=false, status=null, epoch=0, lastResult='', pending=null, sending=false;
  let pickedEntity=null, footprint=null, ghost=null;
  const ui = {};
  const current = () => status?.obstacle;
  const errorText = (r) => reasons[r.reason] || r.error || '无法完成操作';
  const allowed = () => ready() && ['LIVE','MOCK'].includes(current()?.source) && !!current()?.status;
  const prefix = () => current()?.source === 'MOCK' ? 'MOCK · ' : '';
  const instances = () => current()?.instances || (current()?.active ? [current()] : []);
  const active = () => instances().length > 0;
  const pendingStage = () => ['SPAWNING','REMOVING'].includes(current()?.status);
  const draw = () => drawFootprint(ghost || footprint);
  const request = async (body) => {
    try { return await post(body); } catch (error) { return error.payload || {ok:false,error:error.message}; }
  };
  function sendResponse(op, result) {
    if (!result.ok) { lastResult=errorText(result); return; }
    if (result.source !== current()?.source || !Number.isFinite(result.request?.requested_at)) {
      lastResult='请求返回缺少同源回执，不能确认操作';
      return;
    }
    pending={op, wall:result.request.requested_at, since:performance.now()};
    lastResult='已提交，等待障碍回执';
  }
  const obstacle = mountObstacle({host:panel,
    drawFootprint(value) { footprint=value; draw(); render(); },
    async check({pose_map}) {
      const generation=epoch;
      const result=await request({op:'check',pose_map});
      if (generation===epoch) lastResult=result.ok ? '占地可用，拖动可调整或点击确认' : errorText(result);
      return result;
    },
    async place({x_m,y_m}) {
      const generation=epoch;
      sending=true;
      render();
      const result=await request({op:'spawn',pose_map:[x_m,y_m],yaw:0});
      if (generation===epoch) {
        sending=false;
        sendResponse('spawn',result);
        if (result.ok) {
          selecting=false;
          queueMicrotask(()=>{ if (generation===epoch) { obstacle.update({selecting:false}); render(); } });
        }
        render();
      }
      return result;
    },
  });
  function render() {
    const row=current(), stage=panel.dataset.obstacleState;
    const waiting=sending || Boolean(pending) || pendingStage();
    panel.dataset.origin = row?.source || 'OFFLINE';
    select.disabled=!selecting && (!allowed() || waiting || instances().length >= 3);
    select.textContent=selecting ? '取消选点' : '地图选点';
    select.setAttribute('aria-pressed',String(selecting));
    confirm.disabled=!allowed() || !selecting || stage!=='valid' || Boolean(ghost) || instances().length >= 3 || waiting;
    remove.disabled=!allowed() || !active() || waiting || !(pickedEntity || (instances().length === 1 && instances()[0].entity));
    const point=(ghost || footprint)?.pose_map || row?.pose_map;
    coordinate.textContent=point ? `map (${coords(point)}) m · 0.30 × 0.30 m` : '占地 0.30 × 0.30 m';
    if (active() && row?.pose_world) coordinate.textContent+=` · world (${coords(row.pose_world)}) m`;
    if (active()) {
      const phase = { REPLANNING: 'Nav2 正在重算', DETOUR_COMPLETE: 'Nav2 绕行完成', RETRY_UNCONFIRMED: '绕行未确认' };
      coordinate.textContent += ` · 实体位置 ${row.pose_confirmed ? '已确认' : '待确认'} · 雷达 ${row.lidar_confirmed ? '已检测' : '待检测'} · 代价地图 ${row.costmap_confirmed ? '已更新' : '待更新'} · ${phase[row.detour] || '等待航段验证'}`;
    }
    hint.textContent=prefix()+(row?.source==='ARCHIVE' ? '历史归档只读'
      : status?.system?.stop_latched ? '已安全停止，下一次启动后可放置障碍'
      : !allowed() ? '等待本次运行的障碍代理就绪'
      : ghost ? '拖动中，松开检查占地'
      : waiting ? (pending && performance.now()-pending.since>10000 ? '尚未收到回执，不能确认成功' : '等待障碍回执')
      : stage==='checking' ? '正在校验占地与保护区'
      : lastResult || (selecting ? '点击地图预览占地' : `已有 ${instances().length}/3 个障碍，点击障碍可选择移除`));
  }
  const watcher=new MutationObserver(render);
  watcher.observe(panel,{attributes:true,attributeFilter:['data-obstacle-state']});
  function reset() {
    epoch+=1;
    selecting=false; status=null; pending=null; sending=false; ghost=null; pickedEntity=null; lastResult='';
    ui.onResetDrag?.();
    obstacle.update({selecting:false});
    obstacle.reset();
    render();
  }
  select.onclick=()=>{
    if (select.disabled) return;
    epoch+=1;
    ghost=null; lastResult=''; selecting=!selecting;
    ui.onResetDrag?.();
    obstacle.update({selecting});
    if (!selecting) obstacle.reset();
    draw(); render();
  };
  confirm.onclick=()=>{ if (!confirm.disabled) obstacle.update({confirm:true}); };
  remove.onclick=async()=>{
    if (remove.disabled) return;
    sending=true; const generation=epoch;
    render();
    const result=await request({op:'remove',entity:pickedEntity || instances()[0]?.entity});
    if (generation!==epoch) return;
    sending=false; sendResponse('remove',result); render();
  };
  Object.assign(ui,{
    selectPoint(point) { return selecting && allowed() && obstacle.selectPoint(point); },
    selecting:()=>selecting,
    canDrag:()=>selecting && allowed() && !sending && !pending && instances().length < 3
      && Boolean(footprint) && ['valid','invalid'].includes(panel.dataset.obstacleState),
    dragPoint(point) { ghost={pose_map:[point.x_mm/1000,point.y_mm/1000],size_m:0.30,valid:false,dragging:true}; draw(); render(); },
    dropPoint(point) { ghost=null; draw(); ui.selectPoint(point); render(); },
    cancelDrag() { ghost=null; draw(); render(); },
    selectEntity(entity) {
      if (!allowed() || !instances().some(row=>row.entity===entity)) return false;
      pickedEntity=entity; lastResult='已选择地图上的障碍，可移除'; render(); return true;
    },
    update(next) {
      if (status && (status.run_id!==next.run_id || current()?.source!==next.obstacle?.source)) reset();
      status=next;
      if (selecting && (!allowed() || instances().length >= 3)) {
        selecting=false; ghost=null; ui.onResetDrag?.(); obstacle.update({selecting:false}); obstacle.reset();
      }
      if (pending) {
        const row=current();
        const ack=row?.timeline?.find(r=>done[pending.op].includes(r.event)
          && (r.requested_at === pending.wall || (r.requested_at == null && r.wall >= pending.wall)));
        if (ack) {
          lastResult=ack.event.endsWith('_unverified') ? '未取得 Gazebo 回读，请查看状态'
            : ack.event.endsWith('_failed') ? '障碍操作失败，请查看状态' : pending.op==='spawn'
            ? '已放置；移除后可重新选点' : row.method==='teleport_out_fallback'
              ? '已移出导航平面，未删除实体' : '所选障碍已移除';
          pending=null; pickedEntity=null;
        }
      }
      render();
    },
    reset,
    destroy() { watcher.disconnect(); obstacle.destroy(); },
  });
  render();
  return ui;
}
