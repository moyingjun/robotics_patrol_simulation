import { mountObstacle } from "/static/obstacle.mjs";

const reasons = {
  outside_map: "占地超出地图边界", unknown_cell: "占地包含未知区域",
  occupied_cell: "占地与墙或其他占据格重叠", protected_circle: "离返航点、观察站或机器人太近",
  protected_rectangle: "占地与货架保护区重叠", malformed_grid: "占据栅格不可用",
};

export function mountObstacleControls({host, post, drawFootprint, ready}) {
  const panel = document.createElement("section");
  panel.id = "w26719-obstacle";
  const title = document.createElement("strong");
  title.textContent = "地图定点障碍";
  const controls = document.createElement("div");
  const buttons = ["地图选点", "确认放置", "移除障碍"].map((label) => {
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = label;
    controls.append(button);
    return button;
  });
  const [select, confirm, remove] = buttons;
  const hint = document.createElement("p");
  hint.setAttribute("role", "status");
  panel.append(title, controls, hint);
  host.prepend(panel);
  let selecting = false, status = null, lastResult = "", removing = false, epoch = 0;
  const request = async (body) => {
    try { return await post(body); } catch (error) {
      return error.payload || {ok: false, error: error.message};
    }
  };
  const errorText = (result) => reasons[result.reason] || result.error || "当前无法放置障碍";
  const obstacle = mountObstacle({host: panel, drawFootprint,
    async check({pose_map}) {
      const token = epoch;
      const result = await request({op: "check", pose_map});
      if (token === epoch) lastResult = result.ok ? "位置可用；请用‘确认放置’提交。" : errorText(result);
      return result;
    },
    async place({x_m, y_m}) {
      const token = epoch;
      const result = await request({op: "spawn", pose_map: [x_m, y_m], yaw: 0});
      if (token === epoch) {
        lastResult = result.ok ? "已提交，等待仿真确认放置" : errorText(result);
        if (result.ok) {
          selecting = false;
          queueMicrotask(() => { if (token === epoch) { obstacle.update({selecting: false}); render(); } });
        }
      }
      return result;
    },
  });
  function render() {
    const obstacleState = panel.dataset.obstacleState;
    const stage = status?.obstacle?.status;
    const waiting = removing || ["SPAWNING", "REMOVING"].includes(stage) || obstacleState === "placing";
    const active = status?.obstacle?.active === true;
    const live = ready() && !!stage;
    select.disabled = !selecting && (!live || waiting || active);
    select.textContent = selecting ? "取消选点" : "地图选点";
    select.setAttribute("aria-pressed", String(selecting));
    confirm.disabled = !live || !selecting || obstacleState !== "valid" || active || waiting;
    remove.disabled = !status || !active || waiting;
    hint.textContent = obstacleState === "checking" ? "正在检查 0.80 × 0.80 米占地"
      : waiting ? "等待仿真处理障碍请求"
      : stage === "SPAWN_FAILED" || stage === "REMOVE_FAILED" ? "仿真未完成障碍操作，请查看状态后再试"
      : active ? "障碍已放置，可移除"
      : lastResult || (selecting ? "在地图上点击预览占地，不会立即放置。" : "选点后检查占地和保护区。");
  }
  const changes = new MutationObserver(render);
  changes.observe(panel, {attributes: true, attributeFilter: ["data-obstacle-state", "data-obstacle-mode"]});
  function reset() {
    epoch += 1;
    selecting = false;
    removing = false;
    lastResult = "";
    status = null;
    obstacle.update({selecting: false});
    obstacle.reset();
    render();
  }
  select.onclick = () => {
    lastResult = "";
    epoch += 1;
    selecting = !selecting;
    obstacle.update({selecting});
    render();
  };
  confirm.onclick = () => { if (!confirm.disabled) obstacle.update({confirm: true}); };
  remove.onclick = async () => {
    if (remove.disabled) return;
    removing = true;
    const token = epoch;
    render();
    const result = await request({op: "remove"});
    if (epoch !== token) return;
    removing = false;
    lastResult = result.ok ? "已提交移除请求" : errorText(result);
    render();
  };
  render();
  return {
    selectPoint: (point) => selecting && obstacle.selectPoint(point),
    selecting: () => selecting,
    update(next) {
      if (status && status.run_id !== next.run_id) reset();
      if (selecting && (!ready() || next.obstacle?.active)) reset();
      status = next;
      render();
    },
    reset,
    destroy() { changes.disconnect(); obstacle.destroy(); },
  };
}
