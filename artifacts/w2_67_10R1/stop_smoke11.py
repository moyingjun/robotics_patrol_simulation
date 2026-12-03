"""A necessary moving STOP smoke using the unchanged R3 route."""
import time

import json
import os

from pilot11 import HERE, accept, follow, idle, log, plan, pose, request

LOG="stop-smoke-live.jsonl"


def run():
    idle()
    for attempt in range(3):
        p=plan("巡检 B1 货架第一层所有货位，完成后返回 HOME。",LOG)
        try:
            accept(p,LOG)
            break
        except RuntimeError as exc:
            if attempt==2 or not any(w in str(exc) for w in ("定位", "库存", "起点", "Nav2")):
                raise
            time.sleep(1.5)
    x,y=(p["start_pose"][k] for k in ("x","y"))
    sent=False
    def hook(state, progress):
        nonlocal sent
        if sent or state["motion"].get("mode")!="AI_MISSION" or progress.get("phase")!="RUNNING":
            return
        current=pose(p["run_id"])
        q=current["map"]
        travelled=((x-q["x"])**2+(y-q["y"])**2)**.5
        if travelled<.20: return
        code,data=request("stop",{"mission_id":p["mission_id"],"run_id":p["run_id"]})
        log(LOG,"stop_request_while_moving",http_status=code,pose=current,amcl_displacement_m=travelled,
            mission_id=p["mission_id"],data=data)
        assert code==202
        sent=True
    result=follow(p,LOG,hook)
    proof=(result.get("stop") or {}).get("result") or {}
    log(LOG,"acceptance",passed=sent and result["status"]=="STOPPED" and proof.get("phase")=="STOPPED_SETTLED",
        mission_id=p["mission_id"],phase=proof.get("phase"),quiet_s=proof.get("joint_window_s"),
        cancel=proof.get("cancels"),actions=proof.get("action_outcomes"))


if __name__=="__main__":
    path=HERE/"raw/dynamic-detour-live.jsonl"
    if path.is_file() and not any(json.loads(row)["event"]=="fixture_in_physics"
                                  for row in path.read_text().splitlines()):
        pending=idle()
        os.environ["W11_DETOUR_AUTOMATED"]="1"
        from detour11 import run as detour
        try:
            detour()
        except (OSError,RuntimeError,AssertionError) as exc:
            log(LOG,"detour_retry_diagnostic",detail=str(exc),run_id=pending["run_id"])
    run()
