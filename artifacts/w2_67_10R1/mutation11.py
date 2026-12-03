"""Validate two independent confirmations after a completed-station checkpoint."""
import time

from pilot11 import BINDING,HERE,accept,follow,idle,log,plan,request

LOG="mutation-live.jsonl"
ORIGINAL="巡检 A 区所有第一层货位，先 A1 再 A2，完成后返回 HOME。"
ADDED="巡检 A1-L1-C1、A1-L1-C2、A2-L1-C1、A2-L1-C2、B2-L1-C1，先 A2 再 B2，完成后返回 HOME。"


def dispatch(item, after_station=None):
    accept(item,LOG)
    requested=False
    def hook(_state, progress):
        nonlocal requested
        if not requested and after_station in (progress.get("completed") or []):
            code,answer=request("revise",{"mission_id":item["mission_id"],"run_id":item["run_id"]})
            log(LOG,"revise_during_execution",mission_id=item["mission_id"],station=after_station,
                http_status=code,data=answer)
            if code!=202: raise RuntimeError(answer)
            requested=True
    return follow(item,LOG,hook if after_station else None)


def replay(item):
    body={k:item[k] for k in BINDING}|{"confirmed":True}
    code,value=request("confirm",body)
    log(LOG,"old_confirmation_replay",mission_id=item["mission_id"],http_status=code,data=value)
    assert code==409


def run():
    idle()
    old=plan(ORIGINAL,LOG)
    step=dispatch(old,"obs_A1")
    if step["status"]!="REPLAN_REQUIRED":
        raise RuntimeError("first revision checkpoint not available")
    done=set(step["completed_targets"])
    assert done=={"A1-L1-C1","A1-L1-C2"}
    idle()
    replay(old)
    plus=plan(ADDED,LOG,parent=old["mission_id"])
    assert set(plus["selected_targets"])=={"A2-L1-C1","A2-L1-C2","B2-L1-C1"}
    assert not done.intersection(plus["selected_targets"])
    assert set(plus["completed_targets"])==done
    assert plus["plan_hash"]!=old["plan_hash"]
    step2=dispatch(plus,"obs_A2")
    if step2["status"]!="REPLAN_REQUIRED":
        raise RuntimeError("second revision checkpoint not available")
    done2=set(step2["completed_targets"])
    assert done2==done|{"A2-L1-C1","A2-L1-C2"}
    idle()
    replay(plus)
    minus=plan("巡检 A 区所有第一层货位，完成后返回 HOME。",LOG,parent=plus["mission_id"])
    assert not minus["selected_targets"] and minus["route"]["order"]==["HOME"]
    assert minus["removed_targets"]==["B2-L1-C1"] and set(minus["completed_targets"])==done2
    assert len({x["plan_hash"] for x in (old,plus,minus)})==3
    result=dispatch(minus)
    manager=(result["w260"].get("manager") or {})
    log(LOG,"acceptance",passed=result["status"]=="COMPLETED" and bool(manager.get("safe_home")),
        phase=result["status"],completed=result["completed_targets"],removed=minus["removed_targets"],
        hashes=[x["plan_hash"] for x in (old,plus,minus)])
    idle()
    return result


if __name__=="__main__":
    run()
