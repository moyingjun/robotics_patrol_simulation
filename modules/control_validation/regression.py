"""Repeat shutdown tests through the existing mission and R3 STOP interfaces."""
import argparse
import json
from math import dist
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic, sleep

import experiment
import live

HERE = live.HERE


def until(predicate, timeout, message):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        try:
            value = predicate()
        except (OSError, ValueError):
            value = None
        if value:
            return value
        sleep(.35)
    raise RuntimeError(message)


def latest_clock(rid):
    control, _ = live.paths(rid)
    p = control/"logs/stop-budget.jsonl"
    if p.is_file():
        rows=p.read_bytes().split(b"\n")[:-1]
        return json.loads(rows[-1])["sim_s"] if rows else 0.0
    return 0.0


def mission(case, limit):
    info = experiment.ready()
    rid = info["run_id"]
    minimum = 600 if case=="long" else limit-34 if case=="near_limit" else 0
    if minimum:
        until(lambda:latest_clock(rid)>=minimum,1400,"Clock did not reach the regression window")
    task = {"instruction":"先 A2 再 B1，巡检 A2-L1-C2、B1-L2-C2，完成后返回 HOME。",
            "parser":"RULES","options":{"auto_recovery":True}}
    item=experiment.admission(case,task)
    mid=item["mission_id"]
    primary=item["target_observation_poses"][0]["map"]
    start=(item["start_pose"]["x"],item["start_pose"]["y"])
    old_uuid=None
    new_start=None
    requested=False
    fixture="w211r3_stop_"+mid[:8]

    def during_motion(_rid,_mid,folder,state,progress):
        nonlocal old_uuid,new_start,requested
        if case=="near_limit" or requested or state["motion"].get("mode")!="AI_MISSION":
            return
        p=folder/"results/viewpoint-active.json"
        if not p.is_file():
            return
        goal=live.load(p)
        active=goal.get("action_uuid")
        if not goal.get("in_flight") or not active:
            return
        current=live.last_pose(rid)
        xy=current["x"],current["y"]
        if case=="recovery":
            if old_uuid is None:
                if dist(xy,start)>=.35 and dist(xy,primary)>.85:
                    experiment.obstacle(case,item,fixture,primary)
                    old_uuid=active
                    live.capture(case,"invalidation_fixture",mission_id=mid,goal_uuid=active,xy=xy)
                return
            if active==old_uuid or goal["map"]==primary:
                return
            if new_start is None:
                new_start=xy
                return
            if dist(xy,new_start)<.16:
                return
        elif dist(xy,start)<.35:
            return
        code,reply=live.request("stop",{"mission_id":mid,"run_id":rid})
        live.capture(case,"operator_stop",mission_id=mid,run_id=rid,goal_uuid=active,previous_uuid=old_uuid,
                     http_status=code,detail=reply,sim_clock_recent=latest_clock(rid),xy=xy)
        requested=code==202

    try:
        outcome=live.follow(case,item,during_motion)
    finally:
        if old_uuid and not requested and not (live.paths(rid)[0]/"control/stop_state.json").is_file():
            experiment.obstacle(case,item,fixture,primary,do_remove=True)
    return outcome


def archive(rid):
    return until(lambda:(HERE/"raw"/rid/"archive-complete").is_file(),350,"Archive did not settle")


def with_stack(case,limit,body=mission,settings=None):
    previous=(HERE/"raw/live.run").read_text().strip()
    env={**os.environ,"W12_HOLD_S":"1800","W211R3_SIM_LIMIT":str(limit),**(settings or {})}
    with (HERE/"raw"/(case+"-console.log")).open("ab") as sink:
        with subprocess.Popen([sys.executable,"-B",str(HERE/"serve.py")],stdout=sink,stderr=subprocess.STDOUT,env=env) as process:
            rid=until(lambda:(s if (s:=(HERE/"raw/live.run").read_text().strip())!=previous else None),40,"New run ID unavailable")
            try:
                body(case,limit)
            finally:
                ensure_stop(rid)
                archive(rid)


def ensure_stop(rid):
    proof = HERE/"raw"/rid/"archive-complete"
    if not proof.is_file() and not (live.paths(rid)[0]/"control/stop_state.json").is_file():
        live.shutdown()


def suite():
    rid=(HERE/"raw/live.run").read_text().strip()
    try:
        mission("normal",3000)
    finally:
        ensure_stop(rid)
        archive(rid)
    for case, limit in (("recovery",3000),("near_limit",175),("long",3000)):
        try:
            with_stack(case,limit)
        except Exception as error:
            live.capture("regression", "case_error",stage=case,error=str(error))
            if subprocess.run(["flock","-n","/tmp/w260_stack.lock","-c","true"]).returncode:
                raise


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("case",choices=("suite","normal","recovery","near_limit","long"))
    ap.add_argument("--limit",type=float,default=3000)
    args=ap.parse_args()
    if args.case=="suite":
        suite()
    else:
        with_stack(args.case,args.limit)
