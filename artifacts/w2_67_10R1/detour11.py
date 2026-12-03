"""Insert a detachable fixture in the transit lane, leaving the observation pose free."""
import json
import os
from math import hypot
import subprocess
import time

from pilot11 import HERE, accept, follow, idle, log, ns, plan, pose, read

LOG="dynamic-detour-live.jsonl"
FIXTURE="w26710r1_transit"
TEXT="巡检 A1、A2、B1 第一层所有货位，先 A1 再 A2 再 B1，完成后返回 HOME。"
WORLD=(.32,-.60)
SIZE=(.48,.48)
MAP=(WORLD[0]+2.6,WORLD[1])


def run():
    idle()
    item=plan(TEXT,LOG)
    (HERE/"raw/detour-preview-link.json").write_text(json.dumps(item,ensure_ascii=False,indent=2))
    receipt=HERE/"missions"/item["mission_id"]/"confirmed.json"
    until=time.monotonic()+ (0 if os.getenv("W11_DETOUR_AUTOMATED")=="1" else 50)
    while not receipt.exists() and time.monotonic()<until:
        time.sleep(.25)
    if receipt.exists():
        log(LOG,"confirmation",actor="human_browser",mission_id=item["mission_id"],receipt=read(receipt))
    else:
        manual=item
        item=plan(TEXT,LOG)
        accept(item,LOG)
        log(LOG,"manual_ticket_pending",mission_id=manual["mission_id"])
    rid=item["run_id"]
    nav=[leg for leg in item["route"]["legs"] if leg["from"]=="obs_A1" and leg["to"]=="obs_A2"]
    assert len(nav)==1 and min(hypot(x-MAP[0],y-MAP[1]) for x,y in nav[0]["points"]) < .16
    inserted=None
    arm_observed=None

    def gz(which, kind, body):
        response=subprocess.run([*ns(rid),"gz","service","-s",f"/world/default/{which}","--timeout","3000",
                                 "--reqtype",kind,"--reptype","gz.msgs.Boolean","--req",body],
                                 capture_output=True,text=True,timeout=8)
        log(LOG,"gazebo_"+which,returncode=response.returncode,reply=response.stdout.strip(),note=response.stderr.strip())
        return response.returncode==0 and "data: true" in response.stdout

    def hook(s,progress):
        nonlocal inserted, arm_observed
        completed=progress.get("completed") or ()
        if inserted or progress.get("phase")!="RUNNING" or "obs_A1" not in completed \
                or "obs_A2" in completed or s["motion"].get("mode")!="AI_MISSION":
            return
        actual=pose(rid)
        x=actual["map"]["x"]
        if arm_observed is None:
            arm_observed=time.monotonic()
            log(LOG,"second_goal_active",mission_id=item["mission_id"],pose=actual,
                same_run=item["run_id"],mode=s["motion"].get("mode"))
            return
        if time.monotonic()-arm_observed<.3:
            return
        if x>2.20:
            raise RuntimeError(f"missed safe insertion window x={x}")
        if x<1.0:
            raise RuntimeError(f"unexpected AMCL pose for second goal x={x}")
        log(LOG,"insert_requested_during_navigation",mission_id=item["mission_id"],pose=actual,
            baseline_leg=nav[0]["length_m"],fixture_map=MAP,size=SIZE,goal="obs_A2")
        xx,yy=WORLD
        sdf=f"""<sdf version='1.8'><model name='{FIXTURE}'><static>true</static>
        <pose>{xx} {yy} .35 0 0 0</pose><link name='body'>
        <collision name='collision'><geometry><box><size>{SIZE[0]} {SIZE[1]} .7</size></box></geometry></collision>
        <visual name='visual'><geometry><box><size>{SIZE[0]} {SIZE[1]} .7</size></box></geometry></visual>
        </link></model></sdf>"""
        if not gz("create","gz.msgs.EntityFactory","sdf: "+json.dumps(sdf)):
            raise RuntimeError("fixture was not placed")
        inserted=pose(rid)
        log(LOG,"fixture_in_physics",mission_id=item["mission_id"],pose=inserted,goal="obs_A2")

    try:
        outcome=follow(item,LOG,hook)
        manager=(outcome["w260"].get("manager") or {})
        log(LOG,"acceptance",mission_id=item["mission_id"],inserted=bool(inserted),status=outcome["status"],
            completed=outcome["completed_targets"],safe_home=manager.get("safe_home"),
            planner_legs=[leg["length_m"] for leg in item["route"]["legs"]])
    finally:
        if inserted:
            try:
                gz("remove","gz.msgs.Entity",f'name: "{FIXTURE}" type: MODEL')
            except OSError as exc:
                log(LOG,"fixture_cleanup_with_runtime",detail=str(exc))
    return outcome


if __name__=="__main__":
    run()
