"""Keep fixture placements and task scope identical within each live contrast."""
import json
from math import atan2
import subprocess
from time import sleep

import experiment
import live

HERE=live.HERE
ROUTE=HERE.parent/"inventory_mapping/routes/w257_patrol_slam.json"
# These points are frozen in the experiment protocol before R3 execution.
CORRIDOR=((2.16,-.42),(3.57,.54))


def capture_contacts(rid):
    namespace=live.namespace(rid)
    topics=HERE/"raw"/"gazebo-transport-topics.txt"
    if topics.is_file():
        return
    with topics.open("w",encoding="utf-8") as file:
        for command in (("gz","topic","-l"),("gz","service","-l")):
            file.write(f"$ {' '.join(command)}\n")
            result=subprocess.run([*namespace,*command],capture_output=True,text=True,timeout=10)
            file.write(result.stdout+result.stderr)


def fixed_start_snapshot(rid):
    args=[*live.namespace(rid),"gz","topic","-e","-t","/world/default/dynamic_pose/info","-n","1","--json-output"]
    result=subprocess.run(args,text=True,capture_output=True,timeout=5,check=True)
    archive=HERE/"raw"/(rid+"-fixed-start.jsonl")
    archive.write_text(result.stdout,encoding="utf-8")
    frame=json.loads(result.stdout.splitlines()[0]); stamp=frame["header"]["stamp"]
    robot=next(p for p in frame["pose"] if p.get("name")=="turtlebot3_waffle")
    pos=robot["position"]; q={"x":0.0,"y":0.0,"z":0.0,"w":1.0,**robot.get("orientation",{})}
    return {"x":float(pos.get("x",0)),"y":float(pos.get("y",0)),
            "yaw":atan2(2*(q["w"]*q["z"]+q["x"]*q["y"]),1-2*(q["y"]**2+q["z"]**2)),
            "t_sim":int(stamp.get("sec",0))+int(stamp.get("nsec",0))/1e9}


def run(case, _limit):
    admission=experiment.ready()
    rid=admission["run_id"]
    capture_contacts(rid)
    route=live.load(ROUTE)
    a1=next(r for r in route["stations"] if r["target"]=="A1")
    blocked=case=="B_occupied"
    obstacles=[a1["map"]] if blocked else CORRIDOR
    ticket={"run_id":rid,"mission_id":rid+"-fixtures","target_observation_poses":[a1]}
    tasks=("巡检 A1-L1-C2，完成后返回 HOME。",["A1-L1-C2"]) if blocked else (
        "先 A2 再 B1，巡检 A2-L1-C2、B1-L2-C2，完成后返回 HOME。",["A2-L1-C2","B1-L2-C2"])
    names=[]
    try:
        for number,point in enumerate(obstacles):
            name=f"w211r3_compare_{number}"
            experiment.obstacle(case,ticket,name,point)
            names.append((name,point))
        sleep(4.5)
        fixed={"instruction":tasks[0],"parser":"RULES","options":{"viewpoint_strategy":"fixed"}}
        if blocked:
            pose=live.last_pose(rid)
            gt=fixed_start_snapshot(rid)
            rc,reply=live.request("plan",fixed)
            live.capture(case,"fixed_initial_response",http_status=rc,detail=reply,pose=pose,obstacles=obstacles)
            if rc==409 and "代价地图拒绝" in reply.get("error",""):
                live.capture(case,"comparison_rejected",experiment_id=rid+"-fixed-B-rejected",
                             trial={"run_id":rid,"scenario_id":case,"planner_type":"fixed","target_bins":tasks[1],
                                    "viewpoint_candidates":1,"selected_viewpoints":[],"observation_success":False,
                                    "map_id":None,"blocked_point":obstacles[0],"preflight_error":reply["error"],"ground_start":gt})
            else:
                raise RuntimeError(f"Fixed endpoint blocked experiment returned {rc}: {reply.get('error')}")
        strategy="fixed" if case=="C_fixed" else "dynamic"
        body={**fixed,"options":{"viewpoint_strategy":strategy,"auto_recovery":strategy=="dynamic"}}
        item=experiment.admission(case,body)
        if item["selected_targets"]!=tasks[1]:
            raise RuntimeError("Unexpected target assignment")
        live.capture(case,"paired_trial",mission_id=item["mission_id"],run_id=rid,strategy=strategy,
                     obstacles=obstacles,localization_before=live.last_pose(rid),map_id=item["map_version"])
        return live.follow(case,item)
    finally:
        for name,point in reversed(names):
            experiment.obstacle(case,ticket,name,point,do_remove=True)
