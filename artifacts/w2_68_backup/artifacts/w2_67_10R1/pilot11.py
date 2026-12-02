"""Rig for explicit test confirmation and real Gazebo run evidence."""
import json
from math import dist
import os
from pathlib import Path
import subprocess
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

HERE = Path(__file__).resolve().parent
URL = "http://127.0.0.1:8852"
BINDING = ("mission_id", "run_id", "plan_hash", "map_version", "inventory_version", "confirmation_id")
FINAL = {"COMPLETED", "STOPPED", "FAILED", "REPLAN_REQUIRED"}


def request(op, data=None):
    target = Request(URL+"/api/mission/"+op, None if data is None else json.dumps(data).encode(),
                     {"Origin": URL, "Content-Type": "application/json"})
    try:
        with urlopen(target, timeout=50) as response:
            return response.status,json.load(response)
    except HTTPError as err:
        try:
            return err.code,json.load(err)
        except ValueError:
            return err.code, {"error":err.reason}


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def log(file, event, **data):
    row = {"event":event,"monotonic":time.monotonic(),**data}
    with (HERE/"raw"/file).open("a",encoding="utf-8") as f:
        f.write(json.dumps(row,ensure_ascii=False)+"\n")
    print(json.dumps({k:v for k,v in row.items() if k not in {"data","plan","outcome"}},ensure_ascii=False),flush=True)


def plan(text, file, parser="RULES", parent=None, options=None):
    body={"instruction":text,"parser":parser}
    if parent:
        body["parent_mission_id"]=parent
    if options:
        body["options"]=options
    for attempt in range(1,7):
        code, response=request("plan",body)
        log(file,"plan",http_status=code,attempt=attempt,plan=response)
        if code==200 or code!=409 or not any(fragment in response.get("error","") for fragment in
             ("库存","定位","Action 不可用","计算超时")):
            break
        time.sleep(2)
    if code != 200: raise RuntimeError(response)
    return response


def accept(preview,file):
    request_body={k:preview[k] for k in BINDING}|{"confirmed":True}
    for attempt in range(1,4):
        code, response=request("confirm",request_body)
        log(file,"confirmation",actor="isolated_acceptance_operator",attempt=attempt,http_status=code,
            mission_id=preview["mission_id"],plan_hash=preview["plan_hash"],data=response)
        cause=response.get("error","")
        if code==202: return
        if not any(s in cause for s in ("Action 不可用","计算超时")): break
        time.sleep(.8)
    raise RuntimeError(response)


def state(mid=None):
    for attempt in range(6):
        code, data=request("state"+("?id="+mid if mid else ""))
        if code==200 or code not in {502,503}:
            break
        time.sleep(.12)
    if code!=200: raise RuntimeError(data)
    return data


def idle(timeout=45):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        s=state()
        if s.get("can_plan") and s["motion"].get("restful") and not s["motion"].get("owner"):
            return s
        time.sleep(.25)
    raise RuntimeError("candidate failed to return idle")


def paths(rid):
    d=read(HERE/"raw"/rid/"runtime-paths.json")
    return Path(d["control"]),Path(d["data"])


def ns(rid):
    control,_=paths(rid)
    pid=str(read(control/"run_meta.json")["pid"])
    assert os.readlink("/proc/"+pid+"/ns/net")!=os.readlink("/proc/self/ns/net")
    return ["nsenter","--target",pid,"--user","--mount","--net","--preserve-credentials","env",
            "ROS_DOMAIN_ID=86","ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST","RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
            "GZ_IP=127.0.0.1","GZ_PARTITION=w26710r1_"+rid,"bash","-c",
            'source /opt/ros/jazzy/setup.bash; exec "$@"',"exec"]


def pose(rid):
    _,d=paths(rid)
    with (d/"amcl_path.jsonl").open("rb") as f:
        f.seek(0,2)
        f.seek(max(0,f.tell()-4096))
        lines=f.read().splitlines()
    return json.loads(lines[-2])


def follow(item,file,hook=None,timeout=300):
    mid=item["mission_id"]
    folder=HERE/"missions"/mid
    until=time.monotonic()+timeout
    previous=None
    while time.monotonic()<until:
        if (folder/"outcome.json").exists():
            outcome=read(folder/"outcome.json")
            log(file,"terminal",mission_id=mid,status=outcome["status"],outcome=outcome)
            return outcome
        s=state(mid)
        progress=s.get("progress") or {}
        summary=(s["status"],progress.get("phase"),tuple(progress.get("completed") or ()),
                 s.get("motion",{}).get("mode"))
        if summary!=previous:
            log(file,"progress",mission_id=mid,phase=summary[1],completed=summary[2],mode=summary[3])
            previous=summary
        if hook and s["status"]=="EXECUTING": hook(s,progress)
        time.sleep(.16)
    raise RuntimeError(f"mission timed out: {mid}")


def shutdown(rid,file):
    control,_=paths(rid)
    env=os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"]="1"
    command='import sys; from pathlib import Path; sys.path.insert(0,sys.argv[2]); import runtime11; from mission import stop_formal; stop_formal(Path(sys.argv[1]))'
    result=subprocess.run([*ns(rid),"python3","-B","-c",command,str(control),str(HERE)],cwd=HERE,env=env,
                          check=False,text=True,capture_output=True,timeout=47)
    log(file,"idle_stop_closeout",returncode=result.returncode,stdout=result.stdout,stderr=result.stderr)
