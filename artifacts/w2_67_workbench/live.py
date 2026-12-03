"""Exercise the isolated candidate through its regular mission and STOP endpoints."""
import argparse
import json
from math import cos, dist, sin
from pathlib import Path
import subprocess
from time import monotonic, sleep
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

HERE = Path(__file__).resolve().parent
URL = "http://127.0.0.1:8856"
BINDING = ("mission_id", "run_id", "plan_hash", "map_version", "inventory_version", "confirmation_id")
FINAL = {"COMPLETED", "FAILED", "STOPPED", "REPLAN_REQUIRED"}


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def capture(case, event, **fields):
    row = {"event": event, "monotonic": monotonic(), **fields}
    with (HERE / "raw" / f"live-{case}.jsonl").open("a", encoding="utf-8") as out:
        out.write(json.dumps(row, ensure_ascii=False) + "\n")
    print(json.dumps({k: v for k, v in row.items() if k not in {"plan", "detail", "result"}},
                     ensure_ascii=False), flush=True)


def request(endpoint, body=None):
    uri = URL + "/api/mission/" + endpoint
    payload = None if body is None else json.dumps(body).encode()
    req = Request(uri, payload, {"Origin": URL, "Content-Type": "application/json"})
    try:
        with urlopen(req, timeout=140) as response:
            return response.status, json.load(response)
    except HTTPError as error:
        try:
            return error.code, json.loads(error.read())
        except (ValueError, UnicodeError):
            return error.code, {"error": str(error.reason)}
    except (URLError, TimeoutError) as error:
        return 503, {"error": str(error)}


def paths(rid):
    wire = load(HERE / "raw" / rid / "runtime-paths.json")
    return Path(wire["control"]), Path(wire["data"])


def namespace(rid):
    control, _ = paths(rid)
    pid = load(control / "run_meta.json")["pid"]
    if Path(f"/proc/{pid}/ns/net").readlink() == Path("/proc/self/ns/net").readlink():
        raise RuntimeError("test fixture must be in the private simulation")
    return ["nsenter", "--target", str(pid), "--user", "--mount", "--net", "--preserve-credentials",
            "env", "ROS_DOMAIN_ID=91", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
            "RMW_IMPLEMENTATION=rmw_fastrtps_cpp", "GZ_IP=127.0.0.1", f"GZ_PARTITION=w26711r3_{rid}",
            "bash", "-c", 'source /opt/ros/jazzy/setup.bash; exec "$@"', "entry"]


def last_pose(rid):
    _, data = paths(rid)
    with (data / "amcl_path.jsonl").open("rb") as source:
        source.seek(0, 2)
        source.seek(max(0, source.tell() - 8192))
        last = source.read().splitlines()
    return json.loads(last[-2])["map"]


def plan(case, instruction):
    start = monotonic()
    while monotonic() - start < 170:
        code, state = request("state")
        if code == 200 and state.get("can_plan") and state["motion"].get("restful"):
            break
        sleep(1)
    else:
        raise RuntimeError("mission API failed to reach rest")
    for attempt in range(5):
        code, item = request("plan", {"instruction": instruction, "parser": "RULES"})
        capture(case, "plan", http_status=code, mission_id=item.get("mission_id"), plan=item)
        if code == 200:
            return item
        if code != 409:
            break
        sleep(1)
    raise RuntimeError(item)


def confirm(case, preview):
    for _ in range(3):
        wire = {"confirmed": True, **{k: preview[k] for k in BINDING}}
        code, reply = request("confirm", wire)
        capture(case, "confirm", http_status=code, mission_id=preview["mission_id"], detail=reply)
        if code == 202:
            return reply
        if code == 409:
            preview = plan(case, preview["instruction"])
        else:
            break
    raise RuntimeError(reply)


def gz(rid, op, body):
    typ = "gz.msgs.EntityFactory" if op == "create" else "gz.msgs.Entity"
    cmd = ["gz", "service", "-s", f"/world/default/{op}",
           "--reqtype", typ, "--reptype", "gz.msgs.Boolean", "--timeout", "3500", "--req", body]
    result = subprocess.run([*namespace(rid), *cmd], capture_output=True, text=True, timeout=11)
    if result.returncode or "data: true" not in result.stdout:
        raise RuntimeError(f"Gazebo {op} failed: {result.stdout} {result.stderr}")
    return result.stdout.strip()


def fixture(case, rid, name, view, *, remove=False, height=.80):
    world = view["world"]
    yaw = view["yaw"]
    if remove:
        reply = gz(rid, "remove", f'name: "{name}" type: MODEL')
    else:
        if case == "obstacle":
            x, y, z = *world, height / 2
            size = f".34 .34 {height}"
            collision = f'<collision name="physics"><geometry><box><size>{size}</size></box></geometry></collision>'
        else:
            # The screen is visual-only and lies between the first stationary camera and the bay.
            x, y, z = world[0] + .53 * cos(yaw), world[1] + .53 * sin(yaw), .79
            size, collision = ".035 .30 1.15", ""
        sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>'
               f'<link name="fixture">{collision}<visual name="face"><geometry><box><size>{size}</size></box>'
               '</geometry><material><ambient>.07 .07 .07 1</ambient><diffuse>.07 .07 .07 1</diffuse>'
               '</material></visual></link></model></sdf>')
        reply = gz(rid, "create", "sdf: " + json.dumps(sdf))
    capture(case, "fixture_removed" if remove else "fixture_created", name=name, reply=reply,
            target=view["name"], obstacle_height_m=height if case == "obstacle" and not remove else None)


def follow(case, item, hook=None):
    mid, rid = item["mission_id"], item["run_id"]
    folder = HERE / "missions" / mid
    start, previous = monotonic(), None
    while monotonic() - start < 460:
        if (folder / "outcome.json").is_file():
            result = load(folder / "outcome.json")
            capture(case, "terminal", mission_id=mid, status=result["status"],
                    targets=result["completed_targets"], result=result)
            return result
        code, state = request("state?id=" + mid)
        if code == 200:
            progress = state.get("progress") or {}
            status = state["status"], progress.get("phase"), state["motion"].get("mode")
            if status != previous:
                capture(case, "progress", status=status, mission_id=mid)
                previous = status
            if hook and state["status"] == "EXECUTING":
                hook(rid, mid, folder, state, progress)
        sleep(.12)
    raise RuntimeError(f"{mid} timed out without an outcome")


def shutdown():
    rid = (HERE / "raw/live.run").read_text().strip()
    control, _ = paths(rid)
    command = ("from pathlib import Path; import sys; sys.path.insert(0, sys.argv[2]); import runtime12; "
               "from mission import stop_formal; stop_formal(Path(sys.argv[1]))")
    result = subprocess.run([*namespace(rid), "python3", "-B", "-c", command, str(control), str(HERE)],
                            cwd=HERE, capture_output=True, text=True, timeout=50)
    (HERE / "raw" / rid / "idle-stop.json").write_text(result.stdout, encoding="utf-8")
    capture("shutdown", "idle_stop", run_id=rid, exit_code=result.returncode, detail=result.stderr)
    if result.returncode:
        raise RuntimeError(result.stderr)


def run(case, obstacle_height=.80, recover_vision_fixture=False):
    tasks = {
        "single": "巡检 A1 货架第一层所有货位，完成后返回 HOME。",
        "five": "随机巡检 5 个货位，种子 418，完成后返回 HOME。",
        "obstacle": "巡检 A1-L1-C1，完成后返回 HOME。",
        "vision": "巡检 B2-L1-C1，完成后返回 HOME。",
        "stop": "巡检 B1 货架第一层所有货位，完成后返回 HOME。",
    }
    item = plan(case, tasks[case])
    item = confirm(case, item)
    rid = item["run_id"]
    primary = item["target_observation_poses"][0]
    fixture_name = f"w211_{case}_{item['mission_id'][:8]}"
    attached = False
    requested = False
    if case in {"obstacle", "vision"}:
        fixture(case, rid, fixture_name, primary, height=obstacle_height)
        attached = True

    def hook(active_run, mid, folder, state, progress):
        nonlocal attached, requested
        if case == "vision" and recover_vision_fixture and attached:
            events = folder / "results/viewpoint-events.jsonl"
            if events.is_file():
                for line in events.read_text(encoding="utf-8").splitlines():
                    row = json.loads(line)
                    if row["event"] == "visual_evaluation" and row["attempt"] == 1:
                        fixture(case, rid, fixture_name, primary, remove=True)
                        attached = False
                        break
        if case == "stop" and not requested and state["motion"].get("mode") == "AI_MISSION":
            pose = last_pose(rid)
            dx = dist([pose["x"], pose["y"]], [item["start_pose"]["x"], item["start_pose"]["y"]])
            if dx >= .27 and any(row.get("state") == "NAVIGATING"
                                 for row in (progress.get("stations") or {}).values()):
                status, reply = request("stop", {"mission_id": mid, "run_id": rid})
                capture(case, "stop_while_moving", http_status=status, displacement_m=dx, mission_id=mid, run_id=rid, detail=reply)
                requested = status == 202

    try:
        return follow(case, item, hook)
    finally:
        if attached:
            fixture(case, rid, fixture_name, primary, remove=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=("single", "five", "obstacle", "vision", "stop", "shutdown"))
    parser.add_argument("--obstacle-height", type=float, default=.80)
    parser.add_argument("--recover-vision-fixture", action="store_true")
    args = parser.parse_args()
    if not .33 <= args.obstacle_height <= 1.20:
        parser.error("obstacle height must be between .33 and 1.20 meters")
    if args.case == "shutdown":
        shutdown()
    else:
        run(args.case, args.obstacle_height, args.recover_vision_fixture)
