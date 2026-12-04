"""Run R2 fault scenarios and paired trials through the standard confirmation API."""
import argparse
from contextlib import contextmanager
import json
from math import dist
from pathlib import Path
from random import Random
import subprocess
from time import monotonic, sleep

import live

HERE = live.HERE
SLOTS = [f"{rack}-L{level}-C{col}" for rack in ("A1", "A2", "B1", "B2")
         for level in (1, 2) for col in (1, 2)]
SEEDS = (418, 503, 619, 731, 853, 907, 1009, 1123, 1201, 1327)


def ready():
    deadline = monotonic() + 170
    while monotonic() < deadline:
        code, state = live.request("state")
        if code == 200 and state.get("can_plan") and state["motion"].get("restful") and not state["motion"].get("owner"):
            return state
        sleep(.8)
    raise RuntimeError("resting candidate unavailable")


def admission(case, body, verify_guard=False):
    ready()
    for attempt in range(6):
        start = monotonic()
        code, preview = live.request("plan", body)
        live.capture(case, "plan", http_status=code, elapsed_s=monotonic()-start, attempt=attempt,
                     mission_id=preview.get("mission_id"), plan=preview, body=body)
        if code != 200:
            if code != 409:
                break
            sleep(.9)
            continue
        replace = {k: preview[k] for k in live.BINDING}
        if verify_guard:
            denied, data = live.request("confirm", {**replace, "plan_hash": "0"*64, "confirmed": True})
            live.capture(case, "mismatched_confirmation", status=denied, mission_id=preview["mission_id"], detail=data)
            if denied != 409:
                raise RuntimeError("exact hash gate did not reject invalid submission")
        code, accepted = live.request("confirm", {**replace, "confirmed": True})
        live.capture(case, "confirm", http_status=code, mission_id=preview["mission_id"], detail=accepted)
        if code == 202:
            if verify_guard:
                duplicate, _ = live.request("confirm", {**replace, "confirmed": True})
                live.capture(case, "duplicate_confirmation", status=duplicate, mission_id=preview["mission_id"])
                if duplicate != 409:
                    raise RuntimeError("duplicate confirmation was accepted")
            return accepted
        if code != 409:
            break
        sleep(.65)
    raise RuntimeError({"admission": code, "body": body})


def obstacle(case, item, name, point, do_remove=False, transient=False, observed_uuid=None):
    rid = item["run_id"]
    if do_remove:
        reply = live.gz(rid, "remove", f'name: "{name}" type: MODEL')
        live.capture(case, "fixture_removed", mission_id=item["mission_id"], name=name, reply=reply)
        return
    offset_x = item["target_observation_poses"][0]["map"][0]-item["target_observation_poses"][0]["world"][0]
    offset_y = item["target_observation_poses"][0]["map"][1]-item["target_observation_poses"][0]["world"][1]
    x, y = point[0]-offset_x, point[1]-offset_y
    size = ".34 .34 .80"
    box = f"<geometry><box><size>{size}</size></box></geometry>"
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} .4 0 0 0</pose>'
           f'<link name="fixture"><collision name="collision">{box}</collision>'
           f'<visual name="visual">{box}</visual></link></model></sdf>')
    create = "sdf: " + json.dumps(sdf)
    if observed_uuid:
        watch = HERE/"missions"/item["mission_id"]/"adaptive.jsonl"
        source = ("import json,subprocess,sys,time; from pathlib import Path\n"
                  "create,remove,filename,expected=sys.argv[1:]; file=Path(filename)\n"
                  "def command(op,typ,request):\n"
                  " entry=subprocess.run(['gz','service','-s','/world/default/'+op,'--reqtype',typ,'--reptype','gz.msgs.Boolean','--timeout','2100','--req',request],capture_output=True,text=True,timeout=4)\n"
                  " if entry.returncode or 'data: true' not in entry.stdout: raise RuntimeError(entry.stdout+entry.stderr)\n"
                  "command('create','gz.msgs.EntityFactory',create); initial=time.monotonic(); seen=False\n"
                  "try:\n"
                  " while time.monotonic()-initial < 2.1:\n"
                  "  lines=file.read_bytes().split(b'\\n')[:-1] if file.is_file() else []\n"
                  "  if any(row.get('event')=='goal_occupied_costmap' and row.get('uuid')==expected for row in map(json.loads,lines)): seen=True; break\n"
                  "  time.sleep(.045)\n"
                  "finally: command('remove','gz.msgs.Entity',remove)\n"
                  "print(json.dumps({'duration_from_create_ack_to_remove_ack_s':time.monotonic()-initial,'first_occupied_seen':seen}))")
        result = subprocess.run([*live.namespace(rid),"python3","-B","-c",source,create,
                                 f'name: "{name}" type: MODEL',str(watch),observed_uuid],capture_output=True,text=True,timeout=13)
        if result.returncode:
            raise RuntimeError(result.stderr)
        live.capture("transient","fixture_transient",mission_id=item["mission_id"],name=name,point=point,
                     result=json.loads(result.stdout))
    elif transient:
        shell = ('set -e; gz service -s /world/default/create --reqtype gz.msgs.EntityFactory '
                 '--reptype gz.msgs.Boolean --timeout 2100 --req "$1"; sleep .36; '
                 'gz service -s /world/default/remove --reqtype gz.msgs.Entity '
                 '--reptype gz.msgs.Boolean --timeout 2100 --req "$2"')
        timed = monotonic()
        result = subprocess.run([*live.namespace(rid), "bash", "-c", shell, "fixture", create,
                                 f'name: "{name}" type: MODEL'], capture_output=True, text=True, timeout=9)
        live.capture(case, "fixture_transient", mission_id=item["mission_id"], name=name, point=point,
                     hold_command_seconds=.36, wall_round_trip_s=monotonic()-timed, result=result.stdout)
        if result.returncode or result.stdout.count("data: true") != 2:
            raise RuntimeError("transient fixture could not be confirmed")
    else:
        reply = live.gz(rid, "create", create)
        live.capture(case, "fixture_created", mission_id=item["mission_id"], name=name, point=point, reply=reply)


def execute_scenario(case, observed_transient=False):
    later = case == "invalidation_after_progress"
    instruction = ("先 B2 再 A2，巡检 B2-L1-C1、A2-L1-C2，完成后返回 HOME。" if later
                   else "先 A2 再 B1，巡检 A2-L1-C2、B1-L2-C2，完成后返回 HOME。")
    body = {"instruction": instruction,
            "parser": "RULES", "options": {"auto_recovery": True}}
    item = admission(case, body, verify_guard=case in ("invalidation", "invalidation_final"))
    primary = item["target_observation_poses"][int(later)]["map"]
    initial = (item["target_observation_poses"][0]["map"] if later else
               (item["start_pose"]["x"], item["start_pose"]["y"]))
    path = item["route"]["legs"][int(later)]["points"]
    name = f"w211r2_{case}_{item['mission_id'][:8]}"
    injected, present = False, False

    def hook(rid, mid, folder, state, progress):
        nonlocal injected, present
        marker = folder / "results/viewpoint-active.json"
        if injected or not marker.is_file() or state["motion"].get("mode") != "AI_MISSION":
            return
        target = live.load(marker)
        if not target.get("action_uuid") or not target["in_flight"] or target["map"] != primary:
            return
        if not any(row.get("state") == "NAVIGATING" for row in (progress.get("stations") or {}).values()):
            return
        current = live.last_pose(rid)
        xy = (current["x"], current["y"])
        travel, goal_gap = dist(xy, initial), dist(xy, primary)
        threshold = 1.0 if case == "transient" else .25
        if travel < threshold or goal_gap < .85 or observed_transient and not 1.55 <= goal_gap <= 2.25:
            return
        point = primary
        if case == "detour":
            suitable = [p for p in path if dist(p, xy) >= 1.10 and dist(p, primary) >= 1.05]
            if not suitable:
                return
            point = min(suitable, key=lambda p: abs(dist(p, xy) - 1.38))
        live.capture(case, "moving_before_fixture", mission_id=mid, run_id=rid, old_uuid=target["action_uuid"],
                     dispatch=target["dispatch"], goal=primary, amcl=current, distance_m=travel,
                     goal_gap_m=goal_gap, phase=progress["phase"], completed_before=progress.get("completed", []))
        obstacle(case, item, name, point, transient=case == "transient",
                 observed_uuid=target["action_uuid"] if observed_transient else None)
        injected = True
        present = case != "transient"

    try:
        result = live.follow(case, item, hook)
        live.capture(case, "scenario_finished", injected=injected, remained_to_terminal=present,
                     mission_id=item["mission_id"], terminal=result["status"])
        return result
    finally:
        if present:
            obstacle(case, item, name, primary, do_remove=True)


def bench(start_index, limit, replication=1):
    for i in range(start_index, min(len(SEEDS), start_index+limit)):
        seed = SEEDS[i]
        ordered = list(SLOTS)
        Random(seed).shuffle(ordered)
        chosen = sorted(ordered[:2 if i < 6 else 3])
        task = f"随机巡检 {len(chosen)} 个货位，种子 {seed}，完成后返回 HOME。"
        variants = ("fixed", "dynamic") if i % 2 == 0 else ("dynamic", "fixed")
        for strategy in variants:
            case = "benchmark"
            body = {"instruction": task, "parser": "RULES",
                    "options": {"random_seed": seed, "viewpoint_strategy": strategy}}
            try:
                ready_state = ready()
                item = admission(case, body)
                if item["selected_targets"] != chosen:
                    raise RuntimeError("seeded targets changed: " + str(item["selected_targets"]) + " != " + str(chosen))
                begin = monotonic()
                live.capture(case, "arm", pair=i+1, seed=seed, strategy=strategy, targets=chosen,
                             run_id=item["run_id"], mission_id=item["mission_id"],
                             start=item["start_pose"], snapshot=ready_state["motion"].get("snapshot"),
                             replication=replication)
                outcome = live.follow(case, item)
                end = ready()
                record = HERE/"missions"/item["mission_id"]/"worker-termination.json"
                lifecycle = live.load(record) if record.is_file() else None
                live.capture(case, "arm_completed", pair=i+1, seed=seed, strategy=strategy,
                             mission_id=item["mission_id"], targets=chosen, wall_s=monotonic()-begin,
                             status=outcome["status"], released=end["motion"]["owner"] is None,
                             worker_exit=lifecycle, replication=replication)
            except (OSError, ValueError, RuntimeError) as error:
                live.capture(case, "arm_failure", pair=i+1, seed=seed, strategy=strategy, error=str(error),
                             replication=replication)


def retry_incomplete_pairs():
    with (HERE/"raw/live-benchmark.jsonl").open(encoding="utf-8") as journal:
        events = [json.loads(line) for line in journal if line.endswith("\n")]
    complete = {}
    for event in events:
        if event["event"] == "arm_completed" and event["status"] == "COMPLETED":
            complete.setdefault((event["pair"], event.get("replication", 1)), set()).add(event["strategy"])
    for index in range(1, len(SEEDS)+1):
        if not any(len(modes)==2 for (pair, _), modes in complete.items() if pair==index):
            live.capture("benchmark", "pair_retry", pair=index, seed=SEEDS[index-1], replication=2)
            bench(index-1, 1, replication=2)


def obstructed_pair():
    state = ready()
    group = "pair-obstructed"
    rid = state["run_id"]
    # Read the frozen baseline directly. No knowledge of this fixture enters the runtime planner.
    route = live.load(HERE.parent/"inventory_mapping/routes/w257_patrol_slam.json")
    view = next(row for row in route["stations"] if row["target"]=="A1")
    point = view["map"]
    fixture = "w211r2_pair_fixed_A1"
    stub = {"run_id":rid,"mission_id":"obstructed-pair","target_observation_poses":[view]}
    before = live.last_pose(rid)
    obstacle(group, stub, fixture, point)
    try:
        sleep(3.5)
        fixed = {"instruction":"巡检 A1-L1-C2，完成后返回 HOME。","parser":"RULES",
                 "options":{"viewpoint_strategy":"fixed"}}
        rc, result = live.request("plan", fixed)
        live.capture(group,"fixed_blocked_admission",http_status=rc,start=before,point=point,detail=result)
        dynamic = {**fixed,"options":{"viewpoint_strategy":"dynamic"}}
        item=admission(group,dynamic)
        live.capture(group,"dynamic_arm",mission_id=item["mission_id"],start=item["start_pose"],
                     target=item["target_observation_poses"][0]["map"])
        live.follow(group,item)
    finally:
        obstacle(group,stub,fixture,point,do_remove=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=("invalidation", "invalidation_final", "invalidation_after_progress",
                                         "detour", "transient", "bench", "obstructed-pair"))
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--limit", type=int, default=len(SEEDS))
    parser.add_argument("--observed-transient", action="store_true")
    args = parser.parse_args()
    if args.case == "bench":
        bench(args.start, args.limit)
        if args.start + args.limit >= len(SEEDS):
            (HERE/"raw/benchmark.complete").write_text("benchmark attempts finished", encoding="utf-8")
    elif args.case == "obstructed-pair":
        obstructed_pair()
    else:
        execute_scenario(args.case, observed_transient=args.observed_transient)
