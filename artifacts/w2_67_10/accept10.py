"""Formal Gazebo acceptance using the same explicit confirmation UI contract."""
from pathlib import Path
import argparse
import json
from math import dist
from time import monotonic, sleep

from obstacle_probe10 import active_paths, mission

HERE = Path(__file__).resolve().parent
BINDING = ("mission_id", "run_id", "plan_hash", "map_version", "inventory_version", "confirmation_id")
FINAL = {"COMPLETED", "FAILED", "REPLAN_REQUIRED", "STOPPED"}


def journal(path, stage, **extra):
    row = {"monotonic": monotonic(), "actor": "codex_automated_acceptance", "stage": stage, **extra}
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
    print(json.dumps({k: v for k, v in row.items() if k != "data"}, ensure_ascii=False), flush=True)


def confirm(preview, log):
    # Send the complete and exact confirmed plan through the documented API.
    payload = {k: preview[k] for k in BINDING}
    payload["confirmed"] = True
    for attempt in range(1, 4):
        code, state = mission("confirm", payload)
        journal(log, "automated_confirmation", http_status=code, data=state, binding=payload, attempt=attempt)
        if code != 409 or state.get("error") not in {"Nav2 规划 Action 不可用。", "Nav2 路径计算超时。"}:
            break
        sleep(1.2)
    if code != 202:
        raise RuntimeError("Explicit test confirmation rejected: " + repr(state))
    return preview["mission_id"], preview["run_id"]


def run(instruction, log, options=None, parent=None, defer=None, action=None, parser="RULES"):
    payload = {"instruction": instruction, "parser": parser}
    if options is not None:
        payload["options"] = options
    if parent:
        payload["parent_mission_id"] = parent
    if defer:
        payload["defer"] = defer
    code, preview = mission("plan", payload)
    journal(log, "live_plan", http_status=code, data=preview)
    if code != 200:
        raise RuntimeError("Live plan not available: " + repr(preview))
    mid, rid = confirm(preview, log)
    return follow(mid, rid, log, action)


def follow(mid, rid, log, action=None):
    record = HERE / "missions" / mid
    signature = None
    requested = False
    begin = monotonic()
    control, data = active_paths(rid)
    trace = control / "logs/motion_arbiter.log"
    receipt = json.loads((record / "confirmed.json").read_text())
    while monotonic() - begin < 350:
        if (record / "outcome.json").is_file():
            result = json.loads((record / "outcome.json").read_text())
            journal(log, "terminal", status=result["status"], data=result, mission_id=mid)
            return mid, result
        code, s = mission("state?id=" + mid)
        if code != 200:
            raise RuntimeError("Task state unavailable: " + repr(s))
        manager = s.get("progress") or {}
        motors = s.get("motion") or {}
        flags = (s["status"], manager.get("phase"), manager.get("completed"), motors.get("owner"))
        if flags != signature:
            journal(log, "mission_progress", mission_id=mid, status=s["status"], phase=flags[1],
                    completed_stations=flags[2], motor_owner=flags[3], motor_mode=motors.get("mode"), resting=motors.get("restful"))
            signature = flags
        if action and not requested:
            active = None
            if action == "stop" and motors.get("mode") == "AI_MISSION" and trace.is_file():
                for line in reversed(trace.read_text(errors="replace").splitlines()[-120:]):
                    try:
                        row = json.loads(line)
                    except ValueError:
                        continue
                    if row.get("monotonic", 0) > receipt["monotonic"] and row.get("moving") and row.get("owner") == "NAV2":
                        pose = data / "amcl_path.jsonl"
                        with pose.open("rb") as samples:
                            samples.seek(0, 2)
                            samples.seek(max(0, samples.tell() - 4096))
                            lines = samples.read().splitlines()
                        try:
                            latest = json.loads(lines[-2])["map"]
                        except (IndexError, ValueError, KeyError):
                            break
                        delta = dist((latest["x"], latest["y"]), (s["start_pose"]["x"], s["start_pose"]["y"]))
                        if delta >= .10 or abs(row["wz"]) > .12 and monotonic() - row["monotonic"] > .8:
                            active = {"output": row, "amcl_pose": latest, "distance_from_start_m": delta}
                        break
            if (action == "revise" and manager.get("completed")) or active:
                code, answer = mission(action, {"mission_id": mid, "run_id": rid})
                journal(log, action, http_status=code, active_motion=active, data=answer, mission_id=mid)
                if code != 202:
                    raise RuntimeError("Task control failed: " + repr(answer))
                requested = True
        sleep(.17)
    raise RuntimeError("Task acceptance exceeded 350 seconds")


if __name__ == "__main__":
    args = argparse.ArgumentParser()
    args.add_argument("instruction")
    args.add_argument("label")
    args.add_argument("--action", choices=["revise", "stop"])
    args.add_argument("--parent")
    args.add_argument("--defer", nargs="+")
    args.add_argument("--parser", choices=["RULES","MODEL"], default="RULES")
    args = args.parse_args()
    run(args.instruction.removeprefix("在 "), HERE / "raw" / f"automated-{args.label}.jsonl", parent=args.parent,
        action=args.action, defer=args.defer, parser=args.parser)
