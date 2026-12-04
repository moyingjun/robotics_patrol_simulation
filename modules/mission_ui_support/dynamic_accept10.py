"""Add an isolated Gazebo obstacle ahead of the second stop, then revise the task."""
import json
from pathlib import Path
import subprocess
from time import monotonic, sleep

from accept10 import HERE, confirm, follow, journal
from obstacle_probe10 import active_paths, mission

LOG = HERE / "raw/automated-obstacle-revision.jsonl"
FIXTURE = "w26710_active_obstacle"


def obtain(text, **extra):
    code, plan = mission("plan", {"instruction": text, "parser": "RULES", **extra})
    journal(LOG, "live_plan", http_status=code, data=plan)
    return code, plan


def main():
    case = "巡检 A 区所有第一层货位，先 A1 再 A2，完成后返回 HOME。"
    code, plan = obtain(case)
    if code != 200:
        raise RuntimeError(plan)
    run_id = plan["run_id"]
    run, _ = active_paths(run_id)
    mid, _ = confirm(plan, LOG)
    meta = json.loads((run / "run_meta.json").read_text())
    pid = str(meta["pid"])
    assert meta["run_id"] == run_id and meta["profile"] == "formal"
    assert Path(f"/proc/{pid}/ns/net").readlink() != Path("/proc/self/ns/net").readlink()
    cmd = ["nsenter", "--target", pid, "--user", "--mount", "--net", "--preserve-credentials",
           "env", f"GZ_PARTITION=w26710_{run_id}", "GZ_IP=127.0.0.1", "bash", "-c",
           'source /opt/ros/jazzy/setup.bash; exec gz "$@"', "gz"]

    def gz(which, kind, body):
        p = subprocess.run([*cmd, "service", "-s", f"/world/default/{which}", "--timeout", "3000",
                            "--reqtype", kind, "--reptype", "gz.msgs.Boolean", "--req", body],
                           capture_output=True, text=True, timeout=8)
        journal(LOG, "gazebo_" + which, response=p.stdout.strip(), returncode=p.returncode)
        if p.returncode != 0 or "data: true" not in p.stdout:
            raise RuntimeError(f"Gazebo {which} rejected the test fixture.")

    optional = next(row for row in plan["target_observation_poses"] if row["name"] == "obs_A2")
    wx, wy = optional["world"]
    sdf = f"""<sdf version='1.8'><model name='{FIXTURE}'><static>true</static>
    <pose>{wx} {wy} 0.4 0 0 0</pose><link name='body'>
    <collision name='box'><geometry><box><size>0.92 0.92 0.8</size></box></geometry></collision>
    <visual name='box'><geometry><box><size>0.92 0.92 0.8</size></box></geometry></visual>
    </link></model></sdf>"""
    inserted = False
    try:
        started = monotonic()
        while monotonic() - started < 115:
            status, state = mission("state?id=" + mid)
            if status != 200 or state["status"] != "EXECUTING":
                break
            progress = state.get("progress") or {}
            seen = progress.get("stations", {}).get("obs_A1", {}).get("state")
            if seen == "OBSERVING" or "obs_A1" in (progress.get("completed") or []):
                journal(LOG, "fixture_after_first_arrival", state=seen, location_world=[wx, wy])
                gz("create", "gz.msgs.EntityFactory", "sdf: " + json.dumps(sdf))
                inserted = True
                break
            sleep(.21)
        old, outcome = follow(mid, run_id, LOG)
        if not inserted or outcome["status"] != "REPLAN_REQUIRED" or not outcome["completed_targets"]:
            raise RuntimeError("Blocked-target and checkpoint acceptance unavailable.")
        journal(LOG, "checkpoint", prior=old, completed=outcome["completed_targets"])
        impossible, _ = obtain(case, parent_mission_id=old)
        journal(LOG, "old_remaining_route_while_obstructed", http_status=impossible)
    finally:
        if inserted:
            gz("remove", "gz.msgs.Entity", f'name: "{FIXTURE}" type: MODEL')
    sleep(2.5)
    replacement = "巡检 A1 货架和 B1 货架所有第一层货位，完成后返回 HOME。"
    code, proposal = obtain(replacement, parent_mission_id=old)
    if code != 200:
        raise RuntimeError(proposal)
    assert not set(proposal["selected_targets"]) & set(outcome["completed_targets"])
    assert {"A1-L1-C1", "A1-L1-C2"} <= set(proposal["completed_targets"])
    assert {"A2-L1-C1", "A2-L1-C2"} <= set(proposal["removed_targets"])
    assert set(proposal["selected_targets"]) == {"B1-L1-C1", "B1-L1-C2"}
    assert proposal["plan_hash"] != plan["plan_hash"]
    new, _ = confirm(proposal, LOG)
    _, outcome = follow(new, run_id, LOG)
    journal(LOG, "revision_acceptance", status=outcome["status"])


if __name__ == "__main__":
    main()
