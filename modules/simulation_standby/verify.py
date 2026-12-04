"""Independently verify two final-code runs and the protected 8861 baseline."""
from collections import Counter
import json
import math
from pathlib import Path
import sys

from common import ART, HERE, TELEOP_HASH, file_hash, read_json


def lines(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def require(condition, name):
    if not condition:
        raise ValueError(name)


def verify_run(run):
    outcome, cleanup, meta, loaded = (read_json(run / name) for name in (
        "result.json", "cleanup.json", "run_meta.json", "teleop-loaded.json"))
    require(outcome["status"] == "PASS", str(outcome))
    require(cleanup["lock_released"] and not cleanup["remaining_token_pids"], "lock or token still owned")
    require(loaded["run_id"] == run.name and loaded["sha256"] == TELEOP_HASH
            and loaded["path"].endswith("/simulation_standby/vendor/teleop.py"), "loaded teleop identity")
    log, data = (lines(run / name) for name in ("timeline.jsonl", "telemetry.jsonl"))
    require(all(rows[0]["event"] == expected for rows, expected in (
        (log, "process_start"), (data, "observer_started"))), "process start evidence missing")
    first_gz = next(row for row in log if row["event"] == "child_start" and row["name"] == "gazebo")
    require(log[0]["monotonic"] < data[0]["monotonic"] < first_gz["monotonic"], "observer started after Gazebo")
    it = Counter(row["event"] for row in log)
    require(not any(row["event"] == "violation" for row in data), "passive observer reported a violation")
    actions = [row for row in data if row["event"] == "action_status"]
    require(all(not row["goals"] for row in actions), "Action UUID observed")
    require(not list((run / "control/submissions").glob("*.json")), "navigation submission journal exists")
    require(not any(row["event"] == "child_start" and ("patrol" in row["name"] or "manager" in row["name"])
                    for row in log), "patrol manager started")
    proofs = [row for row in data if row["event"] == "proof"]
    require(all(row["arbiter"].get("owner") is None and not row["arbiter"].get("lease_handle_present")
                and not row["arbiter"].get("armed_action") for row in proofs), "motion lease or armed Action found")
    snapshots = lines(run / "logs/snapshot-readings.jsonl")
    require(all(row.get("owner") is None and row.get("lease_id") is None
                and row["event"] not in {"nav_arm", "teleop_claim"} for row in snapshots),
            "arbiter logged an owner or lease")
    velocities = [row for row in data if row["event"] == "velocity"]
    maximum_velocity = max(abs(v) for row in velocities for v in row["linear"]+row["angular"])
    require(maximum_velocity <= 1e-6, "observed nonzero velocity")
    window = outcome["window"]
    require(window["duration_s"] >= 60.0, "continuous window shorter than 60 seconds")
    active = [row for row in proofs if window["start"] <= row["monotonic"] <= window["end"]]
    require(len(active) >= 2 and all(row["ready"] and not row["reasons"] and row["run_id"] == run.name
            and row["observer_pid"] == meta["observer_pid"] and row["boot_id"] == meta["boot_id"]
            and row["pose"] and row["map"]["size"] == [162, 122]
            and all(row["checks"].values()) for row in active), "invalid proof inside the continuous window")
    edge_times = [window["start"], *(row["monotonic"] for row in active), window["end"]]
    proof_gap = max(b-a for a, b in zip(edge_times, edge_times[1:]))
    require(proof_gap < 0.5, "provenance gap exceeded the 0.5 s freshness gate")
    for signal in ("camera", "clock", "odom", "pose", "scan"):
        times = [row["stamps_ns"][signal] for row in active]
        require(times[-1] > times[0] and all(a <= b for a, b in zip(times, times[1:])),
                f"{signal} did not advance monotonically")
    inside = lambda row: window["start"] <= row["monotonic"] <= window["end"]
    final = [row for row in velocities if row["topic"] == "/cmd_vel" and inside(row)]
    odom = [row for row in data if row["event"] == "odom" and inside(row)]
    gt = sorted((row for row in data if row["event"] == "gazebo_gt" and inside(row)),
                key=lambda row: row["monotonic"])
    require(len(final)>50 and len(odom)>50 and len(gt)>20, "insufficient zero-speed or independent GT samples")
    for samples, limit in ((final, 0.75), (odom, 0.75), (gt, 2.5)):
        stamps = [window["start"], *(row["monotonic"] for row in samples), window["end"]]
        require(max(b-a for a, b in zip(stamps, stamps[1:])) <= limit, "physical telemetry gap exceeded")
    gt_displacement = max(math.hypot(row["x"]-gt[0]["x"], row["y"]-gt[0]["y"]) for row in gt)
    gt_yaw = max(abs(math.remainder(row["yaw_rad"]-gt[0]["yaw_rad"], math.tau)) for row in gt)
    require(gt_displacement < 0.01 and gt_yaw < 0.04
            and max(row["linear_mps"] for row in odom) < 0.01
            and max(row["angular_rad_s"] for row in odom) < 0.02, "physical motion exceeded R3 limits")
    receipt = read_json(run / "control/cancel_result.json")
    require(receipt["ok"] and receipt["phase"] == "STOPPED_SETTLED" and receipt["joint_window_s"] >= 2
            and not (receipt["active_before"] or receipt["action_results"] or receipt["remaining_active"])
            and len(receipt["cancels"]) == 3
            and all(c["uuid"] is None and c["return_code"] == 0 and not c["goals_canceling"]
                    for c in receipt["cancels"]), "physical R3 STOP failed or had a goal")
    require(next(row["monotonic"] for row in log if row["event"] == "stop_result")
            < next(row["monotonic"] for row in log if row["event"] == "teardown_start"), "teardown preceded proof")
    if outcome["profile"] == "faults":
        require({row["reason"] for row in log if row["event"] == "live_guard_revoked"} == {"camera_stale", "topology"}
                and it["live_guard_recovered"] == 2 and it["stop_repeated"] == 1
                and any(row.get("receipt_unchanged") for row in log), "fault or STOP repeat evidence missing")
    else:
        require(it["prior_live_proof_rejected"] == 1 and it["stop_repeated"] == 0, "restart replay test missing")
    return {"run_id": run.name, "profile": outcome["profile"], "continuous_wall_s": window["duration_s"],
            "sim_clock_advance_s": (window["last_clock_ns"]-window["first_clock_ns"])/1e9,
            "telemetry_deltas": window["deltas"], "final_cmd_samples": len(final), "odom_samples": len(odom),
            "gazebo_gt_samples": len(gt), "gt_max_displacement_m": gt_displacement, "gt_max_yaw_rad": gt_yaw,
            "max_observed_command_component": maximum_velocity, "max_proof_gap_s": proof_gap,
            "stop_joint_window_s": receipt["joint_window_s"], "stop_cmd_samples": receipt["cmd_samples"],
            "stop_odom_samples": receipt["quiet"]["odom_samples"], "stop_gt_samples": receipt["quiet"]["gt_samples"],
            "cancel_ack_no_active_goal": len(receipt["cancels"]), "stop_phase": receipt["phase"],
            "lock_released": cleanup["lock_released"], "remaining_token_pids": cleanup["remaining_token_pids"]}


def baseline():
    directory = ART / "workbench_runtime"
    records = [(digest, directory / name) for digest, name in (line.split(maxsplit=1)
               for line in (directory / "BASELINE_SHA256.txt").read_text(encoding="utf-8-sig").splitlines()
               if line.strip())]
    require(len(records) == 51, "unexpected baseline manifest size")
    for expected, path in records:
        require(file_hash(path) == expected, str(path))
    return len(records)


if __name__ == "__main__":
    paths = [HERE / "runs" / name for name in sys.argv[1:]]
    require(len(paths) == 2 and paths[0] != paths[1], "use the faults run and a different restart run")
    results = [verify_run(path) for path in paths]
    require([r["profile"] for r in results] == ["faults", "normal"], "wrong profile order")
    print(json.dumps({"status": "PASS", "baseline_matches": baseline(), "runs": results},
                     ensure_ascii=False, indent=2))
