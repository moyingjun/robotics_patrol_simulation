#!/usr/bin/env python3
"""Build the W2.66-A3 evidence report from deterministic static checks.

This tool starts no ROS/Gazebo/Nav2 process.  It executes only:

* ``--plan``-equivalent plan construction and validation;
* the real parameter-derivation tool on the read-only W2.57 source;
* fake-runner execution of the plan to prove derivation failure blocks Nav2;
* pure gate/supervisor/teardown evaluations with fake snapshots and clocks;
* the read-only production baseline verifier.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import signal
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import w266_make_derived_params as derive_tool  # noqa: E402
import w266_online_gate as gate  # noqa: E402
import w266_online_launcher as launcher  # noqa: E402
import w266_online_supervisor as supervisor  # noqa: E402

# Deterministic plan fixture only.  No process was launched with this id and it
# is never reported as a runtime ``run_id``.
PLAN_FIXTURE_RUN_ID = "w266o_20261123_150000_abcdef1234"


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def run_command(argv: list[str], cwd: Path | None = None) -> dict[str, Any]:
    started = datetime.now(timezone.utc).isoformat()
    result = subprocess.run(
        argv,
        cwd=str(cwd) if cwd else None,
        capture_output=True,
        text=True,
        check=False,
    )
    return {
        "command": " ".join(argv),
        "cwd": str(cwd) if cwd else None,
        "returncode": int(result.returncode),
        "stdout": result.stdout[-4000:],
        "stderr": result.stderr[-4000:],
        "started_utc": started,
        "ended_utc": datetime.now(timezone.utc).isoformat(),
    }


def good_snapshot() -> gate.GateSnapshot:
    return gate.GateSnapshot(
        run_id=PLAN_FIXTURE_RUN_ID,
        gz_sim_count=1,
        robot_entity_count=1,
        odom_count=8,
        scan_count=6,
        sample_seconds=3.0,
        tf_odom_base=True,
        tf_map_odom_base=True,
        slam_lifecycle="active",
        map=gate.MapSnapshot(
            received=True,
            width=162,
            height=122,
            resolution=0.05,
            origin_x=-7.2,
            origin_y=-4.6,
            origin_yaw=0.0,
            origin_roll=0.0,
            origin_pitch=0.0,
            frame_id="map",
            stamp_ns=123_000_000_000,
        ),
        map_publishers=1,
        map_publisher_nodes=["/slam_toolbox"],
        node_names=["/slam_toolbox", "/controller_server", "/collision_monitor"],
        nav2_lifecycle={name: "active" for name in gate.NAV2_LIFECYCLE_NODES},
        navigate_to_pose_available=True,
        zero_speed_window_s=2.0,
        odom_linear_max=0.0,
        odom_angular_max=0.0,
        cmd_vel_nonzero_seen=False,
        lock_held_by_this_run=True,
        run_token_registered=True,
        launcher_instances=1,
        second_launcher_detected=False,
    )


def good_supervisor_input(now_s: float, last_map_s: float | None = None) -> supervisor.SupervisorInput:
    return supervisor.SupervisorInput(
        now_s=now_s,
        last_map_s=now_s if last_map_s is None else last_map_s,
        map_received=True,
        map_width=162,
        map_height=122,
        map_resolution=0.05,
        map_publishers=1,
        map_publisher_nodes=["/slam_toolbox"],
        slam_alive=True,
        slam_state="active",
        tf_ok=True,
    )


class FakeRunner:
    def __init__(self, plan: launcher.LaunchPlan, fail_step: str | None = None) -> None:
        self.plan = plan
        self.fail_step = fail_step
        self.events: list[str] = []
        self.spawned: list[str] = []

    def run(self, step: launcher.CommandStep) -> int:
        self.events.append(f"run:{step.name}")
        if step.name == "derive" and self.fail_step != "derive":
            self.plan.derived_params.parent.mkdir(parents=True, exist_ok=True)
            self.plan.derived_params.write_text("# evidence fake derived\n", encoding="utf-8")
        return 1 if step.name == self.fail_step else 0

    def spawn(self, step: launcher.CommandStep) -> SimpleNamespace:
        self.events.append(f"spawn:{step.name}")
        self.spawned.append(step.name)
        return SimpleNamespace(pid=5000 + len(self.spawned))


def u15b(temp: Path) -> dict[str, Any]:
    plan = launcher.build_plan(run_id=PLAN_FIXTURE_RUN_ID, run_dir=temp / "plan_run")
    errors = plan.validate()
    derive = plan.step("derive")
    nav2 = plan.step("nav2")
    assert derive is not None and nav2 is not None
    derive_run = run_command(derive.argv)
    derive_state = {
        "returncode": derive_run["returncode"],
        "output": derive_run["stdout"],
        "derived_exists": plan.derived_params.is_file(),
        "source_sha256": sha256_file(plan.source_params),
        "overlay_sha256": sha256_file(plan.overlay),
        "derived_sha256": sha256_file(plan.derived_params) if plan.derived_params.is_file() else None,
    }
    if plan.derived_params.is_file():
        source = derive_tool.load_yaml(plan.source_params)
        derived = derive_tool.load_yaml(plan.derived_params)
        derive_state["changed"] = derive_tool.diff_leaves(source, derived)
    failure_plan = launcher.build_plan(run_id=PLAN_FIXTURE_RUN_ID, run_dir=temp / "failure_run")
    failure_runner = FakeRunner(failure_plan, fail_step="derive")
    stopped: list[str] = []
    blocked = None
    try:
        launcher.execute_plan(
            failure_plan,
            failure_runner,
            "evidence-token",
            stop_handler=lambda: stopped.append("stop"),
        )
    except launcher.LauncherError as exc:
        blocked = {"error": str(exc), "exit_code": exc.code}
    return {
        "id": "U-15B",
        "plan_errors": errors,
        "plan_state": plan.state,
        "auto_goals": plan.auto_goals,
        "automatic_patrol": plan.automatic_patrol,
        "map_publisher": plan.map_publisher,
        "nav2_argv": nav2.argv,
        "nav2_params_file": [
            item for item in nav2.argv if item.startswith("params_file:=")
        ],
        "nav2_receives_w257_source": f"params_file:={plan.source_params}" in nav2.argv,
        "derive_command": derive.argv,
        "derive": derive_state,
        "failure_block": {
            "blocked": blocked,
            "events": failure_runner.events,
            "nav2_started": "spawn:nav2" in failure_runner.events,
            "stop_handler_calls": stopped,
            "ready_written": (failure_plan.run_dir / "READY").exists(),
        },
        "status": "PASS"
        if (
            not errors
            and plan.state == "STANDBY"
            and not plan.auto_goals
            and f"params_file:={plan.derived_params}" in nav2.argv
            and f"params_file:={plan.source_params}" not in nav2.argv
            and derive_state["derived_exists"]
            and derive_state["returncode"] == 0
            and blocked is not None
            and blocked["exit_code"] == launcher.EXIT_DERIVE
            and "spawn:nav2" not in failure_runner.events
        )
        else "FAIL",
    }


def u18() -> dict[str, Any]:
    base = good_snapshot()
    cases: list[dict[str, Any]] = []
    result = gate.evaluate_gate(base, "all")
    cases.append(
        {
            "case": "all_good",
            "status": result.status,
            "state": result.state,
            "failed": result.failed,
            "layers": len(result.layers),
        }
    )
    mutations = {
        "missing_map": lambda s: setattr(s, "map", None),
        "dual_map_publishers": lambda s: (
            setattr(s, "map_publishers", 2),
            setattr(s, "map_publisher_nodes", ["/slam_toolbox", "/map_server"]),
        ),
        "missing_tf": lambda s: setattr(s, "tf_map_odom_base", False),
        "missing_nav2_node": lambda s: s.nav2_lifecycle.pop("collision_monitor", None),
        "nonzero_speed": lambda s: setattr(s, "odom_linear_max", 0.05),
        "amcl_present": lambda s: s.node_names.append("/amcl"),
        "lock_not_owned": lambda s: setattr(s, "lock_held_by_this_run", False),
    }
    for name, mutate in mutations.items():
        snapshot = good_snapshot()
        mutate(snapshot)
        bad = gate.evaluate_gate(snapshot, "all")
        cases.append(
            {
                "case": name,
                "status": bad.status,
                "state": bad.state,
                "failed": bad.failed,
                "ok": bad.status == "FAIL",
            }
        )
    return {
        "id": "U-18",
        "cases": cases,
        "status": "PASS"
        if cases[0]["status"] == "READY"
        and cases[0]["state"] == "STANDBY"
        and all(item["ok"] for item in cases[1:])
        else "FAIL",
    }


def u19() -> dict[str, Any]:
    cases = []
    for label, inp in (
        ("fresh", good_supervisor_input(100.0)),
        ("age_12s", good_supervisor_input(112.0, 100.0)),
        ("age_30s", good_supervisor_input(130.0, 100.0)),
    ):
        decision = supervisor.evaluate_supervisor(inp)
        cases.append(
            {
                "case": label,
                "state": decision.state,
                "reason": decision.reason,
                "map_age_s": decision.map_age_s,
                "actions": decision.actions,
                "restart_requested": decision.restart_requested,
                "restart_attempts": decision.restart_attempts,
            }
        )
    tf_bad = good_supervisor_input(100.0)
    tf_bad.tf_ok = False
    cases.append(
        {
            "case": "tf_broken",
            **supervisor.evaluate_supervisor(tf_bad).to_dict(),
        }
    )
    slam_bad = good_supervisor_input(100.0)
    slam_bad.slam_alive = False
    slam_bad.slam_state = "missing"
    cases.append(
        {
            "case": "slam_lost",
            **supervisor.evaluate_supervisor(slam_bad).to_dict(),
        }
    )

    engine = supervisor.Supervisor()
    engine.step(tf_bad)
    latched = []
    for i in range(10):
        decision = engine.step(good_supervisor_input(200.0 + i))
        latched.append(
            {
                "step": i,
                "state": decision.state,
                "restart_requested": decision.restart_requested,
                "restart_attempts": decision.restart_attempts,
            }
        )

    hold_engine = supervisor.Supervisor()
    hold_engine.step(good_supervisor_input(112.0, 100.0))
    held = hold_engine.step(good_supervisor_input(113.0, 113.0))
    ack_without_operator = None
    try:
        hold_engine.acknowledge(operator=False)
    except PermissionError as exc:
        ack_without_operator = str(exc)
    hold_engine.acknowledge(operator=True)
    after_ack = {
        "state": hold_engine.state,
        "reason": hold_engine.reason,
        "degraded_latched": hold_engine.degraded_latched,
        "ack_count": hold_engine.ack_count,
    }
    reopened = hold_engine.step(good_supervisor_input(114.0, 114.0))
    degraded_hold = {
        "held": {
            "state": held.state,
            "reason": held.reason,
            "latched": held.latched,
            "actions": held.actions,
        },
        "ack_without_operator_error": ack_without_operator,
        "after_ack": after_ack,
        "reopened_after_fresh_recheck": reopened.state,
        "auto_reopened_on_fresh_map": held.state == "OK",
    }

    deadline_engine = supervisor.Supervisor()
    deadline_engine.step(good_supervisor_input(100.0, 100.0))
    lost_at_deadline = good_supervisor_input(
        100.0 + supervisor.SLAM_FAULT_DEADLINE_S,
        100.0 + supervisor.SLAM_FAULT_DEADLINE_S,
    )
    lost_at_deadline.slam_alive = False
    lost_at_deadline.slam_state = "missing"
    slam_deadline = deadline_engine.step(lost_at_deadline)
    interval_rejected = []
    for value in (0.0, -0.1, supervisor.SLAM_FAULT_DEADLINE_S + 0.01):
        try:
            supervisor.validate_live_interval(value)
        except ValueError:
            interval_rejected.append(value)
    slam_deadline_record = {
        "deadline_s": supervisor.SLAM_FAULT_DEADLINE_S,
        "observed_after_s": supervisor.SLAM_FAULT_DEADLINE_S,
        "state": slam_deadline.state,
        "reason": slam_deadline.reason,
        "latched": slam_deadline.latched,
        "default_live_interval_s": supervisor.DEFAULT_LIVE_INTERVAL_S,
        "rejected_intervals": interval_rejected,
    }

    return {
        "id": "U-19",
        "cases": cases,
        "latched_fault": latched,
        "degraded_hold": degraded_hold,
        "slam_fault_deadline": slam_deadline_record,
        "status": "PASS"
        if (
            cases[0]["state"] == "OK"
            and cases[1]["state"] == "DEGRADED"
            and cases[2]["state"] == "FAULT"
            and any(item["case"] == "tf_broken" and item["state"] == "FAULT" for item in cases)
            and any(item["case"] == "slam_lost" and item["state"] == "FAULT" for item in cases)
            and all(item["state"] == "FAULT" for item in latched)
            and all(not item["restart_requested"] for item in latched)
            and degraded_hold["held"]["state"] == "DEGRADED"
            and degraded_hold["held"]["reason"] == "degraded_awaiting_operator_ack"
            and degraded_hold["held"]["latched"] is True
            and "operator_ack_required" in degraded_hold["held"]["actions"]
            and degraded_hold["ack_without_operator_error"]
            and degraded_hold["after_ack"]["state"] == "DEGRADED"
            and degraded_hold["after_ack"]["degraded_latched"] is False
            and degraded_hold["reopened_after_fresh_recheck"] == "OK"
            and degraded_hold["auto_reopened_on_fresh_map"] is False
            and slam_deadline_record["state"] == "FAULT"
            and slam_deadline_record["deadline_s"] == 2.0
            and len(interval_rejected) == 3
        )
        else "FAIL",
    }


def u23() -> dict[str, Any]:
    token = "0123456789abcdef0123456789abcdef"
    other = "fedcba9876543210fedcba9876543210"

    def proc(pid: int, tok: str | None) -> launcher.ProcInfo:
        env = b"PATH=/usr/bin\0"
        if tok:
            env += f"W266_RUN_TOKEN={tok}".encode() + b"\0"
        return launcher.ProcInfo(pid=pid, environ=env, cmdline=f"proc-{pid}")

    alive = {101: True, 201: True, 202: True}
    clock = {"t": 0.0}
    signals: list[tuple[int, int]] = []

    def table() -> list[launcher.ProcInfo]:
        return [
            proc(101, token if alive[101] else None),
            proc(201, other),
            proc(202, None),
        ]

    def sender(pid: int, sig: int) -> None:
        signals.append((pid, int(sig)))
        if int(sig) == int(signal.SIGKILL):
            alive[pid] = False

    def sleep(seconds: float) -> None:
        clock["t"] += seconds

    record = launcher.staged_stop(
        token,
        table=table,
        sender=sender,
        sleep=sleep,
        clock=lambda: clock["t"],
        grace=(0.3, 0.2, 0.2),
        poll_s=0.1,
    )

    alive[101] = True
    default_clock = {"t": 0.0}
    default_signals: list[tuple[int, int]] = []

    def default_sender(pid: int, sig: int) -> None:
        default_signals.append((pid, int(sig)))

    def default_sleep(seconds: float) -> None:
        default_clock["t"] += seconds

    default_record = launcher.staged_stop(
        token,
        table=table,
        sender=default_sender,
        sleep=default_sleep,
        clock=lambda: default_clock["t"],
    )
    freeze_12_3 = {
        "default_grace_s": list(launcher.STAGED_STOP_GRACE_S),
        "default_poll_s": launcher.STOP_POLL_S,
        "expected_grace_s": [10.0, 10.0, 10.0],
        "expected_poll_s": 1.0,
        "default_simulated_duration_s": default_record.duration_s,
        "default_signal_sequence": [sig for _, sig in default_signals],
        "match": (
            launcher.STAGED_STOP_GRACE_S == (10.0, 10.0, 10.0)
            and launcher.STOP_POLL_S == 1.0
            and default_record.duration_s == 30.0
            and [sig for _, sig in default_signals] == [2, 15, 9]
        ),
    }
    return {
        "id": "U-23",
        "signals": signals,
        "signal_sequence": [sig for _, sig in signals],
        "remaining": record.remaining,
        "duration_s": record.duration_s,
        "semaphores_deleted": record.semaphores_deleted,
        "non_owned_signaled": [pid for pid, _ in signals if pid != 101],
        "freeze_12_3": freeze_12_3,
        "status": "PASS"
        if (
            [sig for _, sig in signals] == [2, 15, 9]
            and record.remaining == []
            and not record.semaphores_deleted
            and not any(pid != 101 for pid, _ in signals)
            and freeze_12_3["match"]
        )
        else "FAIL",
    }


def u24() -> dict[str, Any]:
    baseline = WORKSPACE / "artifacts/pi_to_claude_migration/verification/production_baseline.json"
    command = run_command(
        [
            sys.executable,
            str(WORKSPACE / "artifacts/pi_robotics_kit/bin/artifact_verify.py"),
            "baseline",
            str(baseline),
        ],
        cwd=WORKSPACE,
    )
    text = command["stdout"] + command["stderr"]
    return {
        "id": "U-24",
        "command": command,
        "intact": "INTACT" in text,
        "status": "PASS" if command["returncode"] == 0 and "INTACT" in text else "FAIL",
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", default=str(ROOT / "evidence/A3/a3_evidence_a3_1.json")
    )
    parser.add_argument(
        "--test-results",
        default=str(ROOT / "evidence/A3/test_results_a3_1.json"),
    )
    args = parser.parse_args(argv)

    with tempfile.TemporaryDirectory(prefix="w266_a3_evidence_") as temp_dir:
        temp = Path(temp_dir)
        payload = {
            "schema": "w266-a3-evidence/1",
            "generated_utc": datetime.now(timezone.utc).isoformat(),
            "boundary": (
                "static/unit evidence only; no Gazebo, ROS 2, Nav2 or motion "
                "process was started"
            ),
            "run_id": None,
            "plan_fixture_run_id": PLAN_FIXTURE_RUN_ID,
            "run_id_note": (
                "No runtime run_id exists for A3/A3.1; the fixture id only names "
                "an in-memory launch plan used by unit tests."
            ),
            "checks": {
                "U-15B": u15b(temp),
                "U-18": u18(),
                "U-19": u19(),
                "U-23": u23(),
                "U-24": u24(),
            },
            "source_sha256": {
                str(path.relative_to(ROOT)): sha256_file(path)
                for path in (
                    ROOT / "src/w266_online_gate.py",
                    ROOT / "src/w266_online_supervisor.py",
                    ROOT / "src/w266_online_launcher.py",
                    ROOT / "ready/run_w266_online.sh",
                    ROOT / "tools/w266_make_derived_params.py",
                    ROOT / "config/w266_online_overlay.yaml",
                    ROOT / "tools/w266_a3_evidence.py",
                    ROOT / "tools/w266_a3_per_id_evidence.py",
                )
            },
            "per_id_evidence": {},
            "map_gateway": {},
        }
        for test_id in ("U-15B", "U-18", "U-19", "U-23", "U-24"):
            evidence_path = ROOT / "evidence/A3" / f"{test_id}.json"
            if not evidence_path.is_file():
                payload["per_id_evidence"][test_id] = {
                    "status": "MISSING",
                    "file": str(evidence_path.relative_to(ROOT)),
                }
                continue
            evidence = json.loads(evidence_path.read_text(encoding="utf-8"))
            payload["per_id_evidence"][test_id] = {
                "status": evidence.get("status"),
                "evidence_grade": evidence.get("evidence_grade"),
                "file": str(evidence_path.relative_to(ROOT)),
                "sha256": sha256_file(evidence_path),
            }
        gap_path = ROOT / "evidence/A3/map_gateway_gap.json"
        if gap_path.is_file():
            payload["map_gateway"] = json.loads(gap_path.read_text(encoding="utf-8"))
        test_results = Path(args.test_results)
        if test_results.is_file():
            results = json.loads(test_results.read_text(encoding="utf-8"))
            payload["test_suite"] = {
                "results_file": str(test_results.resolve().relative_to(ROOT)),
                "total": results.get("total"),
                "counts": results.get("counts"),
                "by_id": results.get("by_id"),
                "success": results.get("success"),
                "sha256": sha256_file(test_results),
            }
        payload["status"] = (
            "PASS"
            if all(
                check.get("status") == "PASS"
                for check in payload["checks"].values()
            )
            and all(
                item.get("status") == "PASS"
                for item in payload["per_id_evidence"].values()
            )
            and payload.get("map_gateway", {}).get("status") == "MISSING"
            and payload.get("test_suite", {}).get("success") is True
            else "FAIL"
        )
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        print(json.dumps({"ok": payload["status"] == "PASS", "out": str(out)}, indent=2))
        return 0 if payload["status"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
