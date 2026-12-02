#!/usr/bin/env python3
"""Build W2.66-A3.2 reset-hardening evidence without starting any runtime.

Only static/unit tests and the read-only asset baseline verifier are executed.
The FAULT -> RESET_PENDING -> OK scenarios are pure ``Supervisor`` calls; no
Gazebo, ROS 2, Nav2 or motion process is started.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import shlex
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[1]
EVIDENCE = ROOT / "evidence/A3_2"
LOGS = EVIDENCE / "logs"
sys.path.insert(0, str(ROOT / "src"))

import w266_online_supervisor as supervisor  # noqa: E402


def now_utc() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def run_command(argv: list[str], cwd: Path) -> dict[str, Any]:
    started = now_utc()
    result = subprocess.run(
        argv, cwd=str(cwd), capture_output=True, text=True, check=False
    )
    ended = now_utc()
    return {
        "command": " ".join(shlex.quote(part) for part in argv),
        "cwd": str(cwd),
        "returncode": int(result.returncode),
        "stdout": result.stdout,
        "stderr": result.stderr,
        "started_at": started,
        "ended_at": ended,
    }


def module_metrics(record: dict[str, Any]) -> dict[str, Any]:
    text = record["stdout"] + record["stderr"]
    ran = re.search(r"Ran (\d+) tests? in ([\d.]+)s", text)
    failures = re.search(r"failures=(\d+)", text)
    errors = re.search(r"errors=(\d+)", text)
    skipped = re.search(r"skipped=(\d+)", text)
    return {
        "module_tests_run": int(ran.group(1)) if ran else 0,
        "module_reported_duration_s": float(ran.group(2)) if ran else None,
        "module_failures": int(failures.group(1)) if failures else 0,
        "module_errors": int(errors.group(1)) if errors else 0,
        "module_skipped": int(skipped.group(1)) if skipped else 0,
        "exit_code": record["returncode"],
    }


def good_input(now_s: float, last_map_s: float | None = None) -> supervisor.SupervisorInput:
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


def reset_scenarios() -> dict[str, Any]:
    tf_bad = good_input(100.0)
    tf_bad.tf_ok = False
    engine = supervisor.Supervisor()
    fault = engine.step(tf_bad)
    reset_before = engine.to_dict()
    engine.reset(operator=True)
    reset_after = engine.to_dict()
    still_bad = engine.step(tf_bad)
    healthy = engine.step(good_input(101.0, 101.0))

    stale_engine = supervisor.Supervisor()
    stale_engine.step(tf_bad)
    stale_engine.reset(operator=True)
    stale = stale_engine.step(good_input(102.0, 89.0))

    slam_engine = supervisor.Supervisor()
    slam_engine.step(tf_bad)
    slam_engine.reset(operator=True)
    slam_bad = good_input(103.0)
    slam_bad.slam_alive = False
    slam_bad.slam_state = "missing"
    slam_pending = slam_engine.step(slam_bad)

    return {
        "fault": {
            "state": fault.state,
            "navigation_open": fault.navigation_open,
            "latched": fault.latched,
        },
        "reset_before": reset_before,
        "reset_after": reset_after,
        "still_faulted": {
            "state": still_bad.state,
            "reason": still_bad.reason,
            "navigation_open": still_bad.navigation_open,
            "actions": still_bad.actions,
        },
        "healthy_after_reset": {
            "state": healthy.state,
            "reason": healthy.reason,
            "navigation_open": healthy.navigation_open,
        },
        "stale_map_after_reset": {
            "state": stale.state,
            "reason": stale.reason,
            "navigation_open": stale.navigation_open,
        },
        "slam_lost_after_reset": {
            "state": slam_pending.state,
            "reason": slam_pending.reason,
            "navigation_open": slam_pending.navigation_open,
        },
        "ok": (
            fault.state == "FAULT"
            and not fault.navigation_open
            and reset_after["state"] == "RESET_PENDING"
            and reset_after["navigation_open"] is False
            and reset_after["reset_pending"] is True
            and still_bad.state == "RESET_PENDING"
            and still_bad.navigation_open is False
            and healthy.state == "OK"
            and healthy.navigation_open is True
            and stale.state == "RESET_PENDING"
            and stale.navigation_open is False
            and slam_pending.state == "RESET_PENDING"
            and slam_pending.navigation_open is False
        ),
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--json", default=str(EVIDENCE / "summary.json"), help="summary output"
    )
    args = parser.parse_args(argv)
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)

    full_argv = [
        sys.executable,
        str(ROOT / "tests/run_w266_tests.py"),
        "--json",
        str(EVIDENCE / "test_results.json"),
        "--log",
        str(EVIDENCE / "unittest.log"),
    ]
    full = run_command(full_argv, ROOT)
    (LOGS / "full_suite.log").write_text(
        full["stdout"] + "\n[stderr]\n" + full["stderr"], encoding="utf-8"
    )

    module_argv = [sys.executable, str(ROOT / "tests/test_supervisor.py")]
    module = run_command(module_argv, ROOT)
    module_log = LOGS / "U-19.log"
    module_log.write_text(
        "$ " + " ".join(shlex.quote(part) for part in module_argv) + "\n\n"
        + "[stdout]\n" + module["stdout"] + "\n[stderr]\n" + module["stderr"]
        + f"\n[exit_code] {module['returncode']}\n",
        encoding="utf-8",
    )
    metrics = module_metrics(module)
    results_path = EVIDENCE / "test_results.json"
    full_counts = None
    by_id = None
    if results_path.is_file():
        results = json.loads(results_path.read_text(encoding="utf-8"))
        full_counts = results.get("counts")
        by_id = results.get("by_id", {}).get("U-19")
    metrics["id_tests_in_full_suite"] = by_id
    metrics["duration_s"] = round(
        (
            datetime.fromisoformat(module["ended_at"])
            - datetime.fromisoformat(module["started_at"])
        ).total_seconds(),
        6,
    )

    baseline_path = (
        WORKSPACE
        / "artifacts/pi_to_claude_migration/verification/production_baseline.json"
    )
    baseline_argv = [
        sys.executable,
        str(WORKSPACE / "artifacts/pi_robotics_kit/bin/artifact_verify.py"),
        "baseline",
        str(baseline_path),
    ]
    baseline = run_command(baseline_argv, WORKSPACE)
    baseline_text = baseline["stdout"] + baseline["stderr"]
    baseline_intact = baseline["returncode"] == 0 and "INTACT" in baseline_text
    scenarios = reset_scenarios()

    status = (
        "PASS"
        if full["returncode"] == 0
        and module["returncode"] == 0
        and baseline_intact
        and scenarios["ok"]
        else "FAIL"
    )
    artifacts = [
        "tests/test_supervisor.py",
        "src/w266_online_supervisor.py",
        "evidence/A3_2/test_results.json",
        "evidence/A3_2/unittest.log",
        "evidence/A3_2/logs/U-19.log",
        "evidence/A3_2/logs/full_suite.log",
    ]
    sha_entries = [
        f"{sha256_file(ROOT / relative)}  {relative}"
        for relative in artifacts
        if (ROOT / relative).is_file()
    ]
    payload = {
        "schema": "w266-a3-2-evidence/1",
        "id": "U-19",
        "status": status,
        "command": module["command"],
        "cwd": module["cwd"],
        "started_at": module["started_at"],
        "ended_at": module["ended_at"],
        "seed": None,
        "run_id": None,
        "metrics": metrics,
        "artifacts": artifacts,
        "sha256": sha_entries,
        "evidence_grade": "CODE_CONFIRMED",
        "notes": (
            "Static/unit evidence only; no Gazebo, ROS 2, Nav2 or motion process "
            "was started. seed and runtime run_id are null because A3.2 is a "
            "static reset-hardening stage."
        ),
        "full_suite": {
            "command": full["command"],
            "returncode": full["returncode"],
            "started_at": full["started_at"],
            "ended_at": full["ended_at"],
            "counts": full_counts,
            "success": full["returncode"] == 0,
        },
        "reset_pending_scenarios": scenarios,
        "baseline": {
            "command": baseline["command"],
            "returncode": baseline["returncode"],
            "intact": baseline_intact,
            "baseline_file": str(baseline_path.relative_to(WORKSPACE)),
            "baseline_sha256": sha256_file(baseline_path),
            "output_tail": baseline_text[-2000:],
        },
    }
    (EVIDENCE / "U-19.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    summary = {
        "schema": "w266-a3-2-summary/1",
        "generated_at": now_utc(),
        "status": status,
        "full_suite_counts": full_counts,
        "u19_metrics": metrics,
        "reset_pending_scenarios": scenarios,
        "baseline_intact": baseline_intact,
        "evidence": "evidence/A3_2/U-19.json",
    }
    out = Path(args.json)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if status == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
