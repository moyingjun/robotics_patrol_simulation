#!/usr/bin/env python3
"""Generate per-ID W2.66-A3.1 evidence files required by matrix §0.2.

Each ID is backed by its own module run with a real command, real start/end
timestamps and measured counts.  This tool starts no ROS, Gazebo or Nav2
process; it only runs the static unittest modules and the read-only asset
baseline verifier.  No runtime ``run_id`` or random ``seed`` is invented.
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
EVIDENCE = ROOT / "evidence/A3"
LOGS = EVIDENCE / "logs"

MODULES = {
    "U-15B": "test_online_launcher.py",
    "U-18": "test_online_gate.py",
    "U-19": "test_supervisor.py",
    "U-23": "test_teardown.py",
    "U-24": "test_assets.py",
}

SOURCE_FILES = {
    "U-15B": [
        "src/w266_online_launcher.py",
        "tools/w266_make_derived_params.py",
        "config/w266_online_overlay.yaml",
        "ready/run_w266_online.sh",
    ],
    "U-18": ["src/w266_online_gate.py"],
    "U-19": ["src/w266_online_supervisor.py"],
    "U-23": ["src/w266_online_launcher.py"],
    "U-24": ["tests/test_assets.py"],
}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def now_utc() -> str:
    return datetime.now(timezone.utc).isoformat()


def run_command(argv: list[str], cwd: Path) -> dict[str, Any]:
    started = now_utc()
    result = subprocess.run(
        argv,
        cwd=str(cwd),
        capture_output=True,
        text=True,
        check=False,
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


def count_from_output(text: str, pattern: str) -> int:
    match = re.search(pattern, text)
    return int(match.group(1)) if match else 0


def module_metrics(record: dict[str, Any]) -> dict[str, Any]:
    text = record["stdout"] + record["stderr"]
    ran = re.search(r"Ran (\d+) tests? in ([\d.]+)s", text)
    return {
        "module_tests_run": int(ran.group(1)) if ran else 0,
        "module_reported_duration_s": float(ran.group(2)) if ran else None,
        "module_failures": count_from_output(text, r"failures=(\d+)"),
        "module_errors": count_from_output(text, r"errors=(\d+)"),
        "module_skipped": count_from_output(text, r"skipped=(\d+)"),
        "exit_code": record["returncode"],
    }


def current_test_results() -> Path:
    a31 = EVIDENCE / "test_results_a3_1.json"
    return a31 if a31.is_file() else EVIDENCE / "test_results.json"


def full_suite_counts(test_id: str) -> dict[str, int] | None:
    results_path = current_test_results()
    if not results_path.is_file():
        return None
    payload = json.loads(results_path.read_text(encoding="utf-8"))
    counts = payload.get("by_id", {}).get(test_id)
    return counts if isinstance(counts, dict) else None


def build_records() -> list[dict[str, Any]]:
    LOGS.mkdir(parents=True, exist_ok=True)
    records: list[dict[str, Any]] = []
    test_results = current_test_results()
    for test_id, module in MODULES.items():
        module_path = ROOT / "tests" / module
        argv = [sys.executable, str(module_path)]
        record = run_command(argv, ROOT)
        log_path = LOGS / f"{test_id}.log"
        log_path.write_text(
            "$ "
            + " ".join(shlex.quote(part) for part in argv)
            + "\n\n[stdout]\n"
            + record["stdout"]
            + "\n[stderr]\n"
            + record["stderr"]
            + f"\n[exit_code] {record['returncode']}\n",
            encoding="utf-8",
        )
        metrics = module_metrics(record)
        metrics["id_tests_in_full_suite"] = full_suite_counts(test_id)
        metrics["duration_s"] = round(
            (
                datetime.fromisoformat(record["ended_at"])
                - datetime.fromisoformat(record["started_at"])
            ).total_seconds(),
            6,
        )
        artifacts = [f"tests/{module}", f"evidence/A3/logs/{test_id}.log"]
        if test_results.is_file():
            artifacts.append(str(test_results.relative_to(ROOT)))
        for relative in SOURCE_FILES.get(test_id, []):
            candidate = ROOT / relative
            if candidate.is_file():
                artifacts.append(relative)
        status = "PASS" if record["returncode"] == 0 else "FAIL"

        baseline: dict[str, Any] | None = None
        if test_id == "U-24":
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
            baseline_record = run_command(baseline_argv, WORKSPACE)
            baseline_text = baseline_record["stdout"] + baseline_record["stderr"]
            baseline = {
                "command": baseline_record["command"],
                "cwd": baseline_record["cwd"],
                "returncode": baseline_record["returncode"],
                "intact": "INTACT" in baseline_text,
                "started_at": baseline_record["started_at"],
                "ended_at": baseline_record["ended_at"],
                "baseline_file": str(
                    baseline_path.relative_to(WORKSPACE)
                ),
                "baseline_sha256": sha256_file(baseline_path),
                "output_tail": baseline_text[-2000:],
            }
            metrics["baseline_returncode"] = baseline_record["returncode"]
            metrics["baseline_intact"] = baseline["intact"]
            if baseline_record["returncode"] != 0 or not baseline["intact"]:
                status = "FAIL"

        unique_artifacts = list(dict.fromkeys(artifacts))
        sha_entries = [
            f"{sha256_file(ROOT / relative)}  {relative}"
            for relative in unique_artifacts
            if (ROOT / relative).is_file()
        ]
        payload = {
            "schema": "w266-a3-per-id-evidence/1",
            "id": test_id,
            "status": status,
            "command": record["command"],
            "cwd": record["cwd"],
            "started_at": record["started_at"],
            "ended_at": record["ended_at"],
            "seed": None,
            "run_id": None,
            "metrics": metrics,
            "artifacts": unique_artifacts,
            "sha256": sha_entries,
            "evidence_grade": "CODE_CONFIRMED",
            "notes": (
                "Static/unit evidence only; no Gazebo, ROS 2, Nav2 or motion "
                "process was started. seed and runtime run_id are null because "
                "this stage has no randomized or real run. "
                + (
                    "The module also runs AP-01..AP-06 regression; only U-24 is "
                    "counted as this row's ID test."
                    if test_id == "U-24"
                    else "All tests in this module map to this ID."
                )
            ),
            "test_results_counts": full_suite_counts(test_id),
            "baseline_check": baseline,
        }
        (EVIDENCE / f"{test_id}.json").write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        records.append(
            {
                "id": test_id,
                "status": status,
                "metrics": metrics,
                "evidence": f"evidence/A3/{test_id}.json",
            }
        )
    return records


def write_map_gateway_gap() -> dict[str, Any]:
    target = ROOT / "src/w266_map_gateway.py"
    checked_at = now_utc()
    payload = {
        "schema": "w266-a3-gap/1",
        "id": "A4-PRE-01",
        "item": "w266_map_gateway.py",
        "path": "src/w266_map_gateway.py",
        "exists": target.is_file(),
        "checked_at": checked_at,
        "command": f"test -f {shlex.quote(str(target))}",
        "returncode": 0 if target.is_file() else 1,
        "status": "PRESENT" if target.is_file() else "MISSING",
        "disposition": (
            "A4 prerequisite; A3.1 does not implement the map gateway and does "
            "not expand scope to cover it."
        ),
        "impact": (
            "A4 real-run console map delivery/refresh must not assume an A3 map "
            "gateway exists."
        ),
        "evidence_grade": "CODE_CONFIRMED",
        "notes": (
            "Presence check only. No network listener or HTTP endpoint was "
            "started in A3/A3.1."
        ),
    }
    (EVIDENCE / "map_gateway_gap.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return payload


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--json", default=str(EVIDENCE / "per_id_summary.json"), help="summary output"
    )
    args = parser.parse_args(argv)
    records = build_records()
    gap = write_map_gateway_gap()
    summary = {
        "schema": "w266-a3-per-id-summary/1",
        "generated_at": now_utc(),
        "records": records,
        "map_gateway": gap,
        "all_pass": all(item["status"] == "PASS" for item in records),
    }
    out = Path(args.json)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary["all_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
