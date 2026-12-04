#!/usr/bin/env python3
"""W2.66-A4 preflight: ten read-only checks before any Gazebo start.

Run inside WSL Ubuntu-24.04.  This tool starts no Gazebo, ROS 2, Nav2 or
motion process.  It writes ``evidence/A4/preflight.json`` and exits non-zero
if any required check fails.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[1]
EVIDENCE = ROOT / "evidence" / "A4"
sys.path.insert(0, str(ROOT / "src"))

import w266_online_launcher as launcher  # noqa: E402


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def run(argv: list[str], cwd: Path | None = None, timeout: float = 120.0) -> dict[str, Any]:
    started = utc_now()
    try:
        process = subprocess.run(
            argv,
            cwd=str(cwd or ROOT),
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
            env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        )
        return {
            "argv": argv,
            "cwd": str(cwd or ROOT),
            "returncode": int(process.returncode),
            "stdout": process.stdout,
            "stderr": process.stderr,
            "started_at": started,
            "ended_at": utc_now(),
        }
    except Exception as exc:
        return {
            "argv": argv,
            "cwd": str(cwd or ROOT),
            "returncode": None,
            "stdout": "",
            "stderr": str(exc),
            "started_at": started,
            "ended_at": utc_now(),
        }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", default=None)
    args = parser.parse_args(argv)
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    checks: list[dict[str, Any]] = []

    def add(check_id: str, ok: bool, detail: str, evidence: Any = None) -> None:
        checks.append({"id": check_id, "ok": bool(ok), "detail": detail, "evidence": evidence})

    # 1. WSL / ROS environment.
    wsl_ok = Path("/opt/ros/jazzy/setup.bash").is_file() and sys.platform.startswith("linux")
    add("wsl_ros_reachable", wsl_ok, f"platform={sys.platform}, /opt/ros/jazzy/setup.bash={wsl_ok}")

    # 2. Production baseline.
    baseline_argv = [
        sys.executable,
        str(WORKSPACE / "modules/pi_robotics_kit/bin/artifact_verify.py"),
        "baseline",
        str(WORKSPACE / "modules/pi_to_claude_migration/verification/production_baseline.json"),
    ]
    baseline = run(baseline_argv, WORKSPACE)
    baseline_text = baseline["stdout"] + baseline["stderr"]
    add(
        "production_six_intact",
        baseline["returncode"] == 0 and "INTACT" in baseline_text,
        baseline_text.strip()[-1000:],
        {"returncode": baseline["returncode"]},
    )

    # 3. Protected W2.57/W2.60/W2.61/W2.64 assets, via the actual A1 manifest.
    manifest_argv = [
        sys.executable,
        str(ROOT / "tools/w266_asset_manifest.py"),
        "--output",
        str(EVIDENCE / "asset_manifest.json"),
    ]
    manifest = run(manifest_argv, ROOT)
    manifest_payload: dict[str, Any] = {}
    try:
        manifest_payload = json.loads((EVIDENCE / "asset_manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        manifest_payload = {}
    add(
        "protected_assets_unchanged",
        manifest["returncode"] == 0 and bool(manifest_payload.get("ok")),
        f"checked={len(manifest_payload.get('files', []))}, bad={manifest_payload.get('bad')}",
        {"returncode": manifest["returncode"]},
    )

    # 4. Full static regression, including U-25/U-26/U-27 and AP-01..AP-06.
    tests = run(
        [
            sys.executable,
            str(ROOT / "tests/run_w266_tests.py"),
            "--json",
            str(EVIDENCE / "static_test_results.json"),
            "--log",
            str(EVIDENCE / "static_unittest.log"),
        ],
        ROOT,
        timeout=300.0,
    )
    test_payload: dict[str, Any] = {}
    try:
        test_payload = json.loads((EVIDENCE / "static_test_results.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        test_payload = {}
    add(
        "full_static_regression",
        tests["returncode"] == 0 and bool(test_payload.get("success")),
        f"counts={test_payload.get('counts')}",
        {"returncode": tests["returncode"]},
    )

    # 5. SHA256SUMS present and verifiable.
    sha = run(["sha256sum", "-c", "SHA256SUMS"], ROOT)
    add(
        "sha256sums_verify",
        sha["returncode"] == 0,
        f"lines={len((ROOT / 'SHA256SUMS').read_text(encoding='utf-8').splitlines())}",
        {"returncode": sha["returncode"], "stderr_tail": sha["stderr"][-1000:]},
    )

    # 6. No residual ROS/Gazebo/Nav2/SLAM/launcher process.
    pre = launcher.preflight_count()
    add("no_residual_stack_process", pre == 0, f"preflight_procs={pre}")

    # 7. Stack lock has no other holder.  Acquire and immediately release.
    lock_path = Path(launcher.LOCK_PATH)
    lock_probe = launcher.RunLock(lock_path)
    lock_free = lock_probe.acquire()
    if lock_free:
        lock_probe.release()
    add("stack_lock_free", lock_free, f"lock={lock_path}, acquired={lock_free}")

    # 8. Gateway port free.
    port_free = not launcher.port_in_use(8848)
    add("gateway_port_free", port_free, "tcp 8848 free=%s" % port_free)

    # 9. Plan generated by the actual ready wrapper; nothing started.
    run_id = args.run_id or launcher.new_run_id()
    plan_dir = Path(tempfile.mkdtemp(prefix="w266_preflight_"))
    plan_out = EVIDENCE / "plan.json"
    plan = run(
        [
            "bash",
            str(ROOT / "ready/run_w266_online.sh"),
            "--plan",
            "--run-id",
            run_id,
            "--runs-root",
            str(plan_dir / "runs"),
            "--out",
            str(plan_out),
        ],
        ROOT,
        timeout=60.0,
    )
    plan_payload: dict[str, Any] = {}
    try:
        plan_payload = json.loads(plan_out.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        plan_payload = {}
    step_names = [item.get("name") for item in plan_payload.get("steps", [])]
    required_steps = {
        "xacro", "gazebo", "spawn", "bridge", "rsp", "slam", "gate_map",
        "derive", "nav2", "gate_nav2", "gate_stack", "supervisor",
        "map_gateway", "gate_gateway",
    }
    add(
        "plan_generation_and_steps",
        plan["returncode"] == 0
        and bool(plan_payload.get("ok"))
        and required_steps.issubset(set(step_names)),
        f"returncode={plan['returncode']}, steps={step_names}, errors={plan_payload.get('errors')}",
    )

    # 10. Derived params only the two frozen leaves; the U-15A test is in the
    # full regression, and this directly records the derivation output.
    with tempfile.TemporaryDirectory(prefix="w266_derived_") as temp_dir:
        derived_out = Path(temp_dir) / "nav2_params_online.yaml"
        derive = run(
            [
                sys.executable,
                str(ROOT / "tools/w266_make_derived_params.py"),
                "--source",
                str(WORKSPACE / "modules/inventory_mapping/config/nav2_params_w257_slam.yaml"),
                "--overlay",
                str(ROOT / "config/w266_online_overlay.yaml"),
                "--out",
                str(derived_out),
            ],
            ROOT,
            timeout=60.0,
        )
        changed_keys: list[str] | None = None
        try:
            payload = json.loads(derive["stdout"])
            raw_changed = payload.get("changed")
            if isinstance(raw_changed, list):
                changed_keys = [
                    str(item.get("key"))
                    for item in raw_changed
                    if isinstance(item, dict) and "key" in item
                ]
        except ValueError:
            changed_keys = None
        expected = {
            "global_costmap.global_costmap.ros__parameters.static_layer.map_topic",
            "global_costmap.global_costmap.ros__parameters.static_layer.subscribe_to_updates",
        }
        add(
            "derived_params_only_allowed_leaves",
            derive["returncode"] == 0
            and changed_keys is not None
            and set(changed_keys) == expected,
            f"returncode={derive['returncode']}, changed={changed_keys}",
        )

    # Other processes touching W2.66, excluding this process and its ancestors.
    excluded = launcher._ancestor_pids()
    other: list[str] = []
    try:
        pgrep = subprocess.run(
            ["pgrep", "-af", "modules/map_and_control_ui"], capture_output=True, text=True, timeout=10, check=False
        )
        for line in (pgrep.stdout or "").splitlines():
            pid_text = line.split(" ", 1)[0]
            if pid_text.isdigit() and int(pid_text) not in excluded:
                other.append(line)
    except (OSError, subprocess.SubprocessError):
        pass
    add("no_other_w266_agent", not other, f"other={other}")

    passed = sum(1 for item in checks if item["ok"])
    payload = {
        "schema": "w266-a4-preflight/1",
        "generated_at": utc_now(),
        "run_id": run_id,
        "checks": checks,
        "passed": passed,
        "total": len(checks),
        "ok": all(item["ok"] for item in checks),
        "environment": {
            "workspace": str(WORKSPACE),
            "python": sys.version,
            "platform": sys.platform,
        },
    }
    (EVIDENCE / "preflight.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0 if payload["ok"] else 8


if __name__ == "__main__":
    sys.exit(main())
