#!/usr/bin/env python3
"""Read-only evidence checker for one W2.67-17-B run directory.

Usage::

    python check_b_run.py RUN_DIR [--expected-run-id ID]

The tool prints exactly one JSON object to stdout and exits non-zero when the
required evidence is not complete.  It never writes to the inspected run, never
starts a process, never opens a socket and never imports ROS.

It re-uses the B contracts without changing them:

* ``startup-proof.json`` must show the zero-target STANDBY proof.
* ``c2-preflight.json`` must be ``ok`` with a null ``failed`` and, when
  present, well-typed ``checks`` / ``map`` / ``motion`` / ``stop_chain``
  sections.
* ``control/cancel_result.json`` is STOP evidence only when ``ok is true`` and
  ``phase == "STOPPED_SETTLED"``.
* ``cleanup.json`` must have ``failure``/``stop_error`` null, an empty
  ``remaining_token_pids`` and ``lock_released_and_reacquired is true``.
* at least one ``tasks/<task_id>/`` is required, and every task needs
  ``report.json`` and ``inventory.json`` whose identities match the run and
  task, plus the referenced ``accepted_frames.jsonl`` (JSONL, resolved inside
  the same task).

Failures are reported as ``MISSING`` (absent) or ``INVALID`` (bad JSON, wrong
type, cross-run/task identity, path escape, symlink, non-regular file or an
unsatisfied contract); nothing passes by default.  ``MOCK`` can never be
treated as ``LIVE``.  ``UNKNOWN`` / ``NOT_DETECTED`` slots are never counted as
recognised, ``confidence`` must stay null and a SKU without ``object_id`` is
not recognised.  Navigation, collection and slot-state determination stay
layered, and a ``SUCCEEDED`` task never implies scored ground truth.

The result is evidence completeness only.  It does not replace the full B
acceptance or the Owner acceptance.
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path

OK = "OK"
MISSING = "MISSING"
INVALID = "INVALID"

REPORT_SCHEMA = "w26717.task_report.v1"
INVENTORY_SCHEMA = "w26717.observed_inventory.v1"
TASK_ID_RE = re.compile(r"[a-f0-9]{32}")
MOCK_SOURCES = frozenset({"MOCK", "FAKE", "SIM", "SIMULATED"})
DECIDABLE_STATES = frozenset({"OCCUPIED", "EMPTY"})
UNDECIDED_STATES = frozenset({"UNKNOWN", "NOT_DETECTED"})

BASE_NOT_VERIFIED = [
    "只读证据校验不替代完整 B 验收与 Owner 验收。",
    "导航到站、采集窗口、货位状态分层统计；导航到站不代表采集或识别成功。",
    "UNKNOWN / NOT_DETECTED 不算识别成功；没有 object_id 不把 SKU 视作已识别。",
    "本工具不启动 ROS/Gazebo、不联网、不修改输入文件。",
]


def _bad_constant(token):
    raise ValueError("non-finite JSON number: %s" % token)


def _is_int(value):
    return type(value) is int


def _is_num(value):
    return type(value) in (int, float) and math.isfinite(value)


def _is_true(value):
    return type(value) is bool and value is True


def _check(cid, path, status, detail=""):
    return {"id": cid, "path": path, "status": status, "detail": detail}


def _within(root, path):
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def locate(run_root, rel):
    """Resolve a run-relative evidence path without leaving the run.

    Returns ``(resolved_path, status, detail)``.  Symlinks are rejected outright
    and a resolved path outside the run (including via a parent symlink) is
    refused before any read is attempted.
    """
    if not isinstance(rel, str) or not rel.strip():
        return None, INVALID, "path must be a non-empty string"
    try:
        rel_path = Path(rel)
    except (TypeError, ValueError) as error:
        return None, INVALID, "invalid path: %s" % error
    if rel_path.is_absolute():
        return None, INVALID, "absolute path rejected"
    candidate = run_root / rel_path
    try:
        if candidate.is_symlink():
            return None, INVALID, "symlink rejected"
        resolved = candidate.resolve()
    except (OSError, RuntimeError, ValueError) as error:
        return None, INVALID, "unresolvable path: %s" % error
    if not _within(run_root, resolved):
        return None, INVALID, "path escapes run directory"
    if not resolved.exists():
        return None, MISSING, "missing"
    if not resolved.is_file():
        return None, INVALID, "not a regular file"
    return resolved, OK, ""


def read_json_file(run_root, rel):
    """Return ``(value, status, detail)`` for a strict JSON evidence file."""
    path, status, detail = locate(run_root, rel)
    if status != OK:
        return None, status, detail
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as error:
        return None, INVALID, "unreadable: %s" % error
    try:
        value = json.loads(text, parse_constant=_bad_constant)
    except (ValueError, RecursionError):
        return None, INVALID, "invalid JSON"
    return value, OK, ""


def validate_startup(value, run_name):
    if not isinstance(value, dict):
        return INVALID, "startup proof must be a JSON object"
    problems = []
    if value.get("state") != "STANDBY":
        problems.append("state must be STANDBY")
    if "run_id" in value and value["run_id"] != run_name:
        problems.append("run_id mismatch")
    return (INVALID if problems else OK), "; ".join(problems) or "zero-target standby"


def validate_preflight(value, run_name):
    if not isinstance(value, dict):
        return INVALID, "preflight proof must be a JSON object"
    problems = []
    if not _is_true(value.get("ok")):
        problems.append("ok must be true")
    failed = value.get("failed")
    if failed is not None and (not isinstance(failed, list) or failed):
        problems.append("failed must be null or an empty array")
    entries = value.get("checks")
    if isinstance(entries, dict):
        for name, item in entries.items():
            if not (_is_true(item) or isinstance(item, dict) and _is_true(item.get("ok"))):
                problems.append("preflight check failed: %s" % name)
    if "run_id" in value and value["run_id"] != run_name:
        problems.append("run_id mismatch")
    for key in ("checks", "map", "motion", "stop_chain"):
        if key not in value or value[key] is None:
            continue
        section = value[key]
        if key == "checks":
            if not isinstance(section, (dict, list)):
                problems.append("checks must be an object or array")
        elif not isinstance(section, dict):
            problems.append("%s must be an object" % key)
    return (INVALID if problems else OK), "; ".join(problems) or "preflight ok"


def validate_cancel(value, run_name):
    if not isinstance(value, dict):
        return INVALID, "cancel result must be a JSON object"
    problems = []
    if not _is_true(value.get("ok")):
        problems.append("ok must be true")
    if value.get("phase") != "STOPPED_SETTLED":
        problems.append("phase must be STOPPED_SETTLED")
    if "run_id" in value and value["run_id"] != run_name:
        problems.append("run_id mismatch")
    return (INVALID if problems else OK), "; ".join(problems) or "settled stop"


def validate_cleanup(value, run_name):
    if not isinstance(value, dict):
        return INVALID, "cleanup must be a JSON object"
    problems = []
    if "run_id" not in value:
        problems.append("run_id missing")
    elif value["run_id"] != run_name:
        problems.append("run_id mismatch")
    if "failure" not in value or value["failure"] is not None:
        problems.append("failure must be null")
    if "stop_error" not in value or value["stop_error"] is not None:
        problems.append("stop_error must be null")
    pids = value.get("remaining_token_pids")
    if not isinstance(pids, list):
        problems.append("remaining_token_pids must be an array")
    elif pids:
        problems.append("remaining_token_pids must be empty")
    if not _is_true(value.get("lock_released_and_reacquired")):
        problems.append("lock_released_and_reacquired must be true")
    return (INVALID if problems else OK), "; ".join(problems) or "clean teardown"


def validate_report(value, run_name, task_id):
    """Return ``(status, detail, info)`` for a task report."""
    if not isinstance(value, dict):
        return INVALID, "report must be a JSON object", {}
    problems = []
    if value.get("schema") != REPORT_SCHEMA:
        problems.append("schema mismatch")
    if value.get("run_id") != run_name:
        problems.append("run_id mismatch")
    if value.get("task_id") != task_id:
        problems.append("task_id mismatch")
    source = value.get("source")
    if source != "LIVE":
        if isinstance(source, str) and source.upper() in MOCK_SOURCES:
            problems.append("MOCK source cannot be LIVE evidence")
        else:
            problems.append("source must be LIVE")
    if not isinstance(value.get("state"), str) or not value.get("state"):
        problems.append("state must be a non-empty string")
    navigation = value.get("navigation")
    if not isinstance(navigation, dict):
        problems.append("navigation must be an object")
    else:
        if not _is_int(navigation.get("requested_visits")):
            problems.append("requested_visits must be an integer")
        if not _is_int(navigation.get("arrived_legs")):
            problems.append("arrived_legs must be an integer")
        if not isinstance(navigation.get("legs"), list):
            problems.append("legs must be an array")
    observation = value.get("observation")
    if not isinstance(observation, dict):
        problems.append("observation must be an object")
    else:
        if not _is_int(observation.get("completed_windows")):
            problems.append("completed_windows must be an integer")
        if not _is_int(observation.get("attempted_windows")):
            problems.append("attempted_windows must be an integer")
        if observation.get("confidence") is not None:
            problems.append("observation confidence must be null")
        for key in ("marker_detection_rate", "slot_state_accuracy"):
            if key in observation and observation[key] is not None \
                    and not _is_num(observation[key]):
                problems.append("%s must be null or a finite number" % key)
    validation = value.get("validation")
    ground_truth = None
    if not isinstance(validation, dict):
        problems.append("validation must be an object")
    else:
        ground_truth = validation.get("ground_truth_accuracy")
        # A blank metric stays NOT_SCORED; only an explicit non-null claim is
        # refused, because SUCCEEDED must never assert scored ground truth.
        if ground_truth is not None and ground_truth != "NOT_SCORED":
            problems.append("ground_truth_accuracy must remain NOT_SCORED")
    embedded = value.get("inventory")
    if embedded is not None:
        if not isinstance(embedded, dict):
            problems.append("inventory must be an object or null")
        elif embedded.get("run_id") != run_name or embedded.get("task_id") != task_id:
            problems.append("embedded inventory identity mismatch")
    not_scored = bool(
        ground_truth in (None, "NOT_SCORED")
        and isinstance(observation, dict)
        and observation.get("marker_detection_rate") is None
        and observation.get("slot_state_accuracy") is None
    )
    info = {
        "state": value.get("state"),
        "source": source,
        "not_scored": not_scored,
    }
    return (INVALID if problems else OK), "; ".join(problems) or "task report", info


def validate_inventory(value, run_name, task_id):
    """Return ``(status, detail, info)`` for a task inventory ledger."""
    if not isinstance(value, dict):
        return INVALID, "inventory must be a JSON object", {}
    problems = []
    if value.get("schema") != INVENTORY_SCHEMA:
        problems.append("schema mismatch")
    if value.get("run_id") != run_name:
        problems.append("run_id mismatch")
    if value.get("task_id") != task_id:
        problems.append("task_id mismatch")
    source = value.get("source")
    if source != "LIVE_ARUCO":
        if isinstance(source, str) and source.upper() in MOCK_SOURCES:
            problems.append("MOCK source cannot be LIVE evidence")
        else:
            problems.append("source must be LIVE_ARUCO")
    if value.get("confidence") is not None:
        problems.append("inventory confidence must be null")
    evidence_path = value.get("evidence_path")
    if not isinstance(evidence_path, str) or not evidence_path.strip():
        problems.append("evidence_path must be a non-empty string")
    slots = value.get("slots")
    if not isinstance(slots, list):
        problems.append("slots must be an array")
        slots = []
    for index, slot in enumerate(slots):
        if not isinstance(slot, dict):
            problems.append("slot[%d] must be an object" % index)
            continue
        slot_id = slot.get("slot_id")
        if not isinstance(slot_id, str) or not slot_id:
            problems.append("slot[%d] slot_id must be a non-empty string" % index)
        state = slot.get("state")
        if not isinstance(state, str):
            problems.append("slot[%d] state must be a string" % index)
        if "confidence" in slot and slot["confidence"] is not None:
            problems.append("slot[%d] confidence must be null" % index)
        object_id = slot.get("object_id")
        if object_id is not None and not isinstance(object_id, str):
            problems.append("slot[%d] object_id must be a string or null" % index)
        if object_id is None and slot.get("sku_source") is not None:
            problems.append("slot[%d] SKU source without object_id" % index)
        last = slot.get("last_decidable_sim")
        if last is not None and not _is_num(last):
            problems.append("slot[%d] last_decidable_sim must be null or a finite number"
                            % index)
    coverage = value.get("coverage")
    if not isinstance(coverage, dict):
        problems.append("coverage must be an object")
    else:
        counts = {}
        for key in ("target_slots", "observed_slots", "decided_slots", "unknown_slots"):
            count = coverage.get(key)
            if not _is_int(count) or count < 0:
                problems.append("coverage %s must be a nonnegative integer" % key)
            else:
                counts[key] = count
        if len(counts) == 4:
            if counts["decided_slots"] + counts["unknown_slots"] != counts["target_slots"]:
                problems.append("coverage decided+unknown must equal target_slots")
            if counts["observed_slots"] > counts["target_slots"]:
                problems.append("coverage observed_slots exceeds target_slots")

    recognised = unknown = observed = 0
    for slot in slots:
        if not isinstance(slot, dict):
            continue
        state = slot.get("state")
        stations = slot.get("stations")
        if isinstance(stations, list) and stations:
            observed += 1
        if isinstance(state, str) and state in DECIDABLE_STATES \
                and slot.get("object_id") is not None:
            recognised += 1
        if isinstance(state, str) and state in UNDECIDED_STATES:
            unknown += 1
    info = {
        "evidence_path": evidence_path if isinstance(evidence_path, str) else None,
        "slots_total": len(slots) if isinstance(slots, list) else 0,
        "recognised_slots": recognised,
        "unknown_slots": unknown,
        "observed_slots": observed,
    }
    return (INVALID if problems else OK), "; ".join(problems) or "inventory ledger", info


def validate_frames(path, inventory_status, inventory_info):
    """Parse the referenced accepted_frames.jsonl and keep it in its task."""
    if not inventory_info or not inventory_info.get("evidence_path"):
        return INVALID, "inventory does not reference accepted_frames.jsonl"
    if inventory_status != OK:
        return INVALID, "inventory is not valid; frames reference untrusted"
    try:
        with path.open("r", encoding="utf-8", errors="strict") as stream:
            rows = 0
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                try:
                    row = json.loads(line, parse_constant=_bad_constant)
                except (ValueError, RecursionError):
                    return INVALID, "accepted_frames.jsonl has invalid JSON"
                if not isinstance(row, dict):
                    return INVALID, "accepted_frames.jsonl rows must be objects"
                rows += 1
    except (OSError, UnicodeError) as error:
        return INVALID, "unreadable accepted_frames.jsonl: %s" % error
    if rows == 0 and inventory_info.get("observed_slots", 0) > 0:
        return INVALID, "accepted_frames.jsonl is empty but inventory claims observations"
    return OK, "%d frame row(s)" % rows


def evaluate_task(run_root, task_id):
    checks = []
    statuses = []

    report_path = "tasks/%s/report.json" % task_id
    report, status, detail = read_json_file(run_root, report_path)
    info = {}
    if status != OK:
        checks.append(_check("report", report_path, status, detail or "report unavailable"))
    else:
        status, detail, info = validate_report(report, run_root.name, task_id)
        checks.append(_check("report", report_path, status, detail))
    statuses.append(checks[-1]["status"])

    inventory_rel = "tasks/%s/inventory.json" % task_id
    inventory, inv_status, inv_detail = read_json_file(run_root, inventory_rel)
    observation = report.get("observation", {}) if isinstance(report, dict) else {}
    if (status == OK and inv_status == MISSING and report.get("inventory") is None
            and observation.get("attempted_windows") == 0
            and observation.get("completed_windows") == 0):
        # Point-only or cancelled-before-observation tasks have a legitimate
        # report with no inventory. Keep that absence explicit, never successful
        # recognition, instead of requiring a fabricated observation ledger.
        checks.extend([
            _check("inventory", inventory_rel, "NOT_APPLICABLE", "no observation attempted"),
            _check("accepted_frames", "", "NOT_APPLICABLE", "no observation attempted"),
        ])
        return {"task_id": task_id, "status": OK, "checks": checks,
                "recognition": {"slots_total": 0, "recognised_slots": 0,
                                "unknown_slots": 0, "observed_slots": 0},
                "state": info.get("state"), "not_scored": True,
                "not_observed": True}
    inv_info = {}
    if inv_status != OK:
        checks.append(_check("inventory", inventory_rel, inv_status,
                             inv_detail or "inventory unavailable"))
    else:
        inv_status, inv_detail, inv_info = validate_inventory(
            inventory, run_root.name, task_id)
        checks.append(_check("inventory", inventory_rel, inv_status, inv_detail))
    statuses.append(checks[-1]["status"])

    frames_detail = "no accepted_frames reference"
    frames_path, frames_status = None, INVALID
    if inv_info.get("evidence_path"):
        frames_path, frames_status, frames_detail = locate(run_root, inv_info["evidence_path"])
        task_root = (run_root / "tasks" / task_id)
        try:
            task_root_resolved = task_root.resolve()
        except (OSError, RuntimeError):
            task_root_resolved = task_root
        if frames_status == OK:
            if not _within(task_root_resolved, frames_path):
                frames_status, frames_detail = INVALID, "frames escape the task directory"
            else:
                try:
                    frames_path.relative_to(run_root)
                    frames_status, frames_detail = validate_frames(
                        frames_path, inv_status, inv_info)
                    # validate_frames opens the resolved file; metadata only.
                except ValueError:
                    frames_status, frames_detail = INVALID, "frames path outside run"
    checks.append(_check("accepted_frames",
                         inv_info.get("evidence_path") or "",
                         frames_status, frames_detail))
    statuses.append(checks[-1]["status"])

    return {
        "task_id": task_id,
        "status": OK if all(item == OK for item in statuses) else INVALID,
        "checks": checks,
        "recognition": {
            "slots_total": inv_info.get("slots_total", 0),
            "recognised_slots": inv_info.get("recognised_slots", 0),
            "unknown_slots": inv_info.get("unknown_slots", 0),
            "observed_slots": inv_info.get("observed_slots", 0),
        },
        "state": info.get("state"),
        "not_scored": bool(info.get("not_scored", False)) or not info or not inv_info,
    }


def check_run(run_dir, expected_run_id=None):
    """Return the evidence report dict for ``run_dir`` (never mutates it)."""
    run_dir = Path(run_dir)
    checks = []
    tasks = []
    not_verified = list(BASE_NOT_VERIFIED)

    run_root = None
    run_name = None
    if run_dir.is_symlink():
        checks.append(_check("run_dir", str(run_dir), INVALID, "run directory is a symlink"))
    elif not run_dir.exists():
        checks.append(_check("run_dir", str(run_dir), MISSING, "run directory missing"))
    elif not run_dir.is_dir():
        checks.append(_check("run_dir", str(run_dir), INVALID, "not a directory"))
    else:
        try:
            run_root = run_dir.resolve()
        except (OSError, RuntimeError) as error:
            checks.append(_check("run_dir", str(run_dir), INVALID,
                                 "unresolvable run directory: %s" % error))
        else:
            run_name = run_root.name

    if run_root is not None:
        if expected_run_id is not None:
            if not isinstance(expected_run_id, str) or expected_run_id != run_name:
                checks.append(_check("run_identity", str(run_dir), INVALID,
                                     "expected run id does not match directory name"))
            else:
                checks.append(_check("run_identity", str(run_dir), OK, "run id matches"))

        startup_rel = "startup-proof.json"
        startup, status, detail = read_json_file(run_root, startup_rel)
        if status == OK:
            status, detail = validate_startup(startup, run_name)
        checks.append(_check("startup_proof", startup_rel, status, detail))

        preflight_rel = "c2-preflight.json"
        preflight, status, detail = read_json_file(run_root, preflight_rel)
        if status == OK:
            status, detail = validate_preflight(preflight, run_name)
        checks.append(_check("preflight", preflight_rel, status, detail))

        cancel_rel = "control/cancel_result.json"
        cancel, status, detail = read_json_file(run_root, cancel_rel)
        if status == OK:
            status, detail = validate_cancel(cancel, run_name)
        checks.append(_check("cancel_result", cancel_rel, status, detail))

        cleanup_rel = "cleanup.json"
        cleanup, status, detail = read_json_file(run_root, cleanup_rel)
        if status == OK:
            status, detail = validate_cleanup(cleanup, run_name)
        checks.append(_check("cleanup", cleanup_rel, status, detail))

        tasks_root = run_root / "tasks"
        if tasks_root.is_symlink():
            checks.append(_check("tasks", "tasks", INVALID, "tasks directory is a symlink"))
            not_verified.append("本 run 没有可校验的 task 证据。")
        elif not tasks_root.exists():
            checks.append(_check("tasks", "tasks", MISSING, "no task evidence directory"))
            not_verified.append("本 run 没有可校验的 task 证据（tasks 缺失）。")
        elif not tasks_root.is_dir():
            checks.append(_check("tasks", "tasks", INVALID, "not a directory"))
            not_verified.append("本 run 没有可校验的 task 证据。")
        else:
            valid_entries = 0
            for entry in sorted(tasks_root.iterdir(), key=lambda item: item.name):
                if entry.is_symlink():
                    tasks.append({
                        "task_id": entry.name,
                        "status": INVALID,
                        "checks": [_check("task_dir", "tasks/%s" % entry.name,
                                          INVALID, "task directory is a symlink")],
                        "recognition": {},
                        "state": None,
                        "not_scored": True,
                    })
                    continue
                if not entry.is_dir():
                    tasks.append({
                        "task_id": entry.name,
                        "status": INVALID,
                        "checks": [_check("task_dir", "tasks/%s" % entry.name,
                                          INVALID, "not a directory")],
                        "recognition": {},
                        "state": None,
                        "not_scored": True,
                    })
                    continue
                if not TASK_ID_RE.fullmatch(entry.name):
                    tasks.append({
                        "task_id": entry.name,
                        "status": INVALID,
                        "checks": [_check("task_dir", "tasks/%s" % entry.name,
                                          INVALID, "invalid task identity")],
                        "recognition": {},
                        "state": None,
                        "not_scored": True,
                    })
                    continue
                tasks.append(evaluate_task(run_root, entry.name))
                valid_entries += 1
            if valid_entries:
                checks.append(_check("tasks", "tasks", OK,
                                     "%d task directory/ies" % valid_entries))
            elif tasks:
                checks.append(_check("tasks", "tasks", INVALID,
                                     "no valid task directory"))
                not_verified.append("本 run 没有可校验的 task 证据（task 目录无效）。")
            else:
                checks.append(_check("tasks", "tasks", MISSING,
                                     "no task evidence directory"))
                not_verified.append("本 run 没有可校验的 task 证据（tasks 为空）。")

        if any(task.get("not_scored") for task in tasks):
            not_verified.append(
                "GT/检出率/状态准确率为 NOT_SCORED；未对照真值评分，不得声称达标。")
        if any(task.get("state") == "SUCCEEDED" for task in tasks):
            not_verified.append(
                "任务 state=SUCCEEDED 仅表示流程结束，不能据此声称 GT 达标。")
        if any((task.get("recognition") or {}).get("unknown_slots", 0) for task in tasks):
            not_verified.append("存在 UNKNOWN / NOT_DETECTED 货位，未计入识别成功。")

    required = bool(checks) and all(item["status"] == OK for item in checks) \
        and all(task["status"] == OK for task in tasks)

    return {
        "schema": "w26717b.b_run_evidence_check.v1",
        "run_dir": str(run_dir),
        "run_id": run_name,
        "expected_run_id": expected_run_id,
        "required_evidence_complete": required,
        "checks": checks,
        "tasks": tasks,
        "not_verified": not_verified,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Read-only W2.67-17-B run evidence checker.")
    parser.add_argument("run_dir", help="run directory to inspect (read-only)")
    parser.add_argument("--expected-run-id", default=None,
                        help="expected run id; mismatch is reported as INVALID")
    args = parser.parse_args(argv)
    report = check_run(args.run_dir, args.expected_run_id)
    # ASCII-safe output keeps stdout valid JSON on any console encoding.
    sys.stdout.write(json.dumps(report, ensure_ascii=True, indent=2,
                                allow_nan=False) + "\n")
    return 0 if report["required_evidence_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
