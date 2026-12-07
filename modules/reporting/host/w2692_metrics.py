#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.2 F8 — unified navigation + observation metrics (report layer only).

The baseline evidence collector (`modules/reporting/host/evidence.py`) keeps
producing exactly the documents it produces today.  This module *reads* a
finished run (or an already-collected `navigation_summary.json`) and derives
the W2.69.2 metric set:

Navigation
  total_nav_goals, arrivals, nav_failures, progress_stalls,
  recovery_searches, nearby_recoveries_ok, nearby_recoveries_failed,
  original_goal_retries_ok, home_legs, home_reached,
  available_path_length_m, driven_distance_m

Observation
  primary_windows, backup_windows, backup_moves, newly_confirmed_slots,
  still_unconfirmed_slots, invalid_windows, no_gain_backups,
  stop_pause_interruptions, backup_termination_reasons

Outcome (never "COMPLETED means inspection complete"):
  正常完成 / 部分完成 / 任务失败 / HOME 未到达 / STOP 未完成 / 证据不完整

Absent data is reported as None (rendered "N/A"), never as zero or a guess.
Pure Python: no ROS, no cv2, no network.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

OUTCOMES = {
    "COMPLETE": "正常完成",
    "PARTIAL": "部分完成",
    "FAILED": "任务失败",
    "HOME_UNREACHED": "HOME 未到达",
    "STOPPED": "STOP 未完成",
    "EVIDENCE_INCOMPLETE": "证据不完整",
}

# Manager events that carry navigation outcomes.
NAV_EVENTS = {"NAV_ATTEMPT", "NAV_RECOVERY", "NAV_NEARBY_LEG", "NAV_VIA_HOME_LEG",
              "NAV_RECOVERY_EXHAUSTED", "STATION_SKIPPED", "STATION_NAV_FAILED",
              "STATION_DONE", "HOME_RESULT", "HOME_ATTEMPT"}
STALL_REASONS = {"STALLED_STATIONARY", "STALLED_NO_DISPLACEMENT",
                 "COLLISION_MONITOR_STOP", "NAV_TIMEOUT", "ODOMETRY_UNAVAILABLE"}


def _read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def _read_jsonl(path):
    rows = []
    try:
        for line in Path(path).read_text(encoding="utf-8",
                                         errors="replace").splitlines():
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if isinstance(row, dict):
                rows.append(row)
    except OSError:
        pass
    return rows


def _is_num(value):
    return type(value) in (int, float) and math.isfinite(value)


def _sum_path(points):
    """Polyline length of a list of [x, y] pairs (missing pairs skipped)."""
    length, last = 0.0, None
    for point in points or []:
        if (isinstance(point, (list, tuple)) and len(point) >= 2
                and _is_num(point[0]) and _is_num(point[1])):
            if last is not None:
                length += math.hypot(point[0] - last[0], point[1] - last[1])
            last = (float(point[0]), float(point[1]))
    return round(length, 3)


def navigation_metrics(manager_rows, leg_documents=None, summary=None):
    """Derive the navigation block from a run's own records.

    `manager_rows`  : manager_events.jsonl rows (list of dicts)
    `leg_documents` : patrol/leg_*.json documents (list of dicts)
    `summary`       : patrol/summary.json (dict) or None
    """
    rows = [row for row in (manager_rows or []) if isinstance(row, dict)]
    navigation = {
        "total_nav_goals": None,
        "arrivals": None,
        "nav_failures": None,
        "progress_stalls": None,
        "stall_reasons": {},
        "recovery_searches": None,
        "nearby_recoveries_ok": None,
        "nearby_recoveries_failed": None,
        "recovery_exhausted": None,
        "original_goal_retries_ok": None,
        "home_legs": None,
        "home_reached": None,
        "stations_done": None,
        "stations_skipped": None,
    }
    attempts = [row for row in rows if row.get("event") == "NAV_ATTEMPT"]
    nearby = [row for row in rows if row.get("event") == "NAV_NEARBY_LEG"]
    if rows:
        navigation["recovery_searches"] = sum(
            1 for row in rows
            if row.get("event") == "NAV_RECOVERY"
            and row.get("strategy") in {"NEARBY_AISLE", "VIA_HOME",
                                        "DYNAMIC_REPLAN", "APPROACH_THEN_HOME"})
        navigation["nearby_recoveries_ok"] = sum(1 for row in nearby
                                                 if row.get("ok") is True)
        navigation["nearby_recoveries_failed"] = sum(1 for row in nearby
                                                     if row.get("ok") is not True)
        navigation["recovery_exhausted"] = sum(
            1 for row in rows if row.get("event") == "NAV_RECOVERY_EXHAUSTED")
        navigation["stations_skipped"] = sum(
            1 for row in rows if row.get("event") == "STATION_SKIPPED")
        stalls = [row for row in rows if row.get("event") == "FAULT"
                  and row.get("kind") == "NAV"
                  and row.get("reason") in STALL_REASONS]
        navigation["progress_stalls"] = len(stalls)
        reasons = {}
        for row in stalls:
            reasons[row["reason"]] = reasons.get(row["reason"], 0) + 1
        navigation["stall_reasons"] = reasons
        done = {row.get("station") for row in rows
                if row.get("event") == "STATION_DONE"}
        navigation["stations_done"] = len(done)
        home = [row for row in rows if row.get("event") == "HOME_RESULT"]
        if home:
            navigation["home_legs"] = len(home)
            last = home[-1]
            navigation["home_reached"] = (
                last.get("result") == "HOME_REACHED" if "result" in last
                else bool(last.get("ok")))
        # A stalled station was actually recovered when a NAV_NEARBY_LEG with
        # ok=true is followed by that station's completion (STATION_DONE) or a
        # successful retry attempt — the leg journal has no ok on NAV_ATTEMPT.
        retries_ok = 0
        for row in nearby:
            if row.get("ok") is not True:
                continue
            station = row.get("station")
            if station in done:
                retries_ok += 1
        navigation["original_goal_retries_ok"] = retries_ok
    # Arrivals / failures from the leg documents when present: every leg_*.json
    # is one navigation goal actually dispatched, HOME and helpers included.
    if leg_documents is not None:
        legs = [leg for leg in leg_documents if isinstance(leg, dict)]
        navigation["total_nav_goals"] = len(legs)
        navigation["arrivals"] = sum(1 for leg in legs if leg.get("ok") is True)
        navigation["nav_failures"] = sum(1 for leg in legs if leg.get("ok") is not True)
        station_goals = [leg for leg in legs
                         if str(leg.get("to") or "").startswith("obs_")]
        if station_goals:
            navigation["station_goals"] = len(station_goals)
            navigation["station_goals_ok"] = sum(1 for leg in station_goals
                                                 if leg.get("ok") is True)
        planned = [leg.get("plan") or {} for leg in legs]
        lengths = [plan.get("path_length_m") for plan in planned
                   if _is_num(plan.get("path_length_m"))]
        navigation["available_path_length_m"] = (round(sum(lengths), 3)
                                                 if lengths else None)
        executed = [leg.get("executed_path_length_m") for leg in legs
                    if _is_num(leg.get("executed_path_length_m"))]
        if executed:
            navigation["driven_distance_m"] = round(sum(executed), 3)
        else:
            driven = 0.0
            found = False
            for leg in legs:
                path = leg.get("executed_path")
                if isinstance(path, list) and len(path) >= 2:
                    driven += _sum_path(path)
                    found = True
            navigation["driven_distance_m"] = round(driven, 3) if found else None
    if summary:
        manager = summary.get("manager") or {}
        if navigation["stations_done"] is None and isinstance(manager.get("completed"), list):
            navigation["stations_done"] = len(manager["completed"])
        home_leg = summary.get("home_leg") or {}
        if home_leg and navigation["home_reached"] is None:
            navigation["home_legs"] = 1
            navigation["home_reached"] = bool(home_leg.get("ok"))
    return navigation


def observation_metrics(observations, backup_documents, manager_rows,
                         stage_text=""):
    """Derive the observation block.

    `observations`     : patrol/observations.json (list)
    `backup_documents` : list of telemetry/backup_observation.json payloads
    `manager_rows`     : manager_events.jsonl rows
    `stage_text`       : launcher stage.log text (for stop/pause evidence)
    """
    rows = [row for row in (observations or []) if isinstance(row, dict)]
    backups = [row for row in (backup_documents or []) if isinstance(row, dict)]
    primary = [row for row in rows if not row.get("supplemental")]
    supplemental = [row for row in rows if row.get("supplemental")]
    metrics = {
        "primary_windows": len(primary) if observations is not None else None,
        "backup_windows": len(supplemental) if observations is not None else None,
        "backup_moves": None,
        "newly_confirmed_slots": None,
        "still_unconfirmed_slots": None,
        "invalid_windows": None,
        "no_gain_backups": None,
        "stop_pause_interruptions": None,
        "backup_termination_reasons": {},
        "backup_trigger_reasons": {},
    }
    if observations is not None:
        metrics["invalid_windows"] = sum(
            1 for row in primary
            if row.get("ok") is not True and not row.get("paused")
            and not row.get("stopped"))
    if backups:
        used = [row for doc in backups for row in (doc.get("used") or [])]
        metrics["backup_moves"] = len(used)
        # Only receipts written by the F5 wrapper carry the explanation
        # fields.  A baseline-format receipt (an older candidate) is reported
        # as N/A for those fields rather than guessed from the unresolved list.
        explained = [doc for doc in backups
                     if doc.get("termination_reason") or doc.get("trigger_reason")]
        if explained:
            newly = set()
            remaining = set()
            no_gain = 0
            for doc in explained:
                newly.update(doc.get("newly_confirmed_slots") or [])
                remaining.update(doc.get("unresolved") or [])
                if (doc.get("used") and not (doc.get("newly_confirmed_slots") or [])
                        and doc.get("termination_reason") in
                        {"NO_GAIN", "CANDIDATES_EXHAUSTED", "BUDGET_EXHAUSTED",
                         "NAV_UNREACHABLE"}):
                    no_gain += 1
                reason = doc.get("termination_reason") or "NOT_RECORDED"
                trig = doc.get("trigger_reason") or "NOT_RECORDED"
                metrics["backup_termination_reasons"][reason] = \
                    metrics["backup_termination_reasons"].get(reason, 0) + 1
                metrics["backup_trigger_reasons"][trig] = \
                    metrics["backup_trigger_reasons"].get(trig, 0) + 1
            metrics["newly_confirmed_slots"] = len(newly)
            metrics["still_unconfirmed_slots"] = len(remaining - newly)
            metrics["no_gain_backups"] = no_gain
        else:
            metrics["backup_receipt_format"] = "BASELINE_NO_EXPLANATION_FIELDS"
    manager = [row for row in (manager_rows or []) if isinstance(row, dict)]
    if manager:
        # Operator interruptions evidenced by the engine itself: a STOP that
        # cancelled a goal, an acknowledged PAUSE (PAUSE_ACK; the PHASE row for
        # a pause carries the *previous* phase in `phase`), and a STOPPED
        # terminal state.  The launcher writes stop_requested on every
        # teardown, so the stage log is deliberately not used here.
        stops = sum(1 for row in manager
                    if row.get("event") == "NAV_CANCEL_CONFIRMED")
        pauses = sum(1 for row in manager if row.get("event") == "PAUSE_ACK")
        terminal_stop = any(row.get("event") == "MISSION_END"
                            and row.get("state") == "STOPPED" for row in manager)
        metrics["stop_pause_interruptions"] = max(stops + pauses,
                                                  1 if terminal_stop else 0)
        metrics["pauses"] = pauses
        metrics["stop_cancels"] = stops
    return metrics


def classify_outcome(manager_state, summary, home_ok, coverage):
    """One of OUTCOMES' keys, with the reason it was chosen.

    `manager_state` : COMPLETED / INCOMPLETE / ABORTED_SAFE_HOME / STOPPED / FAILED
    `home_ok`       : True / False / None
    `coverage`      : {"decided": n, "target": m} or None
    """
    state = str(manager_state or "")
    if state == "STOPPED":
        return "STOPPED", "任务被操作员 STOP 终止"
    if home_ok is False:
        return "HOME_UNREACHED", "HOME 航段失败"
    if state == "FAILED":
        return "FAILED", "引擎报告 FAILED"
    if state in {"INCOMPLETE", "ABORTED_SAFE_HOME"}:
        if coverage and coverage.get("target"):
            decided = coverage.get("decided") or 0
            if decided >= coverage["target"]:
                return "EVIDENCE_INCOMPLETE", "全部货位已判定，但有观察站被跳过"
        return "PARTIAL", "部分观察站未完成，已安全返航"
    if (state == "COMPLETED" and coverage and coverage.get("target")
            and (coverage.get("decided") or 0) < coverage["target"]):
        # COMPLETED only means every station ran and HOME was reached; it
        # never means every slot could be decided.
        return "EVIDENCE_INCOMPLETE", "任务 COMPLETED，但仍有货位未判定"
    if state == "COMPLETED":
        return "COMPLETE", "全部观察站完成并返回 HOME"
    return "FAILED", "终态缺失或不可识别"


def run_metrics(run_dir, task_id=None):
    """Read one run directory and return the full W2.69.2 metric document."""
    run = Path(run_dir)
    tasks = sorted((run / "tasks").glob("*")) if (run / "tasks").is_dir() else []
    task = (run / "tasks" / str(task_id)) if task_id else (tasks[-1] if tasks else None)
    metrics = {"run_id": run.name, "task_id": task.name if task else None,
               "source": str(run)}
    manager_rows = _read_jsonl(task / "manager/manager_events.jsonl") if task else []
    leg_documents = [json.loads(path.read_text(encoding="utf-8"))
                     for path in sorted((task / "patrol").glob("leg_*.json"))
                     if path.is_file()] if task else []
    leg_documents = [doc for doc in leg_documents if isinstance(doc, dict)]
    summary = _read_json(task / "patrol/summary.json") if task else None
    observations = _read_json(task / "patrol/observations.json") if task else None
    backup_docs = []
    for path in (task / "patrol/backup").glob("*.json") if task else []:
        doc = _read_json(path)
        if isinstance(doc, dict):
            backup_docs.append(doc)
    tail = _read_json(run / "telemetry/backup_observation.json")
    if isinstance(tail, dict) and not any(
            doc.get("station") == tail.get("station") for doc in backup_docs):
        backup_docs.append(tail)
    stage = ""
    stage_path = run.parent.parent / "logs" / run.name / "stage.log"
    try:
        stage = stage_path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        pass
    inventory = _read_json(run / "inventory.json") or {}
    coverage = inventory.get("coverage") or {}
    metrics["navigation"] = navigation_metrics(manager_rows, leg_documents, summary)
    metrics["observation"] = observation_metrics(observations, backup_docs,
                                                 manager_rows, stage)
    manager_state = (summary or {}).get("state")
    home_leg = (summary or {}).get("home_leg") or {}
    home_ok = home_leg.get("ok")
    outcome, reason = classify_outcome(
        manager_state, summary, home_ok,
        {"decided": coverage.get("decided_slots"), "target": coverage.get("target_slots")}
        if coverage else None)
    metrics["outcome"] = {"key": outcome, "label": OUTCOMES[outcome],
                          "manager_state": manager_state, "reason": reason,
                          "coverage": coverage or None}
    metrics["has_navigation_summary"] = False
    return metrics


def render_markdown(metrics, title="W2.69.2 统一任务指标"):
    """Chinese markdown section; N/A for every value the run did not record."""
    def value(item):
        if item is None:
            return "N/A"
        if isinstance(item, dict):
            return "、".join(f"{k}×{v}" for k, v in sorted(item.items())) or "N/A"
        return str(item)

    nav = metrics.get("navigation") or {}
    obs = metrics.get("observation") or {}
    outcome = metrics.get("outcome") or {}
    lines = [f"## {title}", "",
             f"- 结论分类：**{outcome.get('label', 'N/A')}**（{outcome.get('reason', '')}）",
             f"- Mission Manager 终态：`{outcome.get('manager_state')}`", "",
             "### 导航", "", "| 指标 | 值 |", "|---|---:|"]
    for label, key in (("导航目标总数（含 HOME/辅助）", "total_nav_goals"),
                       ("观察站导航目标", "station_goals"),
                       ("观察站导航成功", "station_goals_ok"),
                       ("成功到达航段", "arrivals"),
                       ("失败航段", "nav_failures"),
                       ("Progress Checker 停滞", "progress_stalls"),
                       ("恢复点搜索次数", "recovery_searches"),
                       ("近旁通道恢复成功", "nearby_recoveries_ok"),
                       ("近旁通道恢复失败", "nearby_recoveries_failed"),
                       ("恢复次数耗尽", "recovery_exhausted"),
                       ("原目标重试成功", "original_goal_retries_ok"),
                       ("HOME 航段", "home_legs"),
                       ("HOME 到达", "home_reached"),
                       ("完成观察站", "stations_done"),
                       ("跳过观察站", "stations_skipped"),
                       ("可用路径总长 (m)", "available_path_length_m"),
                       ("实际行驶距离 (m)", "driven_distance_m")):
        lines.append(f"| {label} | {value(nav.get(key))} |")
    lines += ["", "### 观测", "", "| 指标 | 值 |", "|---|---:|"]
    for label, key in (("主观察窗", "primary_windows"),
                       ("备用观察窗", "backup_windows"),
                       ("备用移动次数", "backup_moves"),
                       ("新确认货位", "newly_confirmed_slots"),
                       ("仍未确认货位", "still_unconfirmed_slots"),
                       ("无效观察次数", "invalid_windows"),
                       ("无增益备用次数", "no_gain_backups"),
                       ("STOP/PAUSE 中断", "stop_pause_interruptions")):
        lines.append(f"| {label} | {value(obs.get(key))} |")
    lines += ["", f"- 备用终止原因：{value(obs.get('backup_termination_reasons'))}",
              f"- 备用触发原因：{value(obs.get('backup_trigger_reasons'))}", "",
              "> `COMPLETED` 只表示全部观察站执行完并返回 HOME，**不等于**巡检完整：",
              "> 仍需结合“仍未确认货位”和结论分类判断。缺失的数据一律显示 N/A，不估算。", ""]
    return "\n".join(lines)


def attach(documents, metrics):
    """Return a copy of `documents` with the unified metrics section added."""
    import copy
    result = copy.deepcopy(documents)
    nav = result.setdefault("navigation_summary.json", {})
    if isinstance(nav, dict):
        nav["w2692_metrics"] = metrics
    result["w2692_metrics.md"] = render_markdown(metrics)
    return result
