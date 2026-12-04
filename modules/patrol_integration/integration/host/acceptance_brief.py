"""Generate task acceptance receipts from identity-bound, persisted evidence."""
import json
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

WRONG = {"WRONG_RACK", "WRONG_SLOT", "WRONG_COLOR", "QR_ARUCO_CONFLICT",
         "DUPLICATE_QR", "QR_AMBIGUOUS", "DUPLICATE_MARKER", "MARKER_CONFLICT"}
LABELS = {"correct": "正确", "wrong": "错误", "abnormal": "待复核",
          "empty": "空置", "unobserved": "未观测"}


TASK = {"COMPLETED": "正常完成", "INCOMPLETE": "部分完成", "FAILED": "失败",
        "STOPPED": "已停止", "ABORTED_SAFE_HOME": "巡检中止，已安全返航"}
HOME = {"HOME_REACHED": "导航返航成功", "HOME_UNREACHED": "未到达 HOME",
        "UNCONFIRMED": "无返航确认"}
SAFETY = {"RESTFUL_WITHOUT_OWNER": "已确认停稳并释放控制权",
          "STOPPED_SETTLED": "STOP 已确认，机器人已物理停稳",
          "STOP_FAILED": "STOP 失败", "STOP_OR_SETTLE_UNCONFIRMED": "STOP 或物理停稳未经确认",
          "CONFIRMED": "归档 STOP 和物理停稳已确认",
          "FAILED": "归档 STOP 失败", "MISSING": "缺少归档停稳证据"}


def read(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def write(path, content):
    temporary = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
    temporary.write_text(content, encoding="utf-8")
    temporary.replace(path)


# 简报按观测证据和异常标记分组，保留未观测与待复核的差别。
def category(row):
    check = row.get("verification_w268") or {}
    flags = set(check.get("flags", ()))
    if flags & WRONG:
        return "wrong"
    if flags:
        return "abnormal"
    if row.get("state") == "EMPTY" and row.get("stations"):
        return "empty"
    if row.get("state") == "OCCUPIED" and row.get("stations"):
        return "correct" if check.get("state") == "MATCHED" else "abnormal"
    reason = row.get("unknown_reason")
    if reason in {"CONTRADICTORY_MARKERS", "MULTIPLE_OBJECTS", "WRONG_SLOT_PLACARD"}:
        return "wrong"
    return "abnormal" if reason and reason != "NOT_OBSERVED" else "unobserved"


def brief(run, root, safety, report_error=None, *, output=None,
          fallback_state=None, fallback_stations=None):
    def bound(name):
        data = read(root / name)
        return data if (data.get("run_id"), data.get("task_id")) == (run.name, root.name) else {}

    report = bound("report.json")
    inventory = bound("inventory.json")
    engine = bound("engine_summary.json")
    if not (report or engine or report_error):
        raise ValueError("任务没有绑定的已落盘终态")
    stations = engine.get("stations") or []
    reached = {row["station"] for row in stations if row.get("arrival_pose")}
    # A resumed HOME leg may no longer contain station logs in its own summary.
    for leg in (root / "patrol").glob("leg_*.json"):
        row = read(leg)
        if row.get("ok") is True and row.get("to") in {"obs_A1", "obs_A2", "obs_B1", "obs_B2"}:
            reached.add(row["to"])
    rows = {row["slot_id"]: row for row in inventory.get("slots", [])}
    slots = {sid: category(rows.get(sid, {}))
             for rack in ("A1", "A2", "B1", "B2")
             for sid in (f"{rack}-L{level}-C{column}"
                         for level in (1, 2) for column in (1, 2))}
    counts = Counter(slots.values())
    skipped = {row["station"]: ((row.get("manager") or {}).get("last_fault") or {}).get("reason")
               or "未到达" for row in stations if row["station"] not in reached}
    if not stations and isinstance(fallback_stations, dict):
        skipped.update({name: phase for name, phase in fallback_stations.items() if name not in reached})
    home = engine.get("home_leg") or {}
    result = {"run_id": run.name, "task_id": root.name,
              "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
              "task_state": fallback_state or engine.get("state") or report.get("state") or "FAILED",
              "report_status": "FAILED" if report_error else "GENERATED",
              "report_error": report_error, "counts": {key: counts[key] for key in LABELS},
              "slots": slots, "arrived": sorted(reached), "skipped": skipped,
              "home": home.get("result", "UNCONFIRMED"), "safety": safety}
    lines = ["# 巡检验收简报", "", f"- 运行编号：{run.name}", f"- 任务编号：{root.name}",
             f"- 任务终态：{TASK.get(result['task_state'], result['task_state'])}（{result['task_state']}）",
             f"- 完整报告：{'生成失败，保留原始记录' if report_error else '已生成'}",
             f"- 到达观察点：{len(reached)}（{'、'.join(sorted(reached)) or '无'}）",
             f"- 跳过观察点：{'、'.join(f'{key}（{value}）' for key, value in skipped.items()) or '无'}",
             f"- HOME：{HOME.get(result['home'], result['home'])}（{result['home']}）",
             f"- 安全收尾：{SAFETY.get(safety, safety)}",
             "", "| 货位分类 | 数量 |", "|---|---:|"]
    lines.extend(f"| {label} | {counts[key]} |" for key, label in LABELS.items())
    if report_error:
        lines.extend(["", f"报告错误：{report_error}"])
    output = output or root
    output.mkdir(parents=True, exist_ok=True)
    write(output / "acceptance_brief.md", "\n".join(lines) + "\n")
    write(output / "acceptance_brief.json", json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    return result

