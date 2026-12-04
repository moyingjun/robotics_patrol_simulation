"""Task-scoped observations and factual reports. No ROS imports or motion effects."""
from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
from itertools import islice
import os
import json
import math
from pathlib import Path
import re
from threading import RLock
from time import monotonic, sleep
from uuid import uuid4


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    temporary = path.with_name("." + path.name + "." + uuid4().hex + ".tmp")
    try:
        temporary.write_text(text, encoding="utf-8")
        # Verify serialization before publishing the file that readers consume.
        if json.loads(temporary.read_text(encoding="utf-8")) != value:
            raise ValueError("evidence serialization mismatch")
        deadline = monotonic() + .5
        while True:
            try:
                temporary.replace(path)
                break
            except PermissionError:
                # Windows can briefly deny replacement while another atomic
                # writer or reader releases a file handle. Linux failures propagate.
                if os.name != "nt" or monotonic() >= deadline:
                    raise
                sleep(.005)
    finally:
        temporary.unlink(missing_ok=True)


def task_root(run, task_id):
    if not isinstance(task_id, str) or not re.fullmatch(r"[a-f0-9]{32}", task_id):
        raise ValueError("invalid task identity")
    return Path(run) / "tasks" / task_id


class RecordTail:
    """Read only appended complete JSONL rows; retain incomplete UTF-8 tails.

    Replacement/truncation resets the cache. A 64-byte boundary guard also
    detects truncate-and-regrow on the same inode between polls. Cached rows
    are copies at the public boundary, so slot filtering cannot corrupt them.
    """
    def __init__(self, path, limit=20000):
        self.path = Path(path)
        self.lock = RLock()
        self.rows = deque(maxlen=limit)
        self.identity = None
        self.offset = 0
        self.pending = b""
        self.guard = b""
        self.bytes_read = 0
        self.invalid_rows = 0

    def snapshot(self, limit=None):
        if limit is not None and (type(limit) is not int or limit < 0):
            raise ValueError("tail limit must be a nonnegative integer")
        with self.lock:
            try:
                with self.path.open("rb") as stream:
                    stat = os.fstat(stream.fileno())
                    identity = (stat.st_dev, stat.st_ino)
                    stream.seek(max(0, self.offset - len(self.guard)))
                    boundary = stream.read(len(self.guard))
                    if identity != self.identity or stat.st_size < self.offset or boundary != self.guard:
                        self.rows.clear()
                        self.offset, self.pending, self.guard = 0, b"", b""
                        self.identity = identity
                    stream.seek(self.offset)
                    while True:
                        chunk = stream.read(1 << 20)
                        if not chunk:
                            break
                        self.bytes_read += len(chunk)
                        self.offset += len(chunk)
                        lines = (self.pending + chunk).split(b"\n")
                        self.pending = lines.pop()
                        for line in lines:
                            try:
                                row = json.loads(line)
                                if not isinstance(row, dict):
                                    raise ValueError("frame must be an object")
                                self.rows.append(row)
                            except (ValueError, UnicodeError):
                                self.invalid_rows += 1
                    stream.seek(max(0, self.offset - 64))
                    self.guard = stream.read(self.offset - stream.tell())
            except FileNotFoundError:
                self.rows.clear()
                self.identity = None
                self.offset, self.pending, self.guard = 0, b"", b""
            if limit is None:
                return deepcopy(list(self.rows))
            return deepcopy(list(reversed(list(islice(reversed(self.rows), limit)))))


def select_window(rows, station, slots, start, end):
    """Keep the established image-time TF, pose and slot acceptance bounds."""
    # 用图像时刻的 TF、位置、朝向和时间窗筛帧，避免移动途中观察混入站点结果。
    frames, stamps = [], set()
    finite = lambda value: type(value) in (int, float) and math.isfinite(value)
    try:
        anchor = station["map"]
        if (not isinstance(anchor, (list, tuple)) or len(anchor) != 2
                or not all(finite(value) for value in (*anchor, station["yaw"], start, end))
                or start > end):
            return []
    except (KeyError, TypeError):
        return []
    for original in rows:
        try:
            stamp = original["sim_stamp"]
            pose = original["tf"]["map"]
            if (not all(finite(value) for value in (stamp, pose["x"], pose["y"], pose["yaw"]))
                    or not start <= stamp <= end or stamp in stamps or original["tf"]["ok"] is not True):
                continue
            if (math.dist([pose["x"], pose["y"]], station["map"]) > .15
                    or abs((pose["yaw"] - station["yaw"] + math.pi) % (2*math.pi) - math.pi) > .18):
                continue
            frame = deepcopy(original)
            for key in ("decidable_slots", "slot_visibility", "slot_rois"):
                frame[key] = {sid: value for sid, value in frame[key].items() if sid in slots}
            frame["markers"] = [m for m in frame["markers"] if m.get("observed_slot") in slots]
            frame["detections"] = [d for d in frame["detections"] if d.get("slot_id") in slots]
            if frame["decidable_slots"]:
                stamps.add(stamp)
                frames.append(frame)
        except (KeyError, TypeError, ValueError, AttributeError):
            continue
    return frames


def bind_inventory(run, task_id, mode, inventory, windows, target_slots):
    """Enrich the existing ArUco aggregator; never infer inventory from scene bins."""
    root = task_root(run, task_id)
    result = deepcopy(inventory)
    result.update({"schema": "w26717.observed_inventory.v1", "run_id": Path(run).name,
        "task_id": task_id, "mode": mode, "source": "LIVE_ARUCO", "confidence": None,
        "recognition_method": "ArUco markers with image-time TF and slot attribution",
        "target_slots": sorted(set(target_slots)),
        "evidence_path": str((root / "patrol/accepted_frames.jsonl").relative_to(run))})
    # 只按已接收的图像证据记录观察站归属。
    observed_stations = {}
    for name, frames in windows.items():
        for frame in frames:
            for sid, accepted in frame.get("decidable_slots", {}).items():
                if accepted:
                    observed_stations.setdefault(sid, set()).add(name)
    for row in result.get("slots", []):
        row["stations"] = sorted(observed_stations.get(row["slot_id"], []))
        row["confidence"] = None
        row["observation_source"] = "LIVE_ARUCO" if row["stations"] else "NOT_OBSERVED"
        # sku_id is an identity lookup AFTER marker observation; never a scene assignment.
        row["sku_source"] = "MARKER_ID_CATALOG_LOOKUP" if row.get("object_id") else None
    slots = result.get("slots", [])
    targets = set(target_slots)
    scoped = [s for s in slots if s["slot_id"] in targets]
    result["coverage"] = {"target_slots": len(targets),
        "observed_slots": sum(bool(s.get("stations")) for s in scoped),
        "decided_slots": sum(s.get("state") in ("OCCUPIED", "EMPTY") for s in scoped),
        "unknown_slots": len(targets) - sum(s.get("state") in ("OCCUPIED", "EMPTY") for s in scoped)}
    atomic_json(root / "inventory.json", result)
    atomic_json(Path(run) / "inventory.json", result)
    return result


def save_report(run, task_id, mode, state, goals, legs, observations, *, error=None,
                return_home=False, source="LIVE"):
    root = task_root(run, task_id)
    inventory = {}
    try:
        inventory = json.loads((root / "inventory.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    if inventory.get("run_id") != Path(run).name or inventory.get("task_id") != task_id:
        inventory = {}
    report = {"schema": "w26717.task_report.v1", "run_id": Path(run).name, "task_id": task_id,
        "mode": mode, "state": state, "source": source,
        "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "error": error, "goals": deepcopy(goals), "return_home": return_home,
        "navigation": {"requested_visits": len(goals), "legs": deepcopy(legs),
                       "arrived_legs": sum(bool(r.get("ok")) for r in legs)},
        "observation": {"windows": deepcopy(observations),
            "completed_windows": sum(r.get("ok") is True for r in observations),
            "attempted_windows": len(observations), "coverage": inventory.get("coverage"),
            "marker_detection_rate": None, "slot_state_accuracy": None, "confidence": None},
        "inventory": inventory or None,
        "validation": {"ground_truth_accuracy": "NOT_SCORED",
            "recognition": "ARUCO_RULE_DETECTION", "source": source,
            "notes": ["到站、采集窗口完成、货位状态可判定分别统计。",
                      "UNKNOWN / NOT_DETECTED 不算识别成功；没有标记不能推断为空。",
                      "标记检出率与状态准确率需要单独对照真值，本报告不虚构百分比。"]}}
    report_path = root / "report.json"
    if report_path.exists():
        # A completed task's result is immutable, including across host restarts.
        existing = json.loads(report_path.read_text(encoding="utf-8"))
        if existing.get("run_id") != Path(run).name or existing.get("task_id") != task_id:
            raise ValueError("report identity mismatch")
        return existing
    lines = ["# 任务事实报告", "", f"- 数据源：{source}", f"- Run：{Path(run).name}",
             f"- 任务：{task_id}", f"- 模式：{mode}", f"- 结束状态：{state}",
             f"- 生成时间：{report['generated_at']}",
             f"- 已到达航段：{report['navigation']['arrived_legs']} / 已记录 {len(legs)}",
             f"- 采集窗口完整：{report['observation']['completed_windows']} / {len(observations)}", ""]
    if error:
        lines += [f"任务错误：{error}", ""]
    if inventory:
        lines += ["| 货位 | 观测状态 | 观测货箱 | 标记 | 实测箱体颜色 | 最后可判定仿真时间 | 未知原因 |", "|---|---|---|---|---|---|---|"]
        for row in inventory.get("slots", []):
            cells = [row.get(k) for k in ("slot_id", "state", "object_id", "marker_id", "last_decidable_sim", "unknown_reason")]
            color = (row.get("verification_w268") or {}).get("color")
            cells.insert(4, {"blue":"蓝色","yellow":"黄色","purple":"紫色","green":"绿色"}.get(color))
            lines.append("| " + " | ".join(str(v if v is not None else "—").replace("|", "\\|").replace("\n", " ") for v in cells) + " |")
        lines += ["", f"帧证据：{inventory.get('evidence_path')}"]
    else:
        lines += ["本任务没有已提交的实际观测台账；导航到达不代表完成识别。"]
    lines += ["", "GT 精度：未评分。标记检出率与货位状态准确率：未对照评分。", *report["validation"]["notes"], ""]
    root.mkdir(parents=True, exist_ok=True)
    md = root / (".report." + uuid4().hex + ".tmp")
    md.write_text("\n".join(lines), encoding="utf-8")
    md.replace(root / "report.md")
    atomic_json(report_path, report)
    return report


def list_reports(run):
    reports = []
    for root in (Path(run) / "tasks").glob("*"):
        def bound_report(name):
            try:
                data = json.loads((root / name).read_text(encoding="utf-8"))
                if (data["run_id"] == Path(run).name
                        and task_root(run, data["task_id"]) == root):
                    return data
            except (OSError, ValueError, KeyError, TypeError):
                pass
            return {}

        report = bound_report("report.json")
        brief = bound_report("acceptance_brief.json")
        if not report and not brief:
            continue
        detailed_available = bool(report)
        if not report:
            report = {**brief, "mode": "PATROL", "source": "LIVE", "state": brief["task_state"]}
        row = {key: report.get(key) for key in
               ("task_id", "run_id", "mode", "state", "source", "generated_at", "error", "observation")}
        row.update(brief_available=bool(brief), detailed_available=detailed_available,
                   report_error=brief.get("report_error"))
        reports.append(row)
    return sorted(reports, key=lambda row: row.get("generated_at") or "", reverse=True)
