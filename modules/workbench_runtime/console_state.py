"""Bounded read-only presentation of the current pilot and recovery evidence."""
import json
from functools import lru_cache
from math import ceil

from runtime12 import HERE, runtime10
from planner10 import read

RECOVERY = {
    "active_viewpoint_invalidated", "cancel_requested", "cancel_ack", "action_terminal",
    "STOPPED_SETTLED", "viewpoints_regenerated", "replacement_selected", "action_accepted",
    "regeneration_denied", "fail_closed_r3_stop",
}


def recent(path, limit=240000):
    if not path.is_file():
        return []
    rows = []
    with path.open("rb") as source:
        source.seek(0, 2)
        offset = max(0, source.tell()-limit)
        source.seek(offset)
        if offset:
            source.readline()
        for line in source:
            if not line.endswith(b"\n"):
                break
            try:
                rows.append(json.loads(line))
            except (ValueError, UnicodeError):
                continue
    return rows


def trajectory(path, start, end):
    if not path.is_file() or start is None or end is None or start > end:
        return []
    points = []
    sample = start
    step = max(.4, ceil(end - start) / 240)
    with path.open("rb") as source:
        for line in source:
            if not line.endswith(b"\n"):
                break
            row = json.loads(line)
            stamp = row["t_sim"]
            if stamp > end:
                break
            if stamp >= sample:
                point = row["map"]
                points.append([point["x"], point["y"]])
                sample = stamp + step
    return points


archived_trajectory = lru_cache(maxsize=48)(trajectory)


def compact(item, ticket):
    folder = ticket / "results"
    events = recent(folder / "viewpoint-events.jsonl") + recent(ticket / "adaptive.jsonl")
    events.sort(key=lambda row: row["monotonic"])
    stream = [row for row in events if row["event"] in RECOVERY][-20:]
    replacement = next((row for row in reversed(events) if row["event"] == "replacement_selected"), None)
    path = next((row for row in reversed(events) if row["event"] == "actual_nav2_path" and
                 (not replacement or row.get("candidate") == replacement["replacement"]["name"])), None)
    active = read(folder / "viewpoint-active.json", {})
    verified = set((item.get("result") or {}).get("completed_targets") or item["completed_targets"])
    for window in folder.glob("patrol/verified_*.json"):
        verified.update(read(window, {}).keys())
    targets = set(item["selected_targets"])
    store = runtime10.DATA / item["run_id"]
    if not store.is_dir():
        store = HERE / "runtime-data" / item["run_id"]
    archived = (item.get("result") or {}).get("w260") or {}
    progress = item.get("progress") or {}
    start = archived.get("started_sim", progress.get("started_sim"))
    end = archived.get("ended_sim", progress.get("sim_now"))
    get_trace = archived_trajectory if archived else trajectory
    path_points = path["points"] if path else replacement["path"] if replacement else []
    return {"current": active, "timeline": stream, "replacement": replacement,
            "nav_path": path_points[::max(1,len(path_points)//100)],
            "trajectory": get_trace(store/"amcl_path.jsonl",start,end),
            "completed": sorted(verified & targets), "remaining": sorted(targets - verified),
            "home": archived.get("manager", {}).get("safe_home")}


def frontier_status():
    latest = HERE / "exploration/latest"
    if not latest.is_file():
        return "本轮探索未运行"
    run = HERE / "exploration" / latest.read_text(encoding="utf-8").strip()
    rows = recent(run / "exploration-events.jsonl", limit=40000)
    done = next((row for row in reversed(rows) if row["event"] == "exploration_complete"), None)
    if done:
        home = "，已返回 HOME" if done["home_return"] else "，返航未完成"
        return f"到达 {done['frontier_arrivals']} 个前沿，已知 {done['map']['known']} 格" + home
    if (run / "release.json").is_file():
        return "探索运行已结束，现场结果不完整"
    return "独立 SLAM 运行中"
