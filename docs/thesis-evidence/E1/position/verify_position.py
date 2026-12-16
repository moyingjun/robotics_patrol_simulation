#!/usr/bin/env python3
"""复算表5-4和图5-2。Python 3.9+，仅用标准库。

用法：
  python verify_position.py E1/task/engine_summary.json E1/position/estimates.csv E1/position/ground_truth.csv
支持公开版最小 JSONL / CSV，也可以读取本机对应的完整遥测 JSONL。
三个文件必须来自同一次运行。真值未转换时才使用本脚本的 +2.60 m 平移。
CSV位姿列 stamp_ns,x,y（或 stamp_s,x,y）；CSV真值列 stamp_s,x,y 或 sec,nsec,x,y。
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

OFFSET_X = 2.60
MAX_INTERVAL_S = 0.040

def rows(path):
    with open(path, encoding="utf-8-sig", newline="") as handle:
        if str(path).lower().endswith(".csv"):
            yield from csv.DictReader(handle)
        else:
            for line in handle:
                if line.strip():
                    yield json.loads(line)

def ns(value):
    return int(value) * 1e-9

def stamp(row):
    s = row.get("stamp", row)
    for k in ("stamp_s", "sim_s", "t_sim", "time_s", "t_s", "sim_stamp", "t"):
        if k in s:
            return float(s[k])
    if "stamp_ns" in s:
        return ns(s["stamp_ns"])
    return float(s["sec"]) + float(s["nsec"]) / 1e9

def xy(row):
    p = row.get("xyz", row.get("xy", row))
    if isinstance(p, dict):
        return float(p["x"]), float(p["y"])
    return float(p[0]), float(p[1])

def rmse(samples):
    return math.sqrt(sum(e * e for e in samples) / len(samples)) if samples else None

def pct(samples, percent):
    s = sorted(samples)
    index = percent * (len(s) - 1)
    low = math.floor(index)
    high = math.ceil(index)
    return s[low] + (s[high] - s[low]) * (index - low)

def check_id(row, want):
    if row.get("run_id") is not None and row["run_id"] != want:
        raise ValueError("记录与任务的运行编号不符")

def run(summary_path, pose_path, gt_path):
    a = json.loads(Path(summary_path).read_text(encoding="utf-8-sig"))
    r = a["run_id"]
    start, end = a["started_sim"], a["ended_sim"]
    raw = inside = 0
    lookup = {}
    for entry in rows(pose_path):
        if "event" in entry and entry["event"] != "proof":
            continue
        p = entry.get("pose", entry)
        if not p:
            continue
        check_id(entry, r)
        t = stamp(p)
        raw += 1
        if start <= t <= end:
            lookup[t] = xy(p)
            inside += 1
    gt = []
    for point in rows(gt_path):
        check_id(point, r)
        x, y = xy(point)
        gt.append((stamp(point), x + OFFSET_X, y))
    gt.sort()
    times = [p[0] for p in gt]
    if len(times) < 2 or any(a >= b for a,b in zip(times, times[1:])):
        raise ValueError("真值时间戳须严格递增")
    results = []
    for t, (x, y) in sorted(lookup.items()):
        i = bisect.bisect_left(times, t)
        if i == 0 or i == len(times):
            continue
        ta, xa, ya = gt[i-1]
        tb, xb, yb = gt[i]
        dt = tb - ta
        if not 0 < dt <= MAX_INTERVAL_S:
            continue
        z = (t-ta)/dt
        e = math.hypot(x - (xa+(xb-xa)*z), y - (ya+(yb-ya)*z))
        tx, px, py = min((gt[i], gt[i-1]), key=lambda pt: abs(pt[0]-t))
        results.append((t,e,dt,abs(tx-t),math.hypot(x-px,y-py)))
    if not results:
        raise ValueError("任务期间无可配对位置记录")
    err = [p[1] for p in results]
    peak = max(results, key=lambda p: p[1])
    result = {
        "run_id": r, "task_id": a["task_id"], "sim_start_s": start,
        "sim_end_s": end, "gt_count": len(times),
        "gt_in_task_count": sum(start <= t <= end for t in times),
        "pose_count": raw, "pose_in_task_count": inside,
        "pose_deduplicated_count": len(lookup), "paired_count": len(err),
        "bracketing_gt_max_gap_ms": 1000*max(p[2] for p in results),
        "mean_mm": 1000*sum(err)/len(err),
        "rmse_mm": 1000*rmse(err),
        "p95_mm": 1000*pct(err,.95),
        "max_mm": 1000*peak[1], "max_at_s_since_start": peak[0]-start,
        "nearest_max_time_diff_ms": 1000*max(p[3] for p in results),
        "nearest_rmse_mm": 1000*rmse([p[4] for p in results]),
        "windows": {}
    }
    windows = [(s["station"], s["window"]["t0_sim"], s["window"]["t1_sim"]) for s in a["stations"]]
    for name, l, u in windows:
        use = [e for t,e,*other in results if l <= t < u]
        result["windows"][name] = {"count": len(use), "rmse_mm": 1000*rmse(use)}
    outside = [e for t,e,*other in results if not any(l <= t < u for _,l,u in windows)]
    result["windows"]["outside"] = {"count": len(outside), "rmse_mm": 1000*rmse(outside)}
    print(json.dumps(result, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("engine_summary")
    p.add_argument("pose")
    p.add_argument("ground_truth")
    n = p.parse_args()
    run(n.engine_summary, n.pose, n.ground_truth)
