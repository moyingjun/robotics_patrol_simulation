"""Read committed task inventory and its saved station photographs."""
from hashlib import sha256
import json
import re

from backend.round_session import read


def _windows(root):
    try:
        entries = json.loads((root / "patrol/observations.json").read_text(encoding="utf-8"))
        return entries if isinstance(entries, list) else []
    except (OSError, ValueError):
        return []


# 台账从指定任务的观测窗与库存文件组装，证据查询按运行和任务隔离。
def ledger(archive, task):
    root = archive / "tasks" / task
    inventory = read(root / "inventory.json")
    identity = {"run_id": archive.name, "task_id": task}
    result = {**identity, "source": inventory.get("source"), "slots": []}
    photos = {}
    if (inventory.get("run_id"), inventory.get("task_id")) != (archive.name, task):
        return result, photos
    windows = _windows(root)
    directory = (root / "patrol/raw").resolve()
    for entry in inventory.get("slots", []):
        slot = entry["slot_id"]
        stations = entry.get("stations", [])
        time = entry.get("last_decidable_sim") if stations else None
        verification = entry.get("verification_w268") or {}
        row = {"slot_id": slot, "status": entry.get("state"),
               "reason": entry.get("unknown_reason"),
               "recognition": {"object_id": entry.get("object_id"), "sku_id": entry.get("sku_id")},
               "verification": verification, "color": verification.get("color"),
               "observation": {"stations": stations, "sim_time_s": time} if stations else None,
               "photo": None}
        # A station photo documents the viewing window that contributed to the
        # inventory. Keep its scope distinct from the last decidable frame.
        for window in reversed(windows):
            if (not window.get("ok") or window.get("paused") or window.get("stopped")
                    or window.get("station") not in stations or slot not in window.get("target_slots", [])):
                continue
            for name in window.get("raw_files", []):
                if not re.fullmatch(rf"{task}_[A-Za-z0-9_]+\.jpg", name):
                    continue
                path = (directory / name).resolve()
                if path.parent != directory or not path.is_relative_to(root.resolve()) or not path.is_file():
                    continue
                capture = sha256(f"{task}:{slot}:{name}".encode()).hexdigest()[:24]
                row["photo"] = {"capture_id": capture, "station_id": window["station"],
                                "window_start_sim_s": window.get("t0_sim")}
                photos[(slot, capture)] = path
                break
            if row["photo"]:
                break
        result["slots"].append(row)
    result["slots"].sort(key=lambda row: (row["observation"] or {}).get("sim_time_s") or -1, reverse=True)
    return result, photos

