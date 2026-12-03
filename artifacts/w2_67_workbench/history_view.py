"""Read the existing result archive without bringing a robot runtime online."""
from datetime import datetime, timezone
import json
import re

from runtime12 import HERE

ROOTS = (HERE / "missions", HERE.parent / "w2_67_integrated_candidate/missions")
FINAL = {"COMPLETED", "FAILED", "STOPPED", "REPLAN_REQUIRED"}


def read(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def records(mission_id=None):
    if mission_id:
        if not re.fullmatch(r"[a-f0-9]{32}", mission_id):
            return None
        for root in ROOTS:
            folder = root / mission_id
            mission, outcome = read(folder / "mission.json"), read(folder / "outcome.json")
            if mission and outcome and outcome.get("status") in FINAL and mission.get("status") == outcome["status"]:
                return {"summary": summary(mission, outcome, folder),
                        "results": outcome.get("target_slot_results", []),
                        "failed": outcome.get("failed_targets", [])}
        return None
    paths = sorted((p for root in ROOTS for p in root.glob("*/outcome.json")),
                   key=lambda p: p.stat().st_mtime, reverse=True)
    items = []
    for path in paths:
        if len(items) >= 30:
            break
        view = records(path.parent.name)
        if view:
            items.append(view["summary"])
    return {"items": items}


def summary(mission, outcome, folder):
    report = outcome.get("w260") or {}
    return {
        "mission_id": mission["mission_id"], "run_id": mission["run_id"],
        "instruction": mission["instruction"], "status": outcome["status"],
        "completed": len(outcome.get("completed_targets", [])), "total": len(mission.get("selected_targets", [])),
        "targets": mission.get("selected_targets", []),
        "home": bool((report.get("manager") or {}).get("safe_home")),
        "ended_at": report.get("ended_at") or datetime.fromtimestamp(
            (folder / "outcome.json").stat().st_mtime, timezone.utc).isoformat(),
    }
