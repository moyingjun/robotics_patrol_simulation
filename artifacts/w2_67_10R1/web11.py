"""Compatibility overlay for the existing AI_MISSION API."""
import runpy

from runtime11 import W10
from mission10 import MissionService, read, write_record

prepare = MissionService.prepare
status = MissionService.status


def prepare_with_source(self, body):
    item = prepare(self, body)
    if body.get("parser") == "MODEL" and item["parser"] == "RULES":
        path = self.ticket(item["mission_id"]) / "mission.json"
        stored = read(path)
        stored["parser"] = "RULE_FALLBACK"
        write_record(path, stored)
        item["parser"] = stored["parser"]
    return item


def status_with_targets(self, mid=None):
    item = status(self, mid)
    if mid is None: return item
    result = item.get("result") or {}
    completed = set(result.get("completed_targets") or item.get("completed_targets") or ())
    failed = set(result.get("failed_targets") or ())
    deferred = set(item.get("deferred_targets") or ())
    removed = set(item.get("removed_targets") or ())
    remaining = set(item.get("selected_targets") or ()) - completed - failed
    stopped = item.get("status") == "STOPPED"
    item["target_states"] = {"completed": sorted(completed), "failed": sorted(failed),
                             "skipped": sorted(deferred), "cancelled": sorted(removed | (remaining if stopped else set())),
                             "pending": sorted(remaining if not stopped else set())}
    return item


MissionService.prepare = prepare_with_source
MissionService.status = status_with_targets
runpy.run_path(str(W10 / "web10.py"), run_name="__main__")
