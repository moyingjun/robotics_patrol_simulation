"""Execute the signed viewpoint route using the existing W2.60 and R3 lifecycle."""
import json
import os
from pathlib import Path
import sys
from time import monotonic, sleep

from runtime12 import HERE, runtime10
from planner import Catalog, mission10, Pose
from planning import PlanningError
from target_monitor import InvalidationMonitor

FrozenWatch = mission10.ExecutionWatch


class ActualWatch(FrozenWatch):
    def __init__(self, service, ticket, item):
        super().__init__(service, ticket, item)
        self.paths_seen = set()

    def __enter__(self):
        latch = self.service.run / "control/stop_state.json"
        for attempt in range(3):
            if latch.is_file():
                raise PlanningError("正式运行已请求 STOP。")
            try:
                super().__enter__()
            except PlanningError as error:
                self.event("pre_dispatch_map_unavailable", attempt=attempt+1, error=str(error))
                if attempt == 2:
                    raise
                sleep(.25)
            else:
                break
        if self.version != self.item["map_version"] or latch.is_file():
            self.__exit__(None, None, None)
            raise PlanningError("派发前的地图版本或 STOP 状态已变化。")
        self.targets = InvalidationMonitor(self.node, self.ticket / "results", self.service.run.name,
                                           self.item["plan_hash"], self.event, mission10.read)
        return self

    def inspect_costmap(self, target, now):
        marker = mission10.read(self.ticket / "results/viewpoint-active.json", {})
        if not marker.get("in_flight"):
            if target == "HOME":
                return super().inspect_costmap(target, now)
            return
        pose = Pose(*marker["map"], marker["yaw"])
        self.stations[marker["station"]] = pose
        if self.path and self.path[0] == "map":
            points = self.path[1]
            if points and (abs(points[-1][0] - pose.x) ** 2 + abs(points[-1][1] - pose.y) ** 2) ** .5 < .30:
                key = (marker["dispatch"], tuple(points))
                if key not in self.paths_seen:
                    self.paths_seen.add(key)
                    self.event("actual_nav2_path", dispatch=marker["dispatch"], uuid=marker.get("action_uuid"),
                               candidate=marker["candidate"], points=points)


mission10.ExecutionWatch = ActualWatch


def stop_after_worker_loss(service, result, reason):
    result["worker_fault"] = reason
    latch = service.run / "control/stop_state.json"
    if not latch.is_file():
        try:
            mission10.stop_formal(service.run)
        except (OSError, ValueError) as error:
            result["worker_fault_stop_error"] = str(error)
    if latch.is_file():
        result["stop"] = service.stop_evidence(latch)


def execute(service, ticket, item):
    result = {"source": "ARCHIVE", "mission_id": ticket.name, "run_id": service.run.name,
              "map_version": item["map_version"], "plan_hash": item["plan_hash"], "target_slot_results": [],
              "completed_targets": list(item["completed_targets"]), "failed_targets": []}
    planned = set(item["selected_targets"])
    try:
        catalog = Catalog(service.run)
        route = {**catalog.route, "description": "Dynamic views generated from shelf geometry and live Nav2",
                 "stations": item["target_observation_poses"]}
        mission10.write_record(ticket / "route.json", route)
        env = {**os.environ, "CLOSEOUT_FORMAL_RUN": str(service.run), "W266_RUN_TOKEN": service.run.name,
               "W260_RUN_TOKEN": service.run.name,
               "CLOSEOUT_MOTION_MODE": item["navigation_authority"].get("motion_mode", "AI_MISSION"),
               "W211_MISSION": str(ticket / "mission.json")}
        command = [sys.executable, "-B", str(HERE / "patrol_entry.py"),
                   "--route", str(ticket / "route.json"), "--out", str(ticket / "results"),
                   "--policy", str(runtime10.W260 / "config/w260_manager.yaml"),
                   "--pause-flag", str(ticket / "pause"), "--stop-flag", str(ticket / "retire")]
        with (ticket / "executor.log").open("ab") as log:
            code = service.run_worker(ticket, item, command, env, log)
        result["executor_exit"] = code
        summary = mission10.read(ticket / "results/patrol/summary.json", {})
        result["w260"] = summary
        manager = summary.get("manager") or {}
        verified = {}
        for station in item["target_observation_poses"]:
            path = ticket / "results/patrol" / f"verified_{station['name']}.json"
            verified.update(mission10.read(path, {}))
        result["target_slot_results"] = [verified[s] for s in sorted(planned & verified.keys())]
        result["completed_targets"] = sorted((planned & verified.keys()) | set(item["completed_targets"]))
        recent = ticket / "results/viewpoint-events.jsonl"
        if recent.is_file():
            events = [json.loads(line) for line in recent.read_text(encoding="utf-8").splitlines()]
            result["observation_windows"] = [row for row in events if row["event"] == "visual_evaluation"]
            result["vision_frames"] = sum(row["window"]["frames"] for row in result["observation_windows"])
        latch = service.run / "control/stop_state.json"
        revision = mission10.read(ticket / "revision-request.json")
        if not latch.is_file() and revision is None and (not summary or code != 0 and not manager.get("safe_home")):
            stop_after_worker_loss(service, result, "unexpected_exit_without_safe_home")
        if latch.is_file():
            if "stop" not in result:
                result["stop"] = service.stop_evidence(latch)
            status = "STOPPED" if result["stop"]["phase"] == "STOPPED_SETTLED" else "FAILED"
        elif code == 0 and summary.get("state") == "COMPLETED" and manager.get("safe_home") and planned <= verified.keys():
            status = "COMPLETED"
        elif revision or summary.get("state") in {"INCOMPLETE", "ABORTED_SAFE_HOME"}:
            retirement = mission10.read(ticket / "worker-termination.json", {})
            safe = manager.get("safe_home") or retirement.get("reason") == "settled_revision" and service.restful()
            result["revision_reason"] = revision or {"reason": "confirmed_viewpoints_exhausted"}
            status = "REPLAN_REQUIRED" if safe else "FAILED"
        else:
            status = "FAILED"
        if status != "STOPPED":
            result["failed_targets"] = sorted(planned - verified.keys())
    except Exception as error:
        status = "FAILED"
        result["processing_error"] = type(error).__name__
        with (ticket / "executor.log").open("a", encoding="utf-8") as log:
            log.write(f"\nMission finalization: {error}\n")
        if (ticket / "results/viewpoint-active.json").is_file():
            try:
                stop_after_worker_loss(service, result, "unexpected_execution_error_after_dispatch")
            except (OSError, ValueError) as stop_error:
                result["worker_fault_stop_error"] = str(stop_error)
    finally:
        result.update(status=status, finished_monotonic=monotonic())
        item["status"] = status
        try:
            mission10.write_record(ticket / "outcome.json", result)
            mission10.write_record(ticket / "mission.json", item)
        finally:
            with service.lock:
                service.active = None
