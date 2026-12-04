"""Bind an operator confirmation to one run and execute the existing W2.60 core."""
from datetime import datetime, timezone
import json
from math import dist
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from threading import RLock, Thread
from time import monotonic, sleep

from runtime09 import CLOSEOUT, HERE, PROJECT, W260
from console import Console
from gateway import motion
from mission import stop_formal
from motion import Run
from planner09 import NavSnapshot, current, digest, load, plan
from planning import PlanningError, Pose
from task_handoff import patrol_route
from w266_stop_control import write_record

BINDING = ("mission_id", "run_id", "plan_hash", "map_version", "inventory_version", "confirmation_id")
TERMINAL = {"COMPLETED", "STOPPED", "FAILED"}
INVENTORY = PROJECT / "modules/inventory_mapping/src/w257_inventory.py"


class Missions:
    def __init__(self, run):
        self.run = run
        self.console = Console(PROJECT)
        self.lock = RLock()
        self.active = None
        self.root = HERE / "missions"

    def ticket(self, mid):
        if not isinstance(mid, str) or not re.fullmatch("[a-f0-9]{32}", mid):
            raise PlanningError("任务 ID 无效。")
        ticket = self.root / mid
        if not (ticket / "mission.json").is_file():
            raise PlanningError("没有此任务。")
        return ticket

    @staticmethod
    def public(data):
        return {k: v for k, v in data.items() if k not in {"resolved", "expires_monotonic"}}

    def historical(self):
        result = []
        for path in sorted(self.root.glob("*/mission.json"), key=lambda p: p.stat().st_mtime, reverse=True)[:30]:
            data = load(path)
            if data["status"] in TERMINAL:
                result.append({"mission_id": data["mission_id"], "run_id": data["run_id"],
                               "instruction": data["instruction"], "status": data["status"], "source": "ARCHIVE"})
        return result

    def status(self, mid=None):
        rid = self.run.name
        try:
            actual = motion(self.run, {"op": "state", "run_id": rid})
        except (OSError, ValueError):
            actual = {"ready": False, "mode": None, "owner": None, "restful": False}
        if not mid:
            state = self.console.auto_state()
            return {"source": "LIVE", "run_id": rid, "phase": state["run"].get("phase", "STARTING"),
                    "motion": actual, "can_plan": state["run"].get("phase") == "HOLDING" and actual.get("ready")}
        ticket = self.ticket(mid)
        item = self.public(load(ticket / "mission.json"))
        for key, path in (("progress", ticket / "results/manager/mission_state.json"),
                          ("result", ticket / "outcome.json")):
            if path.is_file():
                item[key] = load(path)
        if item["status"] in TERMINAL:
            item["source"] = "ARCHIVE"
        item["motion"] = actual
        item["pause_requested"] = (ticket / "pause").exists()
        return item

    def prepare(self, body):
        with self.lock:
            if self.active:
                raise PlanningError("已有任务执行中。")
            item = plan(self.console, self.run, body)
            ticket = self.root / item["mission_id"]
            ticket.mkdir(parents=True)
            write_record(ticket / "mission.json", item)
            return self.public(item)

    def confirm(self, body, requester):
        with self.lock:
            ticket = self.ticket(body.get("mission_id"))
            item = load(ticket / "mission.json")
            if item["status"] != "PREVIEW" or (ticket / "confirmed.json").exists():
                raise PlanningError("确认已使用。")
            if self.active:
                raise PlanningError("已有任务持有执行权。")
            if body.get("confirmed") is not True or set(body) != {*BINDING, "confirmed"}:
                raise PlanningError("需要使用当前方案的明确确认。")
            if any(body[name] != item[name] for name in BINDING) or item["run_id"] != self.run.name:
                raise PlanningError("确认凭据与当前方案不一致。")
            if monotonic() >= item["expires_monotonic"]:
                raise PlanningError("预览已过期，请重新规划。")
            bound = {k: item[k] for k in ("mission_id", "run_id", "area", "target_slots", "target_observation_poses",
                     "inspection_requirements", "route", "home_pose", "start_pose", "map", "map_version",
                     "inventory_version", "confirmation_id")}
            if digest(bound) != item["plan_hash"]:
                raise PlanningError("预览完整性校验失败。")
            _, stock, here = current(self.console, self.run)
            if stock != item["inventory_version"]:
                raise PlanningError("库存版本变化，请重新规划。")
            if dist(here.xy(), Pose.read(item["start_pose"]).xy()) > .15:
                raise PlanningError("机器人已离开预览起点。")
            with NavSnapshot() as nav:
                if nav.version != item["map_version"]:
                    raise PlanningError("地图已更新，请重新规划。")
            # Check inventory again after querying the current map.
            if current(self.console, self.run)[1] != stock:
                raise PlanningError("库存版本变化，请重新规划。")
            owner = motion(self.run, {"op": "state", "run_id": self.run.name})
            if not owner.get("ready") or not owner.get("restful") or owner.get("owner"):
                raise PlanningError("运动控制权尚未空闲并停稳。")
            try:
                with (ticket / "confirmed.json").open("x", encoding="utf-8") as stream:
                    json.dump({**body, "operator_surface": requester, "monotonic": monotonic(),
                               "utc": datetime.now(timezone.utc).isoformat()}, stream, ensure_ascii=False)
            except FileExistsError as error:
                raise PlanningError("确认已使用。") from error
            self.active = ticket.name
            item["status"] = "EXECUTING"
            write_record(ticket / "mission.json", item)
            Thread(target=self.execute, args=(ticket, item), daemon=True).start()
            return self.public(item)

    def execute(self, ticket, item):
        outcome = {"source": "ARCHIVE", "mission_id": ticket.name, "target_slot_results": []}
        try:
            route = patrol_route(self.console.warehouse.route, item["resolved"], item["route"]["order"],
                                 run=Run(8808, self.run.name), planner_run=Run(8808, self.run.name),
                                 map_id=item["map_version"], planner_map_id=item["map_version"])
            selected = {x["slot_id"] for x in item["target_slots"]}
            for station in route["stations"]:
                station["slots"] = [name for name in station["slots"] if name in selected]
            write_record(ticket / "route.json", route)
            env = {**os.environ, "CLOSEOUT_FORMAL_RUN": str(self.run), "W266_RUN_TOKEN": self.run.name,
                   "W260_RUN_TOKEN": self.run.name, "CLOSEOUT_MOTION_MODE": "AI_MISSION"}
            command = [sys.executable, "-B", str(CLOSEOUT / "formal_patrol.py"),
                       "--route", str(ticket / "route.json"), "--out", str(ticket / "results"),
                       "--policy", str(W260 / "config/w260_manager.yaml"),
                       "--pause-flag", str(ticket / "pause"),
                       "--stop-flag", str(self.run / "control/stop_state.json")]
            done = ticket / "results/patrol/DONE"
            with (ticket / "executor.log").open("ab") as log:
                worker = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
                # W2.60 deliberately keeps its ROS callbacks open after DONE.
                # Retire only this exact mission's worker after its terminal journal is written.
                while worker.poll() is None and not done.is_file():
                    sleep(.15)
                if worker.poll() is None:
                    worker.send_signal(signal.SIGINT)
                code = worker.wait(timeout=50)
            outcome["executor_exit"] = code
            latch_path = self.run / "control/stop_state.json"
            if latch_path.is_file():
                outcome["stop"] = self.stop_evidence(latch_path)
            report = ticket / "results/patrol/summary.json"
            summary = load(report) if report.is_file() else {}
            outcome["w260"] = summary
            windows = self.capture_vision(ticket, selected)
            outcome.update(windows)
            stop = outcome.get("stop")
            full = (code == 0 and summary.get("state") == "COMPLETED"
                    and (summary.get("home_leg") or {}).get("ok") is True
                    and len(outcome["target_slot_results"]) == len(selected)
                    and all(row.get("state", "").upper() != "UNKNOWN" for row in outcome["target_slot_results"]))
            if stop:
                item["status"] = "STOPPED" if stop["phase"] == "STOPPED_SETTLED" else "FAILED"
            else:
                item["status"] = "COMPLETED" if full else "FAILED"
        except Exception as error:
            item["status"] = "FAILED"
            outcome["processing_error"] = type(error).__name__
            with (ticket / "executor.log").open("a", encoding="utf-8") as log:
                log.write(f"\nmission finalization: {error}\n")
        finally:
            outcome["status"] = item["status"]
            outcome["finished_monotonic"] = monotonic()
            write_record(ticket / "outcome.json", outcome)
            with self.lock:
                write_record(ticket / "mission.json", item)
                self.active = None

    def stop_evidence(self, latch_path):
        latch = load(latch_path)
        proof_path = self.run / "control/cancel_result.json"
        phase_path = self.run / "control/stop_progress.json"
        deadline = latch["request_monotonic"] + 35.0
        while not proof_path.is_file() and monotonic() < deadline:
            sleep(.05)
        proof = load(proof_path) if proof_path.is_file() else {}
        progress = load(phase_path) if phase_path.is_file() else {}
        bound = (latch["run_id"] == progress.get("run_id") == self.run.name
                 and latch["request_id"] == progress.get("request_id"))
        verified = (bound and proof.get("ok") is True
                    and proof.get("phase") == progress.get("phase") == "STOPPED_SETTLED")
        return {"phase": "STOPPED_SETTLED" if verified else "STOP_UNVERIFIED",
                "request": latch, "progress": progress, "result": proof}

    def capture_vision(self, ticket, selected):
        events = ticket / "results/patrol/events.jsonl"
        if not events.is_file():
            return {}
        windows = []
        for line in events.read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            if row.get("event") == "observation window" and row.get("ok") is True:
                windows.append({"station": row["station"], "start": row["t0"], "end": row["t1"],
                                "reported_frames": row["frames"]})
        if not windows:
            return {}
        all_frames = W260 / "runs" / self.run.name / "vision/records.jsonl"
        raw = ticket / "vision-records.jsonl"
        saved = 0
        with all_frames.open(encoding="utf-8") as source, raw.open("w", encoding="utf-8") as out:
            for line in source:
                if not line.endswith("\n"):
                    break
                frame = json.loads(line)
                timestamp = frame.get("sim_stamp")
                if type(timestamp) in (float, int) and any(window["start"] <= timestamp <= window["end"] for window in windows):
                    out.write(line)
                    saved += 1
        output = {"observation_windows": windows, "vision_frames": saved}
        if not saved:
            return output
        inventory_file = ticket / "inventory.json"
        with (ticket / "inventory.log").open("ab") as log:
            code = subprocess.run([sys.executable, "-B", str(INVENTORY), "--records", str(raw),
                                   "--out", str(inventory_file), "--scenario", "SCN-A"],
                                  stdout=log, stderr=subprocess.STDOUT).returncode
        output["inventory_exit"] = code
        if code == 0:
            inventory = load(inventory_file)
            entries = inventory["slots"]
            if isinstance(entries, dict):
                entries = [{**entry, "slot_id": name} for name, entry in entries.items()]
            output["target_slot_results"] = [row for row in entries if row["slot_id"] in selected]
            output["anomalies"] = inventory.get("anomalies", [])
        return output

    def control(self, operation, body):
        with self.lock:
            ticket = self.ticket(body.get("mission_id"))
            item = load(ticket / "mission.json")
            if (body.get("run_id") != self.run.name or item["run_id"] != self.run.name
                    or self.active != ticket.name or item["status"] != "EXECUTING"):
                raise PlanningError("请求不属于当前执行中的任务。")
            if operation == "pause":
                (ticket / "pause").touch()
            elif operation == "resume":
                state = self.status(ticket.name)
                mode = state["motion"]
                if (not state["pause_requested"] or (state.get("progress") or {}).get("phase") != "PAUSED"
                        or mode.get("owner") or not mode.get("restful") or not mode.get("ready")):
                    raise PlanningError("暂停及物理停稳尚未确认。")
                (ticket / "pause").unlink()
            elif operation == "stop":
                Thread(target=stop_formal, args=(self.run,), daemon=True).start()
            else:
                raise PlanningError("未知任务控制。")
            with (ticket / "operator-events.jsonl").open("a", encoding="utf-8") as log:
                log.write(json.dumps({"event": operation, "monotonic": monotonic()}) + "\n")
            return {"ok": True, "run_id": self.run.name, "operation": operation}
