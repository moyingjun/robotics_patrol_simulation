"""B product interaction harness. Synthetic poses/routes; NO robotics imports.

Reuse W16's static/teleop fixture, the real rule parser and B task admission.
MOCK switch/pause delays are UI fixtures, never evidence of physical stopping.
"""
import argparse
from copy import deepcopy
import importlib.util
import io
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import sys
from threading import Event, Lock, RLock, Thread
from time import sleep, time
from types import SimpleNamespace
from urllib.parse import urlsplit
from uuid import uuid4
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[3]
ROUND = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROUND / "tools"), str(ROUND / "integration/host"), str(ROUND / "integration/vendor/ai_task")]
from task_contract import TaskPreviews
from task_workflow import TaskWorkflow
from task_evidence import atomic_json, task_root, list_reports, save_report
import task_planner
import formal_preview_context

spec = importlib.util.spec_from_file_location("w16_mock", ROOT / "modules/ros_telemetry/tests/mock_workbench.py")
mock = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mock)
mock.WEB = ROUND / "integration/web"
mock.RUN_ID = "w26717_b_mock_" + uuid4().hex[:10]
EVENTS, EVENT_LOCK = [], Lock()


class State(TaskWorkflow, mock.State):
    def __init__(self):
        mock.State.__init__(self)
        self.lock = RLock()
        self.run = ROUND / "preview_runs" / mock.RUN_ID
        self.generation = 1
        self.previews = TaskPreviews(mock.RUN_ID, clock=time)
        self.preview_inflight = 0
        self.patrol_pending = None
        self.ai_thread = None
        self.ai_cancel = Event()
        self.ai = {"phase": "IDLE", "goals": [], "index": -1, "legs": []}
        self.patrol = {"state": "IDLE", "engine_alive": False, "pause_ready": False}
        self.stopped = False
        stations = []
        for name, x, y in (("A1", 600, 900), ("B1", 1800, 900)):
            stations.append({"id": "view:" + name, "internal_id": name,
                "name": name + " 观察站", "label": name, "rack_id": name,
                "display_order": len(stations)+1,
                "pose": {"x_mm": x, "y_mm": y, "yaw_urad": 0},
                "pose_m": [x/1000, y/1000, 0], "slot_ids": [name + "-L1-C1"]})
        self.catalog = SimpleNamespace(stations=stations,
            slot_scene={s["slot_ids"][0]: {} for s in stations},
            scene={"racks": [{"id": s["rack_id"]} for s in stations]},
            home_pose=lambda: {"x_mm": 1000, "y_mm": -1000, "yaw_urad": 0})
        self.operator = SimpleNamespace(call=self.route)
        # Explicit synthetic fixture for report/UNKNOWN UI. Never called LIVE.
        sample = "c"*32
        self.inventory = {"source":"MOCK", "run_id":mock.RUN_ID, "task_id":sample,
            "generated_at":datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "counts":{"OCCUPIED":1,"EMPTY":0,"UNKNOWN":1}, "anomalies":[], "anomaly_counts":{},
            "coverage":{"target_slots":2,"observed_slots":2,"decided_slots":1,"unknown_slots":1},
            "slots":[{"slot_id":"A1-L1-C1","state":"OCCUPIED","object_id":"MOCK_BIN_01","sku_id":"MOCK_SKU",
                "marker_id":10,"last_decidable_sim":21.2,"stations":["A1"],"evidence":{"frames_decidable":12}},
                {"slot_id":"B1-L1-C1","state":"UNKNOWN","object_id":None,"unknown_reason":"OCCLUDED",
                 "last_decidable_sim":40.5,"stations":["B1"],"evidence":{"frames_decidable":9}}]}
        atomic_json(task_root(self.run,sample)/"inventory.json",self.inventory)
        (task_root(self.run,sample)/"patrol").mkdir(parents=True, exist_ok=True)
        (task_root(self.run,sample)/"patrol/accepted_frames.jsonl").write_text(
            json.dumps({"source":"MOCK","note":"synthetic preview fixture"})+"\n", encoding="utf-8")
        save_report(self.run,sample,"PATROL","INCOMPLETE",[{"kind":"station","id":"view:A1"},{"kind":"station","id":"view:B1"}],
            [{"ok":True},{"ok":True}], [{"station":"A1","ok":True},{"station":"B1","ok":True}], source="MOCK")

    def context(self):
        result = super().context()
        result["stations"] = deepcopy(self.catalog.stations)
        for s in self.catalog.stations:
            x, y = s["pose"]["x_mm"], s["pose"]["y_mm"]
            result["racks"].append({"rack_id": s["rack_id"], "label": s["rack_id"],
                "center": {"x_mm": x, "y_mm": y+250}, "levels": ["L1"], "columns": ["C1"],
                "footprint": {"x_min_mm": x-150, "x_max_mm": x+150, "y_min_mm": y+200, "y_max_mm": y+400}})
            result["slots"].append({"slot_id": s["slot_ids"][0], "rack_id": s["rack_id"],
                "station_id": s["id"], "pose": dict(s["pose"]), "level": "L1", "column": "C1", "display_offset_y_mm": 0,
                "sku_id": "", "sku_name": "MOCK 未观测"})
        return result

    def status(self):
        result = super().status()
        with self.lock:
            result["mode"]["generation"] = self.generation
            result["system"]["stop_latched"] = self.stopped
            result["ai"] = deepcopy(self.ai)
            result["patrol"].update(deepcopy(self.patrol))
            result["inventory"] = deepcopy(self.inventory)
            result["reports"] = list_reports(self.run)
        return result

    def stop_latched(self): return self.stopped
    def patrol_status(self):
        if self.patrol_pending and self.patrol.get("seq_seen", 0) >= self.patrol_pending.get("seq", 999):
            self.patrol_pending = None
        return self.patrol
    def patrol_engine_alive(self): return bool(self.patrol["engine_alive"])
    def operator_state(self): return {"phase": "ready", "map_version": mock.DIGEST}
    def _event(self, event, **data): self.event("MOCK " + event)
    def _ai_target(self, goal): return goal

    def route(self, body, **kwargs):
        sleep(.15)
        goal = body["target"]
        if goal["kind"] == "point":
            end = {"x": goal["x_mm"]/1000, "y": goal["y_mm"]/1000, "yaw": goal["yaw_urad"]/1e6}
        else:
            s = next(s for s in self.catalog.stations if goal["id"] in (s["id"], s["rack_id"], *s["slot_ids"]))
            end = dict(zip(("x", "y", "yaw"), s["pose_m"]))
        start = body.get("start") or {"x": 1., "y": -1., "yaw": 0.}
        length = ((start["x"]-end["x"])**2 + (start["y"]-end["y"])**2)**.5
        leg = {"start_pose": start, "goal_pose": end,
            "path": [[start["x"], start["y"]], [end["x"], end["y"]]],
            "length_m": round(length, 3), "eta_s": round(length/.18),
            "planner": "MOCK_SYNTHETIC_NOT_NAV2", "status": "CALCULATED", "already_at_target": length < .01}
        return {"ok": True, "leg": leg, "first_plan": {"expires": time()+90} if body["prepare_first"] else None}

    def _ai_run(self, goals, return_home):
        for index, goal in enumerate(goals):
            self.ai["index"] = index
            if self.ai_cancel.wait(30):
                sleep(.9)
                self.ai["phase"] = "CANCELED"
                self.finish_ai_report()
                return
            self.ai["legs"].append({"index": index+1, "ok": True, "status": "MOCK", "goal": goal})
        self.ai["phase"] = "COMPLETED"
        self.finish_ai_report()

    def finish_ai_report(self):
        save_report(self.run,self.ai["task_id"],"AI",self.ai["phase"],self.ai["goals"],
                    self.ai["legs"],[],return_home=self.ai.get("return_home",False),source="MOCK")

    def cancel_ai(self):
        self.previews.invalidate("AI")
        if self.ai_thread and self.ai_thread.is_alive():
            self.ai["phase"] = "CANCELING"
            self.ai_cancel.set()
        return {"ok": True}

    def patrol_command(self, op, **extra):
        self.patrol.update({"state": "RUNNING", "engine_alive": True, "pause_requested": False,
            "pause_ready": False, "station_order": extra["stations"], "completed": [], "stations": {},
            "task_id": extra["task_id"], "seq_seen": 1})
        return 1

    def pause(self):
        self.patrol.update({"state": "PAUSING", "pause_requested": True,
                            "pause_ready": False, "pause_stage": "CANCEL_REQUESTED"})
        def settle():
            sleep(.8); self.patrol["pause_stage"] = "SETTLING"
            sleep(.8); self.patrol.update({"state": "PAUSED", "pause_ready": True, "pause_stage": "READY"})
        Thread(target=settle, daemon=True).start()
        return {"ok": True}

    def switch_to(self, target):
        if self.stopped or self.switch.get("busy"): return {"ok": False, "error": "MOCK STOP / switching"}
        self.previews.invalidate()
        self.switch.update({"busy": True, "phase": "QUIESCING", "origin": self.mode, "target": target})
        def transfer():
            self.cancel_ai()
            if self.patrol_engine_alive() and not self.patrol.get("pause_ready"): self.pause()
            sleep(1.8)
            if self.ai_thread: self.ai_thread.join(2)
            self.mode, self.generation = target, self.generation+1
            self.switch.update({"busy": False, "phase": "READY"})
        Thread(target=transfer, daemon=True).start()
        return {"ok": True, "accepted": True}


class FormalState(State):
    """Offline formal-scene view: 4 stations / 4 racks / 16 slots.

    Reuses the sample State behaviour (rule parsing, TaskWorkflow, synthetic
    MOCK routes) but binds the real frozen catalog and archived SLAM map.  The
    observation ledger starts all-UNKNOWN and is never seeded from the scene
    bin/SKU catalog or from any earlier run.
    """

    def __init__(self):
        mock.State.__init__(self)
        self.lock = RLock()
        self.scene_mode = formal_preview_context.SCENE_FORMAL
        self.run = ROUND / "preview_runs" / mock.RUN_ID
        self.generation = 1
        self.previews = TaskPreviews(mock.RUN_ID, clock=time)
        self.preview_inflight = 0
        self.patrol_pending = None
        self.ai_thread = None
        self.ai_cancel = Event()
        self.ai = {"phase": "IDLE", "goals": [], "index": -1, "legs": []}
        self.patrol = {"state": "IDLE", "engine_alive": False, "pause_ready": False}
        self.stopped = False
        self.catalog = formal_preview_context.formal_catalog()
        self.map_document = formal_preview_context.load_archived_map()
        self.map_digest = formal_preview_context.map_digest(self.map_document)
        self.map_version = self.map_document.get("version") or self.map_digest
        self.context_document = formal_preview_context.build_formal_context(
            self.catalog, self.map_document)
        self.context_document["run_id"] = mock.RUN_ID
        self.inventory = formal_preview_context.initial_ledger(self.context_document)
        # The inherited manual-nav fixture reads these map globals as well.
        mock.WIDTH = int(self.map_document["width"])
        mock.HEIGHT = int(self.map_document["height"])
        mock.RES_MM = round(self.map_document["resolution"] * 1000)
        mock.ORIGIN = tuple(round(v * 1000) for v in self.map_document["origin"][:2])
        mock.CELLS = list(self.map_document["cells"])
        mock.DIGEST = self.map_version
        self.operator = SimpleNamespace(call=self.route)

    def context(self):
        with self.lock:
            return deepcopy(self.context_document)

    def status(self):
        result = State.status(self)
        with self.lock:
            result["source"] = "MOCK"
            result["scene"] = self.scene_mode
            result["evidence_level"] = "MOCK"
            result["map"] = {
                "version": self.map_version,
                "digest": self.map_digest,
                "datum": list(self.map_document.get("datum") or [0.0, 0.0, 0.0]),
            }
            result["system"]["mock"] = True
            # No live camera or telemetry exists in the offline formal view.
            result["camera"] = {"age_s": None, "ok": False, "available": False}
            result["telemetry"] = {"available": False, "odom_twist": {},
                                   "pose": None, "map": None}
        return result

    def operator_state(self):
        return {"phase": "ready", "map_version": self.map_version}

    def map_payload(self):
        document = self.map_document
        return {
            "version": self.map_version,
            "digest": self.map_digest,
            "width": int(document["width"]),
            "height": int(document["height"]),
            "resolution": int(round(float(document["resolution"]) * 1000)),
            "origin": [int(round(float(document["origin"][0]) * 1000)),
                       int(round(float(document["origin"][1]) * 1000))],
            "cells": [int(value) for value in document["cells"]],
        }


# The concrete state is selected in main() so formal mode never constructs the
# synthetic two-station fixture (and never writes its ledger).
mock.STATE = None


class Handler(mock.Handler):
    def do_GET(self):
        path = urlsplit(self.path).path
        if path.startswith("/static/"):
            asset = mock.WEB / path.lstrip("/")
            if asset.parent == mock.WEB / "static" and asset.is_file():
                kind = "text/css" if path.endswith(".css") else "text/javascript"
                return self.send(asset.read_bytes(), kind + "; charset=utf-8")
        if path == "/api/w2/map" and getattr(mock.STATE, "scene_mode", None) == formal_preview_context.SCENE_FORMAL:
            return self.send(mock.STATE.map_payload())
        if path.startswith("/api/w2/reports/"):
            filename = path.rsplit("/",1)[1]
            try:
                task_id, extension = filename.rsplit(".",1)
                if extension not in ("json","md"): raise ValueError("format")
                asset = task_root(mock.STATE.run, task_id) / ("report."+extension)
                return self.send(asset.read_bytes(), "application/json; charset=utf-8" if extension == "json" else "text/markdown; charset=utf-8")
            except (OSError,ValueError): return self.send({"error":"MOCK report unavailable"},status=404)
        if path.startswith("/api/w2/evidence/"):
            try:
                parts = path.removeprefix("/api/w2/evidence/").split("/")
                root = task_root(mock.STATE.run,parts[0]).resolve()
                asset = root.joinpath(*parts[1:]).resolve()
                if not asset.is_relative_to(root/"patrol"): raise ValueError("path")
                return self.send(asset.read_bytes(),"text/plain; charset=utf-8")
            except (OSError,ValueError): return self.send({"error":"MOCK evidence unavailable"},status=404)
        if path == "/__test/events":
            with EVENT_LOCK: return self.send({"source": "MOCK", "events": list(EVENTS)})
        return super().do_GET()

    def do_POST(self):
        size = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(size)
        body = json.loads(raw or b"{}")
        path, op = urlsplit(self.path).path, body.get("op")
        with EVENT_LOCK:
            EVENTS.append({"path": path, **body})
            del EVENTS[:-300]
        state = mock.STATE
        if body.get("run_id") != mock.RUN_ID:
            return self.send({"ok": False, "error": "MOCK run changed"}, status=409)
        try:
            result = None
            if path == "/api/w2/switch": result = state.switch_to(body["target"])
            elif path == "/api/w2/stop":
                state.stopped = True; state.previews.invalidate(); state.cancel_ai()
                state.patrol.update({"state": "STOPPED", "engine_alive": False})
                result = {"ok": True}
            elif path == "/api/w2/ai":
                if op in ("plan", "parse", "random", "region", "order", "catalog"):
                    result = task_planner.handle_request(op, body, state.context(), cost_matrix={})
                elif op == "preview": result = state.ai_preview_only(body["goals"], body.get("return_home", False), payload=body)
                elif op == "start": result = state.ai_start(body["goals"], body.get("return_home", False), payload=body)
                elif op == "invalidate": result = state.invalidate_preview("AI", body.get("preview_id"))
                elif op == "cancel": result = state.cancel_ai()
            elif path == "/api/w2/patrol":
                if op == "preview": result = state.task_preview("PATROL", state.patrol_goals(body.get("stations")), True, body)
                elif op == "start": result = state.task_patrol_start(body.get("stations"), payload=body)
                elif op == "invalidate": result = state.invalidate_preview("PATROL", body.get("preview_id"))
                elif op == "pause": result = state.pause()
                elif op == "resume":
                    if not state.patrol.get("pause_ready"): raise ValueError("MOCK 仍在收尾")
                    state.patrol.update({"state": "RUNNING", "pause_ready": False, "pause_requested": False})
                    result = {"ok": True}
            if result is not None:
                return self.send(result, status=200 if result.get("ok") else 409)
        except (ValueError, KeyError, RuntimeError) as exc:
            return self.send({"ok": False, "error": str(exc)}, status=409)
        original = self.rfile
        self.rfile = io.BytesIO(raw)
        try: return super().do_POST()
        finally: self.rfile = original


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8900)
    parser.add_argument("--scene", choices=(formal_preview_context.SCENE_SAMPLE,
                                           formal_preview_context.SCENE_FORMAL),
                        default=formal_preview_context.SCENE_SAMPLE,
                        help="sample: default two-station fixture; formal: frozen 4-station offline scene")
    args = parser.parse_args()
    mock.STATE = FormalState() if args.scene == formal_preview_context.SCENE_FORMAL else State()
    label = ("formal 4-station MOCK" if args.scene == formal_preview_context.SCENE_FORMAL
             else "two-station sample MOCK")
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.daemon_threads = True
        print(f"B candidate {label} preview http://127.0.0.1:{args.port}/ (no ROS/Gazebo/Nav2)", flush=True)
        server.serve_forever()


if __name__ == "__main__": main()
