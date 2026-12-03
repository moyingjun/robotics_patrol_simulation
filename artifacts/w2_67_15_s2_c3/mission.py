"""W2.60 driver backed by Phase A navigation and live W2.57 camera frames."""
import json
import math
from pathlib import Path
import sys
import threading
from time import monotonic, sleep
from types import SimpleNamespace

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import tf2_ros

from contract import W257, W260, load_route
import driver_c2 as c2

sys.path[:0] = [str(W260 / "src"), str(W257 / "src")]
import w260_manager as manager
from w260_patrol_node import RosDriver
from inventory import commit


class CameraNode(Node):
    def __init__(self, run, dest):
        super().__init__("c3_observation_adapter", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.args = SimpleNamespace(vision_port=8871)
        self.run_dir = run
        self.manager_dir = run / "manager"
        self.dest = dest
        self.engine = None
        self.stop_event = threading.Event()
        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.driver = PatrolDriver(self)
        self.create_subscription(Image, "/inspection/camera/image", self.on_image,
                                 qos_profile_sensor_data)

    def on_image(self, message):
        self.driver.latest_image = message

    def stop_requested(self):
        return (self.stop_event.is_set() or (self.dest / "STOP").exists()
                or (self.run_dir / "control/stop_state.json").exists())

    def pause_requested(self):
        return (self.dest / "PAUSE").exists() and not self.stop_requested()


class PatrolDriver(RosDriver):
    def __init__(self, node):
        super().__init__(node)
        self.run = node.run_dir
        self.operator = c2.Operator(self.run)
        self.log = (self.run / "patrol" / "phase-a.jsonl").open("w", encoding="utf-8", buffering=1)
        self.last_station = "HOME"
        self.offset = None
        self.scene = None
        self.windows = {}
        self.leg_number = 0
        self.window_number = 0

    def event(self, event, **data):
        self.log.write(json.dumps({"event": event, "monotonic": monotonic(), **data},
                                  ensure_ascii=False) + "\n")

    def request_stop(self):
        if not (self.run / "control/stop_state.json").exists():
            answer = self.operator.call({"op": "stop", "run_id": self.run.name}, timeout=10)
            self.event("operator_stop", response=answer)
            if not answer.get("ok"):
                raise RuntimeError(f"Phase A STOP rejected: {answer}")

    def plan(self, target):
        deadline = monotonic() + 18
        last = None
        while monotonic() < deadline:
            state = c2.read_state(self.run)
            if self.node.stop_requested() or self.node.pause_requested():
                return None
            if not (state.get("restful") and state.get("arbiter_ready") and state.get("pose")
                    and state.get("owner") is None and state.get("active_uuid") is None
                    and state.get("phase") in {"ready", "arrived", "draft", "preview", "review_required"}):
                sleep(0.15)
                continue
            base = {"run_id": self.run.name}
            draft = self.operator.call({**base, "op": "draft", "map_version": state["map_version"],
                                        "target": {"kind": "point", "x": target[0], "y": target[1], "yaw": target[2]}})
            if not draft.get("ok"):
                raise RuntimeError(f"draft rejected: {draft}")
            answer = self.operator.call({**base, "op": "preview", "revision": draft["revision"]}, timeout=50)
            if answer.get("ok"):
                plan = answer["plan"]
                self.event("preview", plan_id=plan["plan_id"], length_m=plan["length_m"], goal=plan["goal_pose"])
                return plan
            last = answer.get("error")
            self.event("preview_rejected", target=target, error=last)
            if last not in {"请等待机器人定位、停稳并释放控制权。", "现场数据还未同步，请重新计算路线。",
                            "现场条件已变化，请重新计算路线。"}:
                break
            sleep(0.25)
        raise RuntimeError(f"preview unavailable: {last or 'no current stationary state'}")

    def navigate(self, goal, *, watch=None, timeout_s=120.0, via_home=False):
        if self.node.stop_requested():
            self.request_stop()
            return manager.NavOutcome(stopped=True)
        if self.node.pause_requested():
            return manager.NavOutcome(paused=True)
        name = goal["name"]
        target = (*goal["map"], goal["yaw"])
        self.leg_number += 1
        path = self.run / "patrol" / f"leg_{self.leg_number:02d}_{name}.json"
        started_sim = self.now()
        try:
            plan = self.plan(target)
        except (OSError, ValueError, RuntimeError) as exc:
            c2.write_json(path, {"to": name, "ok": False, "error": str(exc)})
            return manager.NavOutcome(rejected=True)
        if self.node.stop_requested():
            self.request_stop()
            return manager.NavOutcome(stopped=True)
        if self.node.pause_requested():
            return manager.NavOutcome(paused=True)
        if plan is None:
            return manager.NavOutcome(paused=True)
        try:
            sent = c2.confirm_leg(self.operator, self.run, plan, self.log)
        except RuntimeError as exc:
            c2.write_json(path, {"to": name, "plan": plan, "ok": False, "error": str(exc)})
            return manager.NavOutcome(rejected=True)
        except (OSError, ValueError):
            self.request_stop()
            raise
        deadline = monotonic() + float(timeout_s)
        pause_sent = False
        while monotonic() < deadline:
            state = c2.read_state(self.run)
            phase = state.get("phase")
            if self.node.stop_requested():
                self.request_stop()
                return manager.NavOutcome(stopped=True)
            if self.node.pause_requested() and phase == "navigating" and not pause_sent:
                pause_sent = self.operator.call({"op": "pause", "run_id": self.run.name}, timeout=10).get("ok")
                self.event("pause_request", accepted=bool(pause_sent), goal=name)
            if phase in {"arrived", "review_required"} and state.get("sample_at", 0) >= sent:
                break
            sleep(0.1)
        else:
            self.request_stop()
            return manager.NavOutcome(timed_out=True, stopped=True)
        record = c2.analyse_leg(self.run, plan, c2.load_events(self.run), state, sent,
                                monotonic(), self.offset, target, self.last_station, name)
        record["via_home"] = via_home
        c2.write_json(path, record)
        status = record["action"]["terminal_status"]
        paused = bool(pause_sent and status == 5 and state.get("restful") and state.get("owner") is None)
        if record["ok"]:
            self.last_station = name
        print(f"navigation {name} status={status} ok={record['ok']} checks={record['checks']}", flush=True)
        return manager.NavOutcome(ok=record["ok"], status=status, paused=paused,
                                  duration_s=round(self.now() - started_sim, 3),
                                  pose=(state.get("settle") or {}).get("final_pose"))

    def settle(self, *, watch=None, max_s=12.0):
        # navigate() has already waited for the authoritative physical settle and lease release.
        state = c2.read_state(self.run)
        return (state.get("settle") or {}).get("joint_window_s")

    def request_vision_restart(self, station=None):
        # Vision is a critical child of the frozen supervisor. Its exit triggers physical STOP.
        return {"ok": False, "error": "Phase A owns the vision process", "station": station}

    def observe(self, station, *, watch=None, attempt=1):
        name = station["name"]
        slots = set(station["slots"])
        self.window_number += 1
        tag = f"{name}_{self.window_number:02d}"
        folder = self.run / "patrol"
        out = manager.ObsOutcome()
        start, starts_wall = self.now(), monotonic()
        end = start + station["observe_s"]
        next_raw = start
        raw = []
        self.event("observation_start", station=name, attempt=attempt, sim=start)
        c2.write_json(folder / "active_window.json", {"station": name, "tag": tag, "start_sim": start,
                                                      "duration_sim": station["observe_s"]})
        try:
            while self.now() < end and monotonic() - starts_wall < 120:
                if self.node.stop_requested() or self.node.pause_requested():
                    break
                current = self.now()
                if current >= next_raw:
                    message = self.latest_image
                    stamp = message.header.stamp if message else None
                    if stamp and start <= stamp.sec + stamp.nanosec / 1e9 <= end:
                        saved = self._save_raw(tag, len(raw))
                        if saved:
                            raw.append(saved)
                            next_raw = current + 1.0
                sleep(0.06)
            # Let the detector finish processing the final image from this window.
            sleep(0.8)
            out.stopped = self.node.stop_requested()
            out.paused = self.node.pause_requested()
            if out.stopped:
                self.request_stop()
            actual_end = min(self.now(), end)
            frames = self.window_frames(station, slots, start, actual_end)
            health = self.vision_health()
            out.frames = len(frames)
            out.raw_saved = len(raw)
            out.decidable_slots = len({sid for row in frames for sid, present in row["decidable_slots"].items()
                                       if present})
            out.vision_ok = health.ok
            out.vision_age_s = health.age_s
            policy = self.node.engine.policy.observation
            out.ok = (not out.stopped and not out.paused and actual_end >= end and health.ok
                      and len(frames) >= policy.min_frames and len(raw) >= policy.min_raw)
            window_name = f"window_{tag}.json"
            c2.write_json(folder / window_name, frames)
            out.window = {"t0_sim": start, "t1_sim": actual_end, "attempt": attempt,
                          "frames": len(frames), "raw_saved": len(raw), "window_file": window_name,
                          "raw_files": [r["file"] for r in raw],
                          "marker_ids": sorted({row["marker_id"] for frame in frames
                                                for row in frame["markers"]})}
            if out.ok:
                trial = {**self.windows, name: frames}
                inventory = commit(self.run, trial, self.scene)
                self.windows = trial
                c2.write_json(self.run / "inventory.json", inventory)
                self.event("inventory_committed", station=name, counts=inventory["counts"],
                           identities=inventory["identity_counts"])
            self.event("observation_end", station=name, ok=out.ok, **out.window)
            print(f"observation {name} ok={out.ok} frames={len(frames)} raw={len(raw)} "
                  f"marker_ids={out.window['marker_ids']}", flush=True)
            return out
        finally:
            (folder / "active_window.json").unlink(missing_ok=True)

    def window_frames(self, station, slots, start, end):
        frames = []
        stamps = set()
        with (self.run / "vision" / "records.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                if not line.endswith("\n"):
                    break
                frame = json.loads(line)
                stamp = frame["sim_stamp"]
                if stamp < start or stamp > end or stamp in stamps or not frame["tf"]["ok"]:
                    continue
                pose = frame["tf"]["map"]
                if (math.dist([pose["x"], pose["y"]], station["map"]) > 0.15
                        or abs(c2.wrap(pose["yaw"] - station["yaw"])) > 0.18):
                    continue
                frame["decidable_slots"] = {sid: v for sid, v in frame["decidable_slots"].items() if sid in slots}
                frame["slot_visibility"] = {sid: v for sid, v in frame["slot_visibility"].items() if sid in slots}
                frame["slot_rois"] = {sid: v for sid, v in frame["slot_rois"].items() if sid in slots}
                frame["markers"] = [m for m in frame["markers"] if m["observed_slot"] in slots]
                frame["detections"] = [d for d in frame["detections"] if d["slot_id"] in slots]
                if frame["decidable_slots"]:
                    stamps.add(stamp)
                    frames.append(frame)
        return frames


def main(run, dest, mode):
    (run / "patrol").mkdir()
    route, mapping, scene = load_route()
    c2.write_json(run / "station_mapping.json", {"stations": mapping, "route": str(route["_source"])})
    ready = c2.wait_rest(run, timeout=45)
    datum = c2.read_json(run / "map.json")["datum"]
    if datum != [2.6, 0.0, 0.0] or not ready.get("pose"):
        raise RuntimeError(f"frozen map datum or start pose unavailable: {datum}")
    offset = [-datum[0], -datum[1]]
    if mode == "stop-probe":
        with (run / "patrol" / "phase-a.jsonl").open("w", encoding="utf-8", buffering=1) as log:
            result = c2.execute_stop_probe(c2.Operator(run), run, log, offset)
        c2.write_json(run / "stop-probe.json", result)
        print(f"STOP probe checks={result['checks']}", flush=True)
        return int(not result["ok"])

    if mode == "smoke":
        route["stations"] = route["stations"][:1]
    rclpy.init()
    node = CameraNode(run, dest)
    driver = node.driver
    driver.offset, driver.scene = offset, scene
    policy = manager.load_policy(W260 / "config/w260_manager.yaml")
    policy.faults.max_consecutive = 1
    node.engine = manager.MissionEngine(route, run, policy=policy, driver=driver)
    node.engine.watch = driver.watch
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        warmup = monotonic() + 20
        while driver.now() <= 0 or driver.latest_image is None or driver._pose_map(timeout=0) is None:
            if monotonic() > warmup or node.stop_requested():
                raise RuntimeError("C3 camera, clock or localization warmup interrupted")
            sleep(0.1)
        summary = node.engine.run()
        inventory = c2.read_json(run / "inventory.json", {})
        expected = {slot for station in route["stations"] for slot in station["slots"]}
        covered = {row["slot_id"] for row in inventory.get("slots", []) if row["state"] != "UNKNOWN"}
        result = {"mode": mode, "state": summary["state"], "stations": summary["manager"]["completed"],
                  "home": summary["home_leg"], "counts": inventory.get("counts"),
                  "identities": inventory.get("identity_counts"), "unknown_in_scope": sorted(expected - covered)}
        result["mission_ok"] = summary["state"] == "COMPLETED" and expected <= covered
        c2.write_json(run / "mission_result.json", result)
        print(f"mission result {result}", flush=True)
        return int(not result["mission_ok"])
    finally:
        driver.log.close()
        rclpy.try_shutdown()
        spin_thread.join(timeout=5)
        node.destroy_node()


if __name__ == "__main__":
    raise SystemExit(main(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]))
