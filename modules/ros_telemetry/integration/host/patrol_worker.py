"""C4 persistent patrol worker: W2.60 MissionEngine + Phase A navigation.

Adapted from modules/station_observation/mission.py.  The engine instance lives
for the whole run so a mode switch can pause it, hand control to TELEOP or AI,
and later resume from the same checkpoint (completed stations are never
re-observed, unfinished stations are never skipped).

Control is file based (the C4 web host writes only atomic JSON):
    control/patrol_cmd.json   {seq, op: start|pause|resume, ...}
    control/patrol_status.json  written here every ~0.2 s

No motion is published here.  Navigation goes through the frozen Phase A
operator socket (draft -> preview -> confirm), exactly as C3 did.
"""
import json
import math
from pathlib import Path
import socket
import sys
import threading
from time import monotonic, sleep
from types import SimpleNamespace

import rclpy
import rclpy.executors
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import tf2_ros

HERE = Path(__file__).resolve().parent
ART = HERE.parents[2]
W257 = ART / "inventory_mapping"
W260 = ART / "mission_manager"
C2 = ART / "navigation_operator/host"
C3 = ART / "station_observation"
sys.path[:0] = [str(W260 / "src"), str(W257 / "src"), str(C2), str(C3), str(HERE)]
import w260_manager as manager
from w260_patrol_node import RosDriver
import driver_c2 as c2
import driver_c5 as c4
from inventory import commit


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name("." + path.name + ".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def load_scene():
    return read_json(W257 / "config/scene_resolved.json")


def base_route():
    route = read_json(W257 / "routes/w257_patrol_slam.json")
    route["_source"] = str(W257 / "routes/w257_patrol_slam.json")
    return route


def subset_route(station_names):
    route = base_route()
    if station_names:
        wanted = list(station_names)
        by_name = {row["name"]: row for row in route["stations"]}
        missing = [name for name in wanted if name not in by_name]
        if missing:
            raise ValueError(f"unknown station(s): {missing}")
        route["stations"] = [by_name[name] for name in wanted]
        route["_source"] = route["_source"] + f"#subset={','.join(wanted)}"
    return route


class CameraNode(Node):
    def __init__(self, run):
        super().__init__("c4_patrol_worker", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.args = SimpleNamespace(vision_port=8871)
        self.run_dir = run
        self.manager_dir = run / "manager"
        self.pause_event = threading.Event()
        self.stop_event = threading.Event()
        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.latest_image = None
        self.driver = PatrolDriver(self)
        self.create_subscription(Image, "/inspection/camera/image", self.on_image,
                                 qos_profile_sensor_data)

    def on_image(self, message):
        self.driver.latest_image = message

    def stop_requested(self):
        return self.stop_event.is_set() or (self.run_dir / "control/stop_state.json").exists()

    def pause_requested(self):
        # Also honours a W2.60 pause flag left by a resume_home leg.
        return ((self.pause_event.is_set() or (self.manager_dir / "pause.request").exists())
                and not self.stop_requested())


class PatrolDriver(RosDriver):
    def __init__(self, node):
        super().__init__(node)
        self.run = node.run_dir
        self.operator = c2.Operator(self.run)
        self.log = (self.run / "patrol" / "phase-a.jsonl").open("a", encoding="utf-8", buffering=1)
        self.last_station = "HOME"
        self.offset = None
        self.scene = None
        self.windows = {}
        self.leg_number = 0
        self.window_number = 0

    def event(self, event, **data):
        self.log.write(json.dumps({"event": event, "monotonic": monotonic(), **data},
                                  ensure_ascii=False) + "\n")
        self.log.flush()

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
                                        "target": {"kind": "point", "x": target[0], "y": target[1],
                                                   "yaw": target[2]}})
            if not draft.get("ok"):
                raise RuntimeError(f"draft rejected: {draft}")
            answer = self.operator.call({**base, "op": "preview", "revision": draft["revision"]},
                                        timeout=50)
            if answer.get("ok"):
                plan = answer["plan"]
                self.event("preview", plan_id=plan["plan_id"], length_m=plan["length_m"],
                           goal=plan["goal_pose"])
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
        # W2.60 builds every station goal with nav_timeout_s=st.get(...), which is
        # an explicit None for routes without that key; its via_home leg passes it
        # with `.get(..., 240.0)` (a default that does not cover None), so float()
        # raises.  Accept the value here and substitute the W2.60 default.
        timeout_s = float(timeout_s) if timeout_s else 240.0
        name = goal["name"]
        target = (*goal["map"], goal.get("yaw"))
        if not via_home and self._at_station(target):
            # The AI/teleop leg may leave the robot standing on this station.
            # The operator rejects a preview that close ("请选择与机器人当前位置
            # 有足够距离的目标"), which would burn the retry budget and escalate to
            # a via-HOME detour.  Arriving is what the checkpoint means, so count
            # it as reached -- but only when the pose is genuinely on the station.
            self.leg_number += 1
            path = self.run / "patrol" / f"leg_{self.leg_number:02d}_{name}.json"
            c2.write_json(path, {"to": name, "ok": True, "already_at_station": True,
                                 "target_map": {"x": target[0], "y": target[1], "yaw": target[2]}})
            self.event("already_at_station", station=name, via_home=via_home)
            self.last_station = name
            print(f"navigation {name} already at station; no new goal sent", flush=True)
            return manager.NavOutcome(ok=True, status=4, duration_s=0.0)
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
                pause_sent = self.operator.call({"op": "pause", "run_id": self.run.name},
                                                timeout=10).get("ok")
                self.event("pause_request", accepted=bool(pause_sent), goal=name)
            if phase in {"arrived", "review_required"} and state.get("sample_at", 0) >= sent:
                break
            sleep(0.1)
        else:
            self.request_stop()
            return manager.NavOutcome(timed_out=True, stopped=True)
        # W2.60's via-HOME leg has no 'yaw' in its goal (the operator derives the
        # heading), so judge that leg against the heading the plan actually took.
        judge = target if target[2] is not None else (*target[:2], plan["goal_pose"]["yaw"])
        record = c4.analyse_leg(self.run, plan, c2.load_events(self.run), state, sent,
                                monotonic(), self.offset, judge, self.last_station, name)
        record["via_home"] = via_home
        record["yaw_target_unspecified"] = target[2] is None
        c2.write_json(path, record)
        status = record["action"]["terminal_status"]
        paused = bool(pause_sent and status == 5 and state.get("restful") and state.get("owner") is None)
        if record["ok"]:
            self.last_station = name
        print(f"navigation {name} status={status} ok={record['ok']} checks={record['checks']}",
              flush=True)
        return manager.NavOutcome(ok=record["ok"], status=status, paused=paused,
                                  duration_s=round(self.now() - started_sim, 3),
                                  pose=(state.get("settle") or {}).get("final_pose"))

    def settle(self, *, watch=None, max_s=12.0):
        state = c2.read_state(self.run)
        return (state.get("settle") or {}).get("joint_window_s")

    def _at_station(self, target, tolerance_m=0.12, tolerance_yaw=0.15):
        # state.json only carries a pose sample younger than 0.85 s, and only
        # while the operator is restful with no owner -- so an "already there"
        # verdict cannot come from a stale TF sample or from a robot that is
        # still being driven.  The bounds are tighter than both the operator's
        # 0.15 m "too close" rejection and window_frames' 0.15 m / 0.18 rad
        # acceptance, so skipping the leg can never starve the observation.
        state = c2.read_state(self.run)
        if state.get("owner") is not None or state.get("restful") is not True:
            return False
        pose = state.get("pose") or {}
        try:
            x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose["yaw"])
        except (KeyError, TypeError, ValueError):
            return False
        if math.hypot(x - target[0], y - target[1]) > tolerance_m:
            return False
        # HOME carries no yaw in the route (W2.60's hgoal has no 'yaw' key), so an
        # absent target yaw means "position suffices".
        return target[2] is None or abs(wrap(yaw - target[2])) <= tolerance_yaw

    def request_vision_restart(self, station=None):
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
        records = self.run / "vision" / "records.jsonl"
        if not records.is_file():
            return frames
        with records.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.endswith("\n"):
                    break
                try:
                    frame = json.loads(line)
                except ValueError:
                    continue
                stamp = frame["sim_stamp"]
                if stamp < start or stamp > end or stamp in stamps or not frame["tf"]["ok"]:
                    continue
                pose = frame["tf"]["map"]
                if (math.dist([pose["x"], pose["y"]], station["map"]) > 0.15
                        or abs(wrap(pose["yaw"] - station["yaw"])) > 0.18):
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


class Worker:
    def __init__(self, run):
        self.run = run
        self.node = CameraNode(run)
        self.driver = self.node.driver
        self.driver.offset = [0.0, 0.0]
        self.driver.scene = load_scene()
        self.engine = None
        self.engine_thread = None
        self.engine_route = None
        self.engine_mode = None
        self.last_seq = 0
        self.status = {"state": "STARTING", "seq_seen": 0, "engine": None,
                       "mode": None, "updated": 0.0}
        self.started_wall = monotonic()
        # Station states survive engine generations (a HOME-leg pause ends the
        # engine; a later resume runs a HOME-only engine and must not reset
        # the visible 4/4 progress).
        self.stations_snapshot = {}
        self.completed_snapshot = []
        self.home_paused = False

    # ------------------------------------------------------------- control --
    def status_write(self):
        engine = self.engine
        if engine is not None:
            try:
                self.stations_snapshot.update(
                    {name: row.get("state") for name, row in engine.stations_state.items()})
                for name in engine.completed:
                    if name not in self.completed_snapshot:
                        self.completed_snapshot.append(name)
            except Exception:                      # snapshot only; never fatal
                pass
        order = [s["name"] for s in (self.engine_route or {}).get("stations", [])]
        stations = {name: self.stations_snapshot.get(name, "PENDING") for name in order}
        self.status.update({
            "seq_seen": self.last_seq,
            "pause_requested": self.node.pause_event.is_set(),
            "stop_latched": (self.run / "control/stop_state.json").exists(),
            "engine_alive": bool(self.engine_thread and self.engine_thread.is_alive()),
            "engine_phase": engine.phase if engine else None,
            "engine_step": (engine.recovery or {}).get("state") if engine else None,
            "mode": self.engine_mode,
            "route": order,
            "station_order": order,
            "stations": stations,
            "completed": list(self.completed_snapshot),
            "home_paused": bool(self.home_paused),
            "label": self.status.get("label"),
            "updated_monotonic": monotonic(),
        })
        write_json(self.run / "control/patrol_status.json", self.status)

    def apply(self, command):
        op = command.get("op")
        if op in ("start", "resume_home"):
            if self.engine_thread and self.engine_thread.is_alive():
                self.status.update({"state": "REJECTED", "error": "巡检任务仍在运行"})
                return
            if op == "start":
                self.engine_route = subset_route(command.get("stations"))
                self.engine_mode = str(command.get("mode") or "PATROL")
                self.driver.last_station = "HOME"
                self.driver.windows = {}
                self.stations_snapshot = {}
                self.completed_snapshot = []
                self.status["label"] = command.get("label")
            else:
                # A pause during the final HOME leg ends the W2.60 engine
                # (STOPPED); the observed stations are done, only HOME is left.
                home = base_route()["home"]
                self.engine_route = {"home": home, "stations": [],
                                     "_source": "resume_home"}
            self.home_paused = False
            self.node.pause_event.clear()
            (self.run / "manager" / "pause.request").unlink(missing_ok=True)
            policy = manager.load_policy(W260 / "config/w260_manager.yaml")
            policy.faults.max_consecutive = 1
            self.engine = manager.MissionEngine(self.engine_route, self.run, policy=policy,
                                                driver=self.driver)
            self.engine.watch = self.driver.watch
            self.node.engine = self.engine
            self.status.update({"state": "RUNNING", "error": None,
                                "started_at": command.get("requested_at")})
            self.engine_thread = threading.Thread(target=self._mission, name="c4-mission", daemon=True)
            self.engine_thread.start()
        elif op == "pause":
            self.node.pause_event.set()
            marker = self.run / "manager" / "pause.request"
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.write_text(json.dumps({"requested_at": command.get("requested_at")}) + "\n",
                              encoding="utf-8")
            self.status.update({"state": "PAUSED" if self.engine_thread and self.engine_thread.is_alive()
                                else "IDLE", "paused_at": command.get("requested_at")})
        elif op == "resume":
            self.node.pause_event.clear()
            (self.run / "manager" / "pause.request").unlink(missing_ok=True)
            self.status.update({"state": "RUNNING", "resumed_at": command.get("requested_at")})
        else:
            self.status.update({"state": "REJECTED", "error": f"unknown op {op}"})

    def _mission(self):
        try:
            summary = self.engine.run()
            state = summary["state"]
            engine = self.engine
            station_names = [row["name"] for row in engine.stations] if engine else []
            # W2.60 finishes a paused HOME leg as STOPPED (terminal).  When every
            # observed station is already done, that is a pause with only the
            # return-home leg left -- resume re-runs that HOME leg instead of
            # reporting a failed/stopped mission.
            home_paused = (state == "STOPPED" and self.node.pause_event.is_set()
                           and not self.node.stop_requested()
                           and all(name in engine.completed for name in station_names))
            self.home_paused = bool(home_paused)
            self.status.update({"state": state, "mission_ok": state == "COMPLETED",
                                "home_paused": bool(home_paused)})
        except Exception as error:                      # reported, never hidden
            self.status.update({"state": "FAILED", "error": f"{type(error).__name__}: {error}"})
        finally:
            write_json(self.run / "control/patrol_status.json", self.status)

    # ---------------------------------------------------------------- main --
    def warmup(self):
        until = monotonic() + 150
        datum = None
        while monotonic() < until:
            if self.node.stop_requested():
                raise RuntimeError("STOP latched during patrol worker warmup")
            if datum is None:
                datum = (read_json(self.run / "map.json", {}) or {}).get("datum")
                if datum:
                    self.driver.offset = [-float(datum[0]), -float(datum[1])]
            if (datum and self.driver.now() > 0 and self.driver.latest_image is not None
                    and self.driver._pose_map(timeout=0) is not None):
                return
            sleep(0.2)
        raise RuntimeError("camera, clock, map or localization warmup interrupted")

    def serve(self):
        # One MultiThreadedExecutor, spinning in its own thread: the command
        # loop below must never be the only spinner (a single spin_once at
        # 10 Hz starves TF, odometry and camera callbacks the engine needs).
        # (Named serve(), not run(): self.run holds the run directory Path.)
        executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
        executor.add_node(self.node)
        spin_thread = threading.Thread(target=executor.spin, name="c4-spin", daemon=True)
        spin_thread.start()
        try:
            self.warmup()
            self.status.update({"state": "IDLE", "error": None})
            write_json(self.run / "control/patrol_status.json", self.status)
            (self.run / "control/patrol_worker_ready.json").write_text(
                json.dumps({"run_id": self.run.name, "monotonic": monotonic()}) + "\n",
                encoding="utf-8")
            while rclpy.ok() and not self.node.stop_requested():
                command = read_json(self.run / "control/patrol_cmd.json", {})
                seq = command.get("seq")
                if isinstance(seq, int) and seq > self.last_seq:
                    self.last_seq = seq
                    try:
                        self.apply(command)
                    except Exception as error:
                        self.status.update({"state": "REJECTED",
                                            "error": f"{type(error).__name__}: {error}"})
                self.status_write()
                sleep(0.1)
            # STOP latched or rclpy shut down: let the engine observe the latch.
            deadline = monotonic() + 60
            while self.engine_thread and self.engine_thread.is_alive() and monotonic() < deadline:
                sleep(0.1)
            self.status.update({"state": "STOPPED" if self.node.stop_requested()
                                else self.status.get("state")})
            self.status_write()
        finally:
            executor.shutdown(timeout_sec=5.0)
            if spin_thread.is_alive():
                spin_thread.join(timeout=5.0)


def main(run_dir):
    run = Path(run_dir).resolve()
    (run / "patrol").mkdir(parents=True, exist_ok=True)
    if not (run / "control").is_dir():
        raise SystemExit("run directory is missing control/")
    rclpy.init()
    worker = Worker(run)
    try:
        worker.serve()
    finally:
        try:
            worker.driver.log.close()
        except Exception:
            pass
        rclpy.try_shutdown()
        worker.node.destroy_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
