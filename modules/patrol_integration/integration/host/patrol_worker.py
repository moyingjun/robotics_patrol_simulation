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
import os
from pathlib import Path
import socket
import shutil
import sys
from uuid import uuid4
from copy import deepcopy
from task_evidence import RecordTail, select_window, task_root, bind_inventory, save_report, atomic_json
from status_json import json_safe, on_station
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
from nav_msgs.msg import Odometry
from nav2_msgs.msg import CollisionMonitorState
import tf2_ros

HERE = Path(__file__).resolve().parent
ART = HERE.parents[2]
W257 = ART / "inventory_mapping"
W260 = ART / "mission_manager"
C2 = ART / "navigation_operator/host"
C3 = ART / "station_observation"
sys.path[:0] = [str(W260 / "src"), str(W257 / "src"), str(C2), str(C3), str(HERE)]
if os.environ.get("W268_SCENE") in {"qr", "qr-anomaly", "qr-backup", "qr-random", "stock"}:
    sys.path.insert(0, str(ART / "warehouse_scenarios"))
    from warehouse_identity import annotate_frames, verify as verify_labels
else:
    annotate_frames = verify_labels = None
import w260_manager as manager
from w260_patrol_node import RosDriver
import driver_c2 as c2
import driver_c5 as c4
import patrol_engine
from inventory import commit
from acceptance_brief import brief


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path, value):
    atomic_json(path, value)


def write_status(run, status):
    """Write control/patrol_status.json without ever killing the worker.

    The status is live telemetry, not evidence: a value the JSON round-trip
    check rejects (a tuple, a non-string key, a NaN) must be normalised rather
    than be allowed to raise out of the serve loop, which is how the previous
    run lost its terminal state.
    """
    try:
        atomic_json(run / "control/patrol_status.json", json_safe(status))
    except (OSError, ValueError) as error:
        print(f"status write skipped: {type(error).__name__}: {error}", flush=True)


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
        self.engine = None
        self.odom_sample = None
        self.collision_action = None
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, "/collision_monitor_state",
                                 self.on_collision, qos_profile_sensor_data)
        self.driver = PatrolDriver(self)
        self.create_subscription(Image, "/inspection/camera/image", self.on_image,
                                 qos_profile_sensor_data)

    def on_odom(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        t = message.twist.twist
        self.odom_sample = (monotonic(), p.x, p.y, yaw, t.linear.x, t.angular.z)

    def on_collision(self, message):
        self.collision_action = message.action_type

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
        self.first_plan = None
        self.evidence_root = self.run
        self.task_id = None
        self.task_mode = "PATROL"
        self.target_slots = set()
        self.observations = []
        self.records = RecordTail(self.run / "vision/records.jsonl")
        self.capture_thread = None

    def _save_raw(self, station, index):
        saved = super()._save_raw(station, index)
        if saved and self.evidence_root != self.run:
            folder = self.evidence_root / "patrol/raw"
            folder.mkdir(parents=True, exist_ok=True)
            shutil.copy2(self.run / "patrol/raw" / saved["file"], folder / saved["file"])
            with (folder / "meta.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(saved, ensure_ascii=False) + "\n")
        return saved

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

    def finish_unreached_home(self):
        self.request_stop()
        return "STOP_LATCH_REQUESTED"

    def navigation_idle(self, state):
        return (state.get("run_id") == self.run.name
                and 0 <= monotonic() - state.get("sample_at", 0) < 1
                and state.get("restful") is True and state.get("arbiter_ready") is True
                and state.get("pose") and state.get("owner") is None
                and state.get("active_uuid") is None
                and state.get("phase") in {"ready", "arrived", "draft", "preview", "review_required"})

    @staticmethod
    def station_alternates(station):
        if station.get("target") not in {"A1", "A2", "B1", "B2"}:
            return []
        direction = 1 if math.sin(station["yaw"]) > 0 else -1
        x, y = station["map"]
        forward = .58 * direction
        alternates = [
            {**station, "map": [x + dx, y + forward],
             "yaw": math.atan2(2.6 * direction - forward, -dx), "alternate": label}
            for label, dx in (("LEFT", -.54 * direction), ("RIGHT", .54 * direction))
        ]
        if station["target"] == "B1":
            # D's approach corridor can be occupied in front of the nominal pose.
            # Try the aisle side first; the normal Nav2 and arrival checks still apply.
            dx, retreat = -.54, -.55 * direction
            alternates[0] = {**station, "map": [x + dx, y + retreat],
                             "yaw": math.atan2(2.6 * direction - retreat, -dx),
                             "alternate": "AISLE_SIDE"}
        return alternates

    def aisle_recovery_goal(self, home):
        # This warehouse has a centre aisle parallel to the map X axis.
        state = c2.read_state(self.run)
        if not self.navigation_idle(state):
            return None
        pose = state["pose"]
        x, y = pose.get("x"), pose.get("y")
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y)):
            return None
        hx, hy = home["map"]
        dx = max(-.65, min(.65, hx - x))
        dy = max(-.30, min(.30, hy - y))
        if math.hypot(dx, dy) < .35:
            return None
        return {"name": "AISLE_RECOVERY", "map": [x + dx, y + dy],
                "yaw": math.atan2(dy, dx), "max_plan_length_m": 1.25}

    def plan(self, target):
        if self.first_plan is not None:
            plan, self.first_plan = self.first_plan, None
            pose = plan["goal_pose"]
            if (math.hypot(pose["x"]-target[0], pose["y"]-target[1]) > .01
                    or abs(wrap(pose["yaw"]-target[2])) > .01
                    or monotonic() >= plan["expires"]):
                raise RuntimeError("首段路线与预览不一致或已过期，请重新预览。")
            self.event("preview_consumed", plan_id=plan["plan_id"])
            return plan
        deadline = monotonic() + 18
        last = None
        while monotonic() < deadline:
            state = c2.read_state(self.run)
            if self.node.stop_requested() or self.node.pause_requested():
                return None
            if not self.navigation_idle(state):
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

    def navigate(self, goal, *, watch=None, timeout_s=120.0, via_home=False, obstacle_retry=True):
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
            self.first_plan = None  # Stationary first visit consumes its preview too.
            # The AI/teleop leg may leave the robot standing on this station.
            # The operator rejects a preview that close ("请选择与机器人当前位置
            # 有足够距离的目标"), which would burn the retry budget and escalate to
            # a via-HOME detour.  Arriving is what the checkpoint means, so count
            # it as reached -- but only when the pose is genuinely on the station.
            self.leg_number += 1
            path = self.evidence_root / "patrol" / f"leg_{self.leg_number:02d}_{name}.json"
            c2.write_json(path, {"to": name, "ok": True, "already_at_station": True,
                                 "target_map": {"x": target[0], "y": target[1], "yaw": target[2]}})
            self.event("already_at_station", station=name, via_home=via_home)
            self.last_station = name
            print(f"navigation {name} already at station; no new goal sent", flush=True)
            return manager.NavOutcome(ok=True, status=4, duration_s=0.0,
                                      pose=c2.read_state(self.run).get("pose"))
        self.leg_number += 1
        path = self.evidence_root / "patrol" / f"leg_{self.leg_number:02d}_{name}.json"
        started_sim = self.now()
        try:
            plan = self.plan(target)
        except (OSError, ValueError, RuntimeError) as exc:
            c2.write_json(path, {"to": name, "ok": False, "error": str(exc)})
            return manager.NavOutcome(rejected=True, detail={"reason": "PLANNING_FAILED",
                                                              "error": str(exc)})
        if self.node.stop_requested():
            self.request_stop()
            return manager.NavOutcome(stopped=True)
        if self.node.pause_requested():
            return manager.NavOutcome(paused=True)
        if plan is None:
            return manager.NavOutcome(paused=True)
        max_length = goal.get("max_plan_length_m")
        if max_length is not None:
            length = plan.get("length_m")
            if type(length) not in (int, float) or not 0 < length <= max_length:
                c2.write_json(path, {"to": name, "plan": plan, "ok": False,
                                     "error": "AISLE_PATH_TOO_LONG"})
                return manager.NavOutcome(rejected=True, detail={"reason": "AISLE_PATH_TOO_LONG"})
        if not self.navigation_idle(c2.read_state(self.run)):
            return manager.NavOutcome(rejected=True, detail={"reason": "EXECUTOR_NOT_IDLE"})
        try:
            sent = c2.confirm_leg(self.operator, self.run, plan, self.log)
        except RuntimeError as exc:
            c2.write_json(path, {"to": name, "plan": plan, "ok": False, "error": str(exc)})
            return manager.NavOutcome(rejected=True)
        except (OSError, ValueError):
            self.request_stop()
            raise
        deadline = monotonic() + min(float(timeout_s), 75.0)
        pause_sent = False
        recovery = None
        anchor = None
        active_uuid = None
        last_progress = monotonic()
        while monotonic() < deadline:
            state = c2.read_state(self.run)
            phase = state.get("phase")
            if self.node.stop_requested():
                self.request_stop()
                return manager.NavOutcome(stopped=True)
            if (phase in {"arrived", "review_required"} and state.get("sample_at", 0) >= sent
                    and self.navigation_idle(state)):
                break
            now = monotonic()
            uid = state.get("active_uuid")
            if phase == "navigating" and uid and 0 <= now - state.get("sample_at", 0) < 1:
                if uid != active_uuid:
                    active_uuid, anchor, last_progress = uid, None, now
                sample = self.node.odom_sample
                if sample and now - sample[0] < .75:
                    if anchor is None or math.hypot(sample[1]-anchor[1], sample[2]-anchor[2]) >= .07:
                        anchor, last_progress = sample, now
                    elif (state.get("pose")
                          and math.hypot(state["pose"]["x"]-target[0], state["pose"]["y"]-target[1]) < .22
                          and abs(wrap(sample[3]-anchor[3])) >= .18):
                        anchor, last_progress = sample, now
                    blocked = self.node.collision_action == CollisionMonitorState.STOP
                    quiet = abs(sample[4]) < .025 and abs(sample[5]) < .12
                    if now - last_progress >= (4 if blocked else 10):
                        recovery = "COLLISION_MONITOR_STOP" if blocked else (
                            "STALLED_STATIONARY" if quiet else "STALLED_NO_DISPLACEMENT")
                elif now - last_progress >= 10:
                    recovery = "ODOMETRY_UNAVAILABLE"
                if not pause_sent and (self.node.pause_requested() or recovery or now >= deadline - 3):
                    if not self.node.pause_requested() and not recovery:
                        recovery = "NAV_TIMEOUT"
                    try:
                        answer = self.operator.call({"op": "pause", "run_id": self.run.name}, timeout=5)
                    except (OSError, ValueError):
                        self.request_stop()
                        return manager.NavOutcome(stopped=True, result_pending=True,
                                                  detail={"reason": "CANCEL_REQUEST_UNCONFIRMED"})
                    pause_sent = bool(answer.get("ok"))
                    self.event("pause_request", accepted=pause_sent, goal=name, reason=recovery,
                               uuid=uid, odom=sample, collision_action=self.node.collision_action)
                    if pause_sent:
                        deadline = monotonic() + 30
            sleep(0.1)
        else:
            self.request_stop()
            return manager.NavOutcome(timed_out=True, stopped=True, result_pending=True,
                                      detail={"reason": "TERMINAL_OR_SETTLE_UNCONFIRMED"})
        # W2.60's via-HOME leg has no 'yaw' in its goal (the operator derives the
        # heading), so judge that leg against the heading the plan actually took.
        judge = target if target[2] is not None else (*target[:2], plan["goal_pose"]["yaw"])
        events = c2.load_events(self.run)
        record = c4.analyse_leg(self.run, plan, events, state, sent,
                                monotonic(), self.offset, judge, self.last_station, name)
        record["via_home"] = via_home
        record["yaw_target_unspecified"] = target[2] is None
        status = record["action"]["terminal_status"]
        uuid = record["action"]["uuid"]
        proof = state.get("settle") or {}
        if active_uuid or uuid:
            if (not uuid or (active_uuid and uuid != active_uuid) or status not in {4, 5, 6}
                    or proof.get("uuid") != uuid or proof.get("terminal") != status
                    or proof.get("joint_window_s", 0) < 2):
                self.request_stop()
                return manager.NavOutcome(stopped=True, result_pending=True,
                                          detail={"reason": "TERMINAL_OR_SETTLE_UNCONFIRMED"})
        paused = bool(pause_sent and status == 5 and self.node.pause_requested())
        reason = recovery or next((row["event"] for row in record["rejections"]), None)
        if not reason and not record["ok"]:
            reason = {4: "ARRIVAL_CHECK_FAILED", 5: "NAV_CANCELED", 6: "NAV_ABORTED"}.get(
                status, "DISPATCH_FAILED")
        record["recovery_reason"] = reason
        c2.write_json(path, record)
        obstacle = read_json(self.run / "telemetry/obstacle_demo.json", {})
        if not obstacle.get("active"):
            active_obstacles = [item for item in obstacle.get("instances", [])
                                if item.get("active") and item.get("pose_confirmed")]
            if active_obstacles:
                obstacle = max(active_obstacles, key=lambda item: item.get("spawned_at") or 0)
        if (obstacle_retry and status == 5 and not paused and uuid
                and state.get("restful") is True and state.get("owner") is None
                and (record.get("settle_official") or {}).get("joint_window_s", 0) >= 2
                and obstacle.get("run_id") == self.run.name and obstacle.get("active")
                and obstacle.get("pose_confirmed")
                and any(row.get("event") == "route_invalidated" and row.get("uuid") == uuid
                        for row in events)):
            path_record = self.run / "telemetry/obstacle_detour.json"
            progress = {"run_id": self.run.name, "spawned_at": obstacle["spawned_at"],
                        "target": name, "old_uuid": uuid, "old_plan_hash": plan["plan_hash"],
                        "old_leg": path.name, "phase": "REPLANNING"}
            c2.write_json(path_record, progress)
            if self.node.engine and self.task_mode == "PATROL":
                self.node.engine._journal("NAV_RECOVERY", station=name, attempt=2,
                                          strategy="DYNAMIC_REPLAN", reason=reason, uuid=uuid)
            outcome = self.navigate(goal, watch=watch, timeout_s=timeout_s,
                                    via_home=via_home, obstacle_retry=False)
            retry_path = self.evidence_root / "patrol" / f"leg_{self.leg_number:02d}_{name}.json"
            retry = read_json(retry_path, {})
            new_hash = (retry.get("plan") or {}).get("plan_hash")
            c2.write_json(path_record, {**progress, "new_leg": retry_path.name,
                                       "new_plan_hash": new_hash, "new_uuid": (retry.get("action") or {}).get("uuid"),
                                       "phase": "DETOUR_COMPLETE" if outcome.ok and new_hash
                                       and new_hash != plan["plan_hash"] else "RETRY_UNCONFIRMED"})
            return outcome
        if record["ok"]:
            self.last_station = name
        print(f"navigation {name} status={status} ok={record['ok']} checks={record['checks']}",
              flush=True)
        return manager.NavOutcome(ok=record["ok"], status=status, paused=paused,
                                  duration_s=round(self.now() - started_sim, 3),
                                  pose=proof.get("final_pose"),
                                  detail={"reason": reason, "uuid": uuid})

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
        if not self.navigation_idle(state):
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

    def _station_anchor(self, station):
        """(x, y, yaw|None) of a station, or None when the route lacks a pose."""
        try:
            pose = station["map"]
            return (float(pose[0]), float(pose[1]),
                    None if station.get("yaw") is None else float(station["yaw"]))
        except (KeyError, TypeError, ValueError, IndexError):
            return None

    def reacquire_station(self, station):
        """One re-drive attempt toward the station anchor, with an explicit outcome.

        A pause cancels the in-flight goal and hands control to the operator.
        If the robot is driven (or an obstacle recovery pushes it) away from the
        anchor, the observation window accepts no frame because every frame
        fails the 0.15 m / 0.18 rad gate.  The engine bounds how many times this
        is called (REACQUIRE_MAX_ATTEMPTS) and treats a failed attempt as a
        navigation failure, never as an observation result.

        Returns (ok, detail); ``detail["phase"]`` is one of
        ON_ANCHOR, OPERATOR_ACTIVE, STOP_REQUESTED, REACQUIRED, NAV_FAILED.
        """
        anchor = self._station_anchor(station)
        if anchor is None:
            return True, {"phase": "ON_ANCHOR", "skipped": "no_anchor"}
        state = c2.read_state(self.run)
        if state.get("owner") is not None or state.get("restful") is not True:
            # The operator still holds the controller; do not fight for it.
            return False, {"phase": "OPERATOR_ACTIVE"}
        if on_station(state.get("pose") or {}, anchor):
            return True, {"phase": "ON_ANCHOR"}

        pose = state.get("pose") or {}
        detail = {"phase": "NAV_FAILED", "anchor": list(anchor),
                  "pose": {k: pose.get(k) for k in ("x", "y", "yaw")}}
        self.event("station_reacquire", station=station["name"], reason="off_anchor",
                   anchor=list(anchor), pose=detail["pose"])
        goal = {"name": station["name"], "map": list(anchor[:2]), "yaw": anchor[2],
                "nav_timeout_s": station.get("nav_timeout_s")}
        nav = self.navigate(goal, timeout_s=goal["nav_timeout_s"])
        detail.update({"nav_ok": bool(nav.ok), "nav_status": nav.status,
                       "nav_stopped": bool(nav.stopped), "nav_paused": bool(nav.paused),
                       "nav_rejected": bool(nav.rejected), "nav_timed_out": bool(nav.timed_out)})
        if nav.stopped and not nav.paused:
            detail["phase"] = "STOP_REQUESTED"
            return False, detail
        if nav.paused:
            detail["phase"] = "OPERATOR_ACTIVE"
            return False, detail
        if not nav.ok:
            return False, detail
        # Nav2 reported success; confirm the operator's own pose is also on the
        # anchor before trusting it (an AMCL jump is not a reached station).
        check = c2.read_state(self.run)
        if on_station(check.get("pose") or {}, anchor):
            detail["phase"] = "REACQUIRED"
            return True, detail
        detail["phase"] = "NAV_FAILED"
        detail["reason"] = "ARRIVED_OFF_ANCHOR"
        return False, detail

    def observe(self, station, *, watch=None, attempt=1, cancel=None, ignore_pause=False):
        result = self._observe(station, watch=watch, attempt=attempt, cancel=cancel,
                               ignore_pause=ignore_pause)
        if not result.ok or verify_labels is None:
            return result
        receipt = self.run / "telemetry/backup_observation.json"
        patrol = self.evidence_root / "patrol"
        auxiliary = patrol / "backup"
        auxiliary.mkdir(exist_ok=True)

        # 备用观察只重查未确认或颜色待复核的货位，已提交的观测继续保留。
        def unresolved():
            rows = read_json(self.evidence_root / "inventory.json", {}).get("slots", [])
            return [row["slot_id"] for row in rows if row["slot_id"] in station["slots"]
                    and (row["state"] == "UNKNOWN" or "COLOR_UNCERTAIN" in
                         (row.get("verification_w268") or {}).get("flags", []))]

        remaining = unresolved()
        if not remaining:
            return result
        used = []
        nominal = next((row for row in base_route()["stations"] if row["name"] == station["name"]), station)
        for alternate in self.station_alternates(nominal):
            if math.dist(alternate["map"], station["map"]) < .1:
                continue
            if self.node.stop_requested() or self.node.pause_requested() or (cancel and cancel()):
                break
            label, yaw = alternate["alternate"], alternate["yaw"]
            target = {**alternate, "name": station["name"] + "_backup_" + label}
            before = self.leg_number
            # 备用位使用独立超时，避免在一次补拍尝试里再次触发绕障重试。
            nav = self.navigate(target, timeout_s=30, obstacle_retry=False)
            for number in range(before + 1, self.leg_number + 1):
                leg = patrol / f"leg_{number:02d}_{target['name']}.json"
                if leg.is_file():
                    leg.replace(auxiliary / leg.name)
            used.append({"side": label, "reached": bool(nav.ok), "nav_status": nav.status,
                         "target_map": target["map"], "reason": None if nav.ok else nav.reason()})
            if nav.stopped or nav.paused:
                result.stopped, result.paused = nav.stopped, nav.paused
                break
            if nav.ok:
                alternate = {**station, "map": target["map"], "yaw": yaw, "observe_s": 8.0,
                             "slots": list(remaining)}
                extra = self._observe(alternate, watch=watch, attempt=attempt, cancel=cancel,
                                      ignore_pause=ignore_pause, backup=True)
                used[-1]["window"] = extra.window
                self.last_station = station["name"]
                remaining = unresolved()
                if extra.stopped or extra.paused:
                    result.stopped, result.paused = extra.stopped, extra.paused
                    break
                if not remaining:
                    break
        payload = {"run_id": self.run.name, "task_id": self.task_id, "station": station["name"],
                   "used": used, "unresolved": remaining,
                   "reason": "备用视角仍未识别" if remaining else "备用视角已补充证据"}
        write_json(receipt, payload)
        write_json(auxiliary / (station["name"] + ".json"), payload)
        result.window["backup"] = payload
        return result

    def _observe(self, station, *, watch=None, attempt=1, cancel=None, ignore_pause=False, backup=False):
        name = station["name"]
        slots = set(station["slots"])
        self.window_number += 1
        tag = f"{self.task_id or 'unbound'}_{name}_{self.window_number:02d}"
        folder = self.evidence_root / "patrol"
        folder.mkdir(parents=True, exist_ok=True)
        canceled = lambda: bool(cancel and cancel())
        paused = lambda: (not ignore_pause and self.node.pause_requested()) or canceled()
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
                if self.node.stop_requested() or paused():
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
            actual_end = min(self.now(), end)
            # Let the perception writer catch up to the capture watermark, up to
            # the existing 0.8 s allowance. Never shorten the observation window.
            flush_start = monotonic()
            while not self.node.stop_requested() and not paused():
                rows = self.records.snapshot(limit=60)
                newest = max((r.get("sim_stamp", 0) for r in rows
                              if type(r.get("sim_stamp")) in (int, float)), default=0)
                if newest >= actual_end or monotonic() - flush_start >= .8:
                    break
                sleep(.04)
            out.stopped = self.node.stop_requested()
            out.paused = bool(paused())
            if out.stopped:
                self.request_stop()
            scan_start = monotonic()
            frames = self.window_frames(station, slots, start, actual_end)
            if annotate_frames:
                annotate_frames(frames, raw, self.evidence_root / "patrol/raw")
            scan_wall = monotonic() - scan_start
            health = self.vision_health()
            out.frames = len(frames)
            out.raw_saved = len(raw)
            out.decidable_slots = len({sid for row in frames for sid, present in row["decidable_slots"].items()
                                       if present})
            out.vision_ok = health.ok
            out.vision_age_s = health.age_s
            policy = (self.node.engine.policy.observation if getattr(self.node, "engine", None)
                      else manager.ObservationPolicy())
            out.ok = (not out.stopped and not out.paused and actual_end >= end and health.ok
                      and len(frames) >= policy.min_frames and len(raw) >= policy.min_raw)
            window_name = f"window_{tag}.json"
            c2.write_json(folder / window_name, frames)
            out.window = {"t0_sim": start, "t1_sim": actual_end, "attempt": attempt,
                          "frames": len(frames), "raw_saved": len(raw), "window_file": window_name,
                          "raw_files": [r["file"] for r in raw],
                          "marker_ids": sorted({row["marker_id"] for frame in frames
                                                for row in frame["markers"]})}
            commit_start = monotonic()
            if out.ok:
                trial = {**self.windows, name: [*self.windows.get(name, []), *frames] if backup else frames}
                inventory = commit(self.evidence_root, trial, self.scene)
                if verify_labels:
                    verify_labels(inventory, trial)
                inventory = bind_inventory(self.run, self.task_id, self.task_mode, inventory,
                                           trial, self.target_slots)
                self.windows = trial
                self.event("inventory_committed", station=name, counts=inventory["counts"],
                           identities=inventory["identity_counts"])
            timing = {"capture_sim_s": round(actual_end-start, 3),
                      "flush_wall_s": round(scan_start-flush_start, 4),
                      "window_scan_wall_s": round(scan_wall, 4),
                      "commit_wall_s": round(monotonic()-commit_start, 4),
                      "total_wall_s": round(monotonic()-starts_wall, 4)}
            out.window["timing"] = timing
            observation = {"station": name, "target_slots": sorted(slots), "ok": bool(out.ok),
                           "stopped": bool(out.stopped), "paused": bool(out.paused), **out.window}
            observation["supplemental"] = backup
            if not backup or out.ok:
                self.observations.append(observation)
                write_json(folder / "observations.json", self.observations)
            self.event("observation_end", station=name, ok=out.ok, **out.window)
            print(f"observation {name} ok={out.ok} frames={len(frames)} raw={len(raw)} "
                  f"marker_ids={out.window['marker_ids']}", flush=True)
            return out
        finally:
            (folder / "active_window.json").unlink(missing_ok=True)

    def window_frames(self, station, slots, start, end):
        return select_window(self.records.snapshot(), station, slots, start, end)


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
        self.capture_thread = None
        self.ai_windows = {}
        self.ai_observations = {}
        self.ai_targets = {}
        self.observed_summary = None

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
        # A finished patrol must still explain itself: the terminal reason, the
        # stations that produced no evidence, and why.  Without this the panel
        # shows a stale "RUNNING/STOPPED" line and hides a breaker abort.
        reason = getattr(engine, "terminal_reason", None) if engine is not None else None
        degraded = {}
        note = None
        if engine is not None:
            try:
                degraded = patrol_engine.station_notes(
                    engine.stations_state, getattr(engine, "anchor_gate", {}))
            except Exception:
                degraded = {}
            if reason:
                note = patrol_engine.terminal_note(
                    getattr(engine, "phase", None),
                    nav_failed=bool(getattr(engine, "nav_failed_after_reacquire", None)),
                    missing=[name for name in order if name not in self.completed_snapshot],
                    budget_exhausted=bool(getattr(engine, "observation_budget_exhausted", False)),
                    reason=reason)
                note = note or manager.human_reason(reason)
            elif getattr(engine, "phase", None) == "COMPLETED":
                note = patrol_engine.terminal_note("COMPLETED")
        operator = c2.read_state(self.run)
        requested = self.node.pause_event.is_set()
        acknowledged = (getattr(engine, "phase", None) == "PAUSED" or self.home_paused)
        ready = (requested and acknowledged and operator.get("restful") is True
                 and operator.get("owner") is None and operator.get("active_uuid") is None)
        if requested and self.status.get("state") in ("PAUSING", "PAUSED"):
            self.status["state"] = "PAUSED" if ready else "PAUSING"
        if self.driver.task_mode == "PATROL":
            self.status["observations"] = deepcopy(self.driver.observations)
        self.status.update({
            "pause_ready": bool(ready),
            "pause_stage": "READY" if ready else "SETTLING" if acknowledged else "CANCEL_REQUESTED" if requested else None,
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
            "missing": [name for name in order if name not in self.completed_snapshot],
            "degraded_reasons": degraded,
            "terminal_reason": reason,
            "terminal_note": note,
            "home_paused": bool(self.home_paused),
            "label": self.status.get("label"),
            "updated_monotonic": monotonic(),
            "capture_active": bool(self.capture_thread and self.capture_thread.is_alive()),
        })
        write_status(self.run, self.status)

    def apply(self, command):
        op = command.get("op")
        if op == "observe":
            self.start_capture(command)
            return
        if self.capture_thread and self.capture_thread.is_alive():
            raise RuntimeError("实际观测仍在收尾，暂不能启动或恢复巡检。")
        if op in ("start", "resume_home"):
            if self.engine_thread and self.engine_thread.is_alive():
                self.status.update({"state": "REJECTED", "error": "巡检任务仍在运行"})
                return
            if self.node.stop_requested() or not self.driver.navigation_idle(c2.read_state(self.run)):
                raise RuntimeError("执行器尚未确认空闲、停稳和控制权释放。")
            if op == "start":
                self.engine_route = subset_route(command.get("stations"))
                self.engine_mode = str(command.get("mode") or "PATROL")
                self.driver.last_station = "HOME"
                self.driver.windows = {}
                self.driver.first_plan = command.get("first_plan")
                self.status["task_id"] = command.get("task_id")
                self.driver.task_id = command["task_id"]
                self.driver.task_mode = "PATROL"
                self.driver.evidence_root = task_root(self.run, command["task_id"])
                (self.driver.evidence_root / "patrol").mkdir(parents=True, exist_ok=True)
                self.driver.observations = []
                self.driver.target_slots = {sid for station in self.engine_route["stations"] for sid in station["slots"]}
                self.observed_summary = None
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
            self.node.manager_dir = self.driver.evidence_root / "manager"
            (self.node.manager_dir / "pause.request").unlink(missing_ok=True)
            policy = manager.load_policy(W260 / "config/w260_manager.yaml")
            policy.faults.max_consecutive = len(self.engine_route["stations"]) + 1
            policy.nav.max_attempts = 4  # primary, replan, two existing observation poses
            self.engine = patrol_engine.RecoveryPatrolEngine(
                self.engine_route, self.driver.evidence_root, policy=policy, driver=self.driver,
                home_approach=base_route()["stations"][0])
            self.engine.watch = self.driver.watch
            self.node.engine = self.engine
            self.status.update({"state": "RUNNING", "error": None,
                                "report_status": None, "report_error": None, "safety_closeout": None,
                                "started_at": command.get("requested_at")})
            self.engine_thread = threading.Thread(target=self._mission, name="c4-mission", daemon=True)
            self.engine_thread.start()
        elif op == "pause":
            self.node.pause_event.set()
            marker = self.node.manager_dir / "pause.request"
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.write_text(json.dumps({"requested_at": command.get("requested_at")}) + "\n",
                              encoding="utf-8")
            self.status.update({"state": "PAUSING" if self.engine_thread and self.engine_thread.is_alive()
                                else "IDLE", "paused_at": command.get("requested_at")})
        elif op == "resume":
            self.node.pause_event.clear()
            (self.node.manager_dir / "pause.request").unlink(missing_ok=True)
            self.status.update({"state": "RUNNING", "resumed_at": command.get("requested_at")})
        else:
            self.status.update({"state": "REJECTED", "error": f"unknown op {op}"})

    def start_capture(self, command):
        task_id, capture_id = command["task_id"], command["capture_id"]
        root = task_root(self.run, task_id)
        task_root(self.run, capture_id)  # Validate both identifiers before using paths.
        destination = self.run / "control/observations" / (capture_id + ".json")
        state = c2.read_state(self.run)
        mode = read_json(self.run / "control/w2_mode.json", {}) or {}
        active = bool(self.engine_thread and self.engine_thread.is_alive())
        problem = None
        if self.capture_thread and self.capture_thread.is_alive():
            problem = "上一份观测仍在采集或收尾。"
        elif mode.get("mode") != "AI" or self.node.stop_requested():
            problem = "AI 模式已变更或安全停止已锁存。"
        elif active and not self.status.get("pause_ready"):
            problem = "巡检执行器尚未暂停并停稳。"
        elif not (state.get("restful") and state.get("pose") and state.get("owner") is None
                  and state.get("active_uuid") is None):
            problem = "未取得最新停稳位姿，不能采集。"
        if problem:
            write_json(destination, {"ok": False, "error": problem,
                "run_id": self.run.name, "task_id": task_id, "capture_id": capture_id})
            return
        def capture():
            driver = self.driver
            fields = ("task_id", "task_mode", "evidence_root", "windows", "observations", "target_slots")
            previous = {key: getattr(driver, key) for key in fields}
            response = {"ok": False, "run_id": self.run.name, "task_id": task_id, "capture_id": capture_id}
            try:
                driver.task_id, driver.task_mode, driver.evidence_root = task_id, "AI", root
                driver.windows = self.ai_windows.setdefault(task_id, {})
                driver.observations = self.ai_observations.setdefault(task_id, [])
                driver.target_slots = self.ai_targets.setdefault(task_id, set())
                driver.target_slots.update(command["target_slots"])
                cancel = lambda: ((self.run / "control/observation_cancel" / (capture_id + ".json")).exists()
                    or (read_json(self.run / "control/w2_mode.json", {}) or {}).get("mode") != "AI")
                outcome = driver.observe(command["station"], cancel=cancel, ignore_pause=True)
                self.ai_windows[task_id] = driver.windows
                response.update({"ok": bool(outcome.ok), "stopped": bool(outcome.stopped),
                    "canceled": bool(outcome.paused), "window": deepcopy(driver.observations[-1]),
                    "error": None if outcome.ok else "采集窗口未完成或有效帧不足；不能判为识别成功。"})
            except Exception as exc:
                response["error"] = f"{type(exc).__name__}: {exc}"
            finally:
                for key, value in previous.items():
                    setattr(driver, key, value)
                write_json(root / ("capture_" + capture_id + ".json"), response)
                write_json(destination, response)
        self.capture_thread = threading.Thread(target=capture, name="b-ai-observation", daemon=True)
        self.capture_thread.start()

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
            if home_paused:
                self.observed_summary = summary
            else:
                if self.observed_summary:
                    summary["stations"] = self.observed_summary["stations"]
                self.finish_report(state, summary)
        except Exception as error:
            message = f"{type(error).__name__}: {error}"
            safety = "STOP_REQUESTED"
            try:
                self.driver.request_stop()
                safety = self.safety_closeout(confirmed_stop_required=True)
            except Exception as stop_error:
                safety = "STOP_FAILED"
                message += f"; STOP: {stop_error}"
            self.status.update(state="FAILED", mission_ok=False, error=message,
                               safety_closeout=safety)
            records = self.engine.stations_state if self.engine else {}
            self.finish_report("FAILED", {"state": "FAILED", "error": message,
                "home_leg": self.engine.home_leg if self.engine else None,
                "stations": [{"station": name, "arrival_pose": record.get("arrival_pose"),
                              "manager": {"last_fault": record.get("last_fault")}}
                             for name, record in records.items()]})
        finally:
            write_status(self.run, self.status)

    # 收尾时保留可核验的停稳结果，便于与任务完成状态分别写入报告。
    def safety_closeout(self, confirmed_stop_required=False):
        deadline = monotonic() + 12
        while monotonic() < deadline:
            receipt = read_json(self.run / "control/cancel_result.json", {})
            quiet = receipt.get("quiet") or {}
            if (receipt.get("phase") == "STOPPED_SETTLED" and receipt.get("ok") is True
                    and not receipt.get("remaining_active") and not receipt.get("issues")
                    and quiet.get("window_s", 0) >= 2
                    and quiet.get("gt_max_displacement_m", 1) < .01
                    and min(quiet.get("gt_samples", 0), quiet.get("odom_samples", 0)) >= 10):
                return "STOPPED_SETTLED"
            if not confirmed_stop_required and self.driver.navigation_idle(c2.read_state(self.run)):
                return "RESTFUL_WITHOUT_OWNER"
            sleep(.1)
        return "STOP_OR_SETTLE_UNCONFIRMED"

    def finish_report(self, state, summary):
        safety = self.status.get("safety_closeout") or self.safety_closeout(
            state == "STOPPED" or self.node.stop_requested())
        if safety == "STOP_OR_SETTLE_UNCONFIRMED" and not self.node.stop_requested():
            try:
                self.driver.request_stop()
                safety = self.safety_closeout(confirmed_stop_required=True)
            except Exception as error:
                safety = "STOP_FAILED"
                self.status["error"] = f"安全停止失败：{error}"
            # Reaching the fallback means the original terminal could not be verified.
            state = "FAILED"
        if state == "FAILED" or safety in {"STOP_FAILED", "STOP_OR_SETTLE_UNCONFIRMED"}:
            state = "FAILED"
            summary["state"] = state
            self.status.update(state=state, mission_ok=False)
        self.status["safety_closeout"] = safety
        report_error = None
        try:
            self.persist_report(state, summary)
        except Exception as error:
            report_error = f"{type(error).__name__}: {error}"
        try:
            brief(self.run, task_root(self.run, self.status["task_id"]), safety, report_error)
        except Exception as error:
            report_error = f"{report_error or '验收简报失败'}; {type(error).__name__}: {error}"
        self.status.update(report_status="FAILED" if report_error else "GENERATED",
                           report_error=report_error)

    def persist_report(self, state, summary):
        task_id = self.status.get("task_id")
        root = task_root(self.run, task_id)
        legs = [read_json(path, {}) for path in sorted((root / "patrol").glob("leg_*.json"))]
        goals = [{"kind": "station", "id": "view:" + row["station"]}
                 for row in summary.get("stations", [])]
        write_json(root / "engine_summary.json", {**summary, "run_id": self.run.name, "task_id": task_id})
        save_report(self.run, task_id, "PATROL", state, goals, legs, self.driver.observations,
                    error=summary.get("error"), return_home=True)

    def drain_tasks(self):
        """Keep the executor alive until both users of camera/TF have exited."""
        self.node.stop_event.set()
        deadline = monotonic() + 60
        while True:
            active = [thread for thread in (self.engine_thread, self.capture_thread)
                      if thread and thread.is_alive()]
            if not active:
                return
            if monotonic() >= deadline:
                self.status.update({"state": "STOPPING", "error": "采集或任务尚未退出，保留相机回调并等待收尾。"})
                self.status_write()
                deadline = monotonic() + 60
            for thread in active:
                thread.join(timeout=.1)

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
            write_status(self.run, self.status)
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
        finally:
            # Both mission and AI capture use this node's TF/camera callbacks.
            # Keep its sole executor alive until both have observed STOP and exited,
            # including warmup/command-loop exceptions. Never publish quiet early.
            self.drain_tasks()
            try:
                if not manager.is_terminal_state(self.status.get("state")):
                    self.status.update({"state": "STOPPED"})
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
