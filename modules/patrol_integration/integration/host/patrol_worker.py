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
from collections import deque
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
_SCORER_SCENE = None   # lazily built SceneW257 for F5 viewpoint scoring


class _ViewpointScene:
    """Minimal adapter: w2691_viewpoints expects one scene object, while
    SceneW257 splits camera/projection (module function + CoreW257) from the
    slot visibility method.  Scoring only; no perception, no motion."""

    def __init__(self, scene, core):
        import w257_scene
        self._scene = scene
        self._core = core
        self._camera_from_robot = w257_scene.camera_from_robot

    def camera_from_robot(self, pose_xy_yaw, z=None):
        return (self._camera_from_robot(pose_xy_yaw) if z is None
                else self._camera_from_robot(pose_xy_yaw, z))

    def slot_rois(self, cam):
        return self._core.slot_rois(self._scene, cam)

    def slot_visible_fraction(self, slot_id, cam):
        return self._scene.slot_visible_fraction(slot_id, cam)

    def visible_with_occluders(self, slot_id, cam, occluders):
        return self._scene.visible_with_occluders(slot_id, cam, occluders)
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
# P0 候选补丁：补拍前的有界可达性守卫（纯逻辑，见 backup_route_guard.py）。
# 正式仓库未合入；仅候选目录内可导入。
try:
    import backup_route_guard
except ImportError:  # 以包方式导入时（modules....host.patrol_worker）
    from . import backup_route_guard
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
        with self.driver._image_lock:
            self.driver._recent_images.append(message)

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
        self._image_lock = threading.Lock()
        self._recent_images = deque(maxlen=6)
        # W2.69.2: what the driver is doing *now* — telemetry only, so an
        # operator/test can time a STOP or PAUSE against a known phase.  It
        # never gates motion.
        self.activity = {"phase": "IDLE", "since_wall": monotonic()}

    def set_activity(self, current, **extra):
        # The positional name must not be `phase`: callers pass a `phase` kwarg
        # of their own (the reacquire detail), and a duplicate keyword would
        # raise TypeError mid-mission (live S4 retry, run ...023740).  The
        # activity name is written last so a caller's `phase` cannot replace
        # the phase the test/workbench triggers on.
        self.activity = {**extra, "since_wall": monotonic(), "phase": current}

    def _pose_map_wait(self, stamp, wait_wall_s=0.45):
        """Wait bounded wall time for image-time TF (same pattern as w257_vision_node)."""
        deadline = monotonic() + wait_wall_s
        while True:
            pose = self._pose_map(stamp=stamp, timeout=0.05)
            if pose:
                return pose
            if monotonic() >= deadline or self.node.stop_requested():
                return None
            sleep(0.05)

    def _save_raw_message(self, station, index, message):
        """Save a specific already-selected Image message with exact image-time TF."""
        if message is None:
            return None, "no_image"
        stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp_s <= self._last_raw_stamp:
            return None, "duplicate_stamp"
        pose = self._pose_map_wait(message.header.stamp, wait_wall_s=0.45)
        if not pose:
            return None, "tf_miss"
        try:
            from w260_patrol_node import decode_image
            import cv2
            bgr = decode_image(message)
        except Exception:
            return None, "decode_err"
        self._last_raw_stamp = stamp_s
        raw_dir = self.node.run_dir / "patrol" / "raw"
        raw_dir.mkdir(parents=True, exist_ok=True)
        fname = "%s_%03d.jpg" % (station, index)
        cv2.imwrite(str(raw_dir / fname), bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        rec = {"file": fname, "station": station,
               "image_stamp_sim": round(stamp_s, 4),
               "tf_map_at_image_stamp": pose,
               "tf_age_sim_s": round(self.now() - stamp_s, 3)}
        with open(raw_dir / "meta.jsonl", "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
        if self.evidence_root != self.run:
            folder = self.evidence_root / "patrol/raw"
            folder.mkdir(parents=True, exist_ok=True)
            shutil.copy2(self.run / "patrol/raw" / rec["file"], folder / rec["file"])
            with (folder / "meta.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(rec, ensure_ascii=False) + "\n")
        return rec, "saved"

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

    def _recovery_costmap(self):
        """Read the live global costmap the telemetry bridge already writes.

        W2.69.1 F6: the baseline picked the retreat with no costmap query at
        all.  The C6 bridge streams `telemetry/costmap_global.json` into the
        run directory every cycle (the worker is inside the launcher's private
        net namespace, so the run file is the reliable source — no HTTP).
        Returns None if the file is missing, stale, or unreadable; the caller
        then falls back to the baseline clamp, never to an invented grid.
        """
        try:
            import base64
            path = self.run / "telemetry/costmap_global.json"
            document = json.loads(path.read_text(encoding="utf-8"))
            age = document.get("data_age_ms")
            if age is not None and age > 3000:
                return None
            raw = base64.b64decode(document["cells_b64"])
            width, height = int(document["width"]), int(document["height"])
            if width <= 0 or height <= 0 or len(raw) != width * height:
                return None
            cells = [[raw[j * width + i] for i in range(width)]
                     for j in range(height)]
            static_free = [[cells[j][i] < 253 for i in range(width)]
                           for j in range(height)]
            cost_cells = {(i, j): value for j, row in enumerate(cells)
                          for i, value in enumerate(row) if value}
            grid = {"resolution": float(document["resolution_m"]),
                    "origin_x": float(document["origin"][0]),
                    "origin_y": float(document["origin"][1]),
                    "width": width, "height": height}
            return static_free, cost_cells, grid
        except Exception:
            return None

    def _costmap_retreat(self, x, y, yaw, goal_xy, *, trace=()):
        """Ranked retreat from w2691_recovery, filtered for this mission."""
        got = self._recovery_costmap()
        if got is None:
            return None, "COSTMAP_UNAVAILABLE"
        static_free, cost_cells, grid = got
        try:
            from w2691 import w2691_recovery as recovery
        except Exception:
            return None, "SCORER_UNAVAILABLE"
        if yaw is None:
            yaw = math.atan2(goal_xy[1] - y, goal_xy[0] - x)
        try:
            # No heading rejection: a retreat exists to reposition, and the
            # baseline clamp itself demands a large turn back toward HOME.
            # Clearance, cost, detour cap and the HOME-side rule still apply.
            # W2.69.2: `trace` carries every point already tried for this
            # station, so an exhausted recovery cannot pick the same point again.
            rows = recovery.score_candidates(static_free, cost_cells, grid,
                                             x, y, yaw, goal_xy, radius_m=0.75,
                                             min_clearance_m=0.6,
                                             max_yaw_delta_rad=math.pi,
                                             trace=trace)
        except Exception:
            return None, "SCORER_ERROR"
        for row in rows:
            if not row["feasible"]:
                continue
            detour = math.hypot(row["x"] - x, row["y"] - y)
            # Keep the approved 1.25 m detour cap and stay on the HOME side.
            if detour > 1.25:
                continue
            if (row["x"] - x) * (goal_xy[0] - x) + (row["y"] - y) * (goal_xy[1] - y) <= 0:
                continue
            return {"name": "AISLE_RECOVERY",
                    "map": [row["x"], row["y"]],
                    "yaw": row["heading_to_goal_rad"],
                    "max_plan_length_m": 1.25,
                    "clearance_m": row["clearance_m"],
                    "detour_m": round(detour, 3),
                    "candidate_id": row["candidate_id"]}, "COSTMAP_CLEARED"
        return None, "NO_CLEARED_CANDIDATE"

    def _recovery_used(self):
        """Points already used for a recovery, from this run's own events.

        Lives in the driver so a retried attempt (or a resumed engine) cannot
        cycle between the same two retreat points.  Read from the run's own
        phase-a journal, so it survives a worker restart of the engine.
        """
        used = []
        try:
            for line in (self.run / "patrol/phase-a.jsonl").read_text(
                    encoding="utf-8", errors="replace").splitlines()[-400:]:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if row.get("event") == "AISLE_RECOVERY_COSTMAP":
                    target = row.get("target")
                    if (isinstance(target, list) and len(target) == 2
                            and all(type(v) in (int, float) for v in target)):
                        used.append((float(target[0]), float(target[1])))
        except OSError:
            pass
        return used

    def aisle_recovery_goal(self, home, *, trace=None):
        # This warehouse has a centre aisle parallel to the map X axis.
        state = c2.read_state(self.run)
        if not self.navigation_idle(state):
            return None
        pose = state["pose"]
        x, y = pose.get("x"), pose.get("y")
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y)):
            return None
        hx, hy = home["map"]
        if math.hypot(hx - x, hy - y) < .35:
            return None
        # W2.69.1 F6: prefer a retreat point the live costmap actually clears
        # (>= 0.6 m structural clearance), still inside the 1.25 m plan cap
        # and on the HOME side.  Falls back to the baseline clamp if the
        # costmap is unavailable or no candidate qualifies.  W2.69.2: points
        # already used in this run are passed as `trace` so a station whose
        # recoveries keep failing does not repeat the same retreat.
        seen = list(trace or [])
        seen += [point for point in self._recovery_used() if point not in seen]
        best, reason = self._costmap_retreat(x, y, pose.get("yaw"), (hx, hy),
                                             trace=seen)
        if best is not None:
            self.event("AISLE_RECOVERY_COSTMAP", reason=reason,
                       pose=[round(x, 3), round(y, 3)], goal=[hx, hy],
                       target=best["map"], clearance_m=best["clearance_m"],
                       detour_m=best["detour_m"], candidate=best["candidate_id"],
                       trace_used=len(seen))
            return best
        self.event("AISLE_RECOVERY_COSTMAP", reason=reason or "FALLBACK_CLAMP",
                   pose=[round(x, 3), round(y, 3)], goal=[hx, hy],
                   target=[x + max(-.65, min(.65, hx - x)),
                           y + max(-.30, min(.30, hy - y))],
                   trace_used=len(seen))
        dx = max(-.65, min(.65, hx - x))
        dy = max(-.30, min(.30, hy - y))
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

    def navigate(self, goal, *, watch=None, timeout_s=120.0, via_home=False, obstacle_retry=True,
                 prepared_plan=None):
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
            # P0: 补拍路径可以复用出发前那次有界探测拿到的规划回执，
            # 避免同一目标被规划两次（规划调用数按实际 preview 次数计）。
            plan = prepared_plan if prepared_plan is not None else self.plan(target)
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

    def _window_verdict(self, result):
        """W2.69.2 F5.1-C: name the primary-window outcome.

        Same precedence as `w2691_observation.classify_window`, plus the
        diagnostic counts `_observe` now records, so "no raw frames"
        (camera/sensor), "raw frames but none passed the pose gate"
        (TF/pose) and "frames but no decidable slot" (viewpoint/occlusion)
        are three different verdicts rather than one generic failure.
        """
        detail = result.detail or {}
        if result.stopped:
            verdict = "STOPPED"
        elif result.paused:
            verdict = "PAUSED"
        elif not result.vision_ok:
            verdict = "VISION_STALE"
        elif len((result.window or {}).get("raw_files") or []) < 1:
            verdict = "INSUFFICIENT_RAW"
        elif result.frames <= 0:
            gate = detail.get("gate") or {}
            if gate.get("tf_ok_frames") == 0:
                verdict = "TF_POSE_INVALID"
            elif gate.get("anchor_frames") == 0:
                verdict = "TF_POSE_INVALID"
            else:
                verdict = "NO_DECIDABLE_FRAMES"
        elif result.frames < 8:
            verdict = "INSUFFICIENT_FRAMES"
        elif (result.decidable_slots if isinstance(result.decidable_slots, int) else 0) <= 0:
            verdict = "NO_DECIDABLE_FRAMES"
        elif result.ok:
            verdict = "OK"
        else:
            verdict = "SHORT_WINDOW"
        return verdict

    def _candidate_viewpoints(self, station, remaining):
        """W2.69.1 F5: score candidate backups by what they can actually see.

        Uses the frozen scene geometry (w257_scene); dynamic obstacles are not
        in the map, so the scorer only guarantees "ROI in frame and
        structurally unoccluded".  The live window's own decode result is the
        proof that an obstacle is actually gone.  The nominal pose already
        failed to decode these slots, so any pose that structurally sees at
        least one unresolved slot adds evidence.

        ROI completeness is a live constraint the offline frustum test only
        approximates: at <2.9 m the A2 slot polygon ran off the top of the
        image, so poses that keep every unresolved slot at >=2.9 m are ranked
        first; 4.6 m is the decode range cap.
        """
        scene_dict = getattr(self, "scene", None)
        if not isinstance(scene_dict, dict) or not remaining:
            return []
        try:
            import w257_scene
            import b2e_core
            from w2691.w2691_viewpoints import candidate_poses, rank_viewpoints
        except Exception:
            return []
        global _SCORER_SCENE
        try:
            if _SCORER_SCENE is None:
                _SCORER_SCENE = _ViewpointScene(
                    w257_scene.SceneW257(scene_dict),
                    w257_scene.CoreW257(b2e_core))
            scorer = _SCORER_SCENE
        except Exception:
            return []
        try:
            offset = scene_dict.get("map_offset") or {}
            ox, oy = float(offset.get("x", 0.0)), float(offset.get("y", 0.0))
            x, y, yaw = station["map"][0], station["map"][1], station["yaw"]
            # SceneW257 works in the Gazebo world frame; the route is in the map.
            poses = candidate_poses(x - ox, y - oy, yaw)
            ranked = rank_viewpoints(scorer, list(remaining), poses,
                                     current_gain=0, min_gain=1)
        except Exception:
            return []

        def min_distance(row):
            values = [row["slots"].get(slot) for slot in remaining]
            return min((v["distance_m"] for v in values
                        if v and v["distance_m"] is not None), default=99.0)

        def margin_ok(row):
            values = [row["slots"].get(slot) for slot in remaining]
            return bool(values) and all(
                v and v["in_frame"] and v["distance_m"] is not None
                and 2.9 <= v["distance_m"] <= 4.2 for v in values)

        rows = [row for row in ranked if row["offset_m"] <= 1.6]
        rows.sort(key=lambda row: (0 if margin_ok(row) else 1, -row["gain"],
                                   -min_distance(row), row["offset_m"]))
        return [{"alternate": "GAIN_" + best["pose_id"],
                 "map": [round(best["x"] + ox, 4), round(best["y"] + oy, 4)],
                 "yaw": best["yaw"], "observe_s": 8.0,
                 "slots": list(station.get("slots") or []),
                 "nav_timeout_s": 30, "gain": best["gain"],
                 "offset_m": best["offset_m"]} for best in rows[:5]]

    def _probe_backup(self, target):
        """补拍出发前的一次有界规划探测。

        只走既有的 `plan()`（operator draft + preview，即 Nav2 规划与路径审核），
        不确认、不派发、不移动机器人。返回规划回执或 None（不可达/未验证）。
        失败原因由调用方记为 PLANNING_FAILED，不在这里吞掉语义。
        """
        try:
            return self.plan((target["map"][0], target["map"][1], target["yaw"]))
        except (OSError, ValueError, RuntimeError):
            return None

    def _ensure_anchor(self, station):
        """W2.69.2 (S4): re-drive to the station's own pose before a window.

        A pause/stop cancels the in-flight goal.  If the robot was moved (a
        backup viewpoint, an obstacle recovery), the next window would accept
        no frame and the station would be recorded as an evidence failure --
        exactly the "pause misread as failure" defect S4 reproduced.  This
        runs only when the operator is idle and no intent is active, uses the
        frozen reacquire path, and records its own journal event.
        """
        try:
            anchor = self._station_anchor(station)
        except Exception:
            return None
        decision = "DEFER"
        try:
            import w2692_anchor
            state = c2.read_state(self.run)
            decision = w2692_anchor.anchor_decision(
                anchor=anchor, pose=state.get("pose"),
                navigation_idle=self.navigation_idle(state),
                stopped=self.node.stop_requested(),
                paused=self.node.pause_requested())
        except Exception:
            return None
        self.event("anchor_check", station=station["name"], decision=decision,
                   anchor=list(anchor) if anchor else None)
        if decision != w2692_anchor.REDRIVE:
            return decision
        ok, detail = self.reacquire_station(station)
        self.event("anchor_redrive", station=station["name"], ok=bool(ok),
                   phase=(detail or {}).get("phase"))
        self.set_activity("ANCHOR_REDRIVE", station=station["name"],
                          ok=bool(ok), phase=(detail or {}).get("phase"))
        return "REDRIVEN" if ok else "REDRIVE_FAILED"

    def observe(self, station, *, watch=None, attempt=1, cancel=None, ignore_pause=False):
        self.set_activity("PRIMARY_OBSERVATION", station=station["name"], attempt=attempt)
        anchor_state = self._ensure_anchor(station)
        result = self._observe(station, watch=watch, attempt=attempt, cancel=cancel,
                               ignore_pause=ignore_pause)
        if anchor_state:
            result.detail["anchor"] = anchor_state
        if verify_labels is None:
            return result
        verdict = self._window_verdict(result)
        if verdict in ("STOPPED", "PAUSED"):
            return result
        # W2.69.2 F5.1-C: load the taxonomy from the same module the offline
        # tests exercise; the worker never re-implements the admission rules.
        try:
            from w2691 import w2691_observation as obs_taxonomy
        except Exception:
            obs_taxonomy = None
        no_move_verdicts = (obs_taxonomy.NO_MOVE if obs_taxonomy is not None
                            else frozenset({"VISION_STALE", "INSUFFICIENT_RAW",
                                            "TF_POSE_INVALID"}))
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

        before = set(unresolved())
        remaining = list(before)
        # Name *why* the backup is admitted: operator intent never admits one;
        # a mechanically valid window whose slots could not be decided is an
        # evidence failure (UNRESOLVED_SLOTS); otherwise the window verdict.
        if verdict in ("STOPPED", "PAUSED"):
            trigger = verdict
        elif not before:
            trigger = "OK"
        elif verdict == "OK":
            trigger = "UNRESOLVED_SLOTS"
        else:
            trigger = verdict
        # W2.69.2 F5.1-C: a sensor or pose failure is not fixed by changing
        # viewpoint.  Record it with an explicit termination and do not move;
        # the engine's own retry/vision-recovery path is what handles it.
        if verdict in no_move_verdicts:
            payload = {"run_id": self.run.name, "task_id": self.task_id,
                       "station": station["name"], "trigger_reason": trigger,
                       "primary_window_verdict": verdict,
                       "unresolved_before": sorted(before), "used": [],
                       "unresolved": remaining, "attempts": 0,
                       "newly_confirmed_slots": [],
                       "candidate_viewpoints": [],
                       "termination_reason": "SENSOR_FAULT_NO_MOVE",
                       "reason": "传感器/位姿故障，备用视角无益：不移动",
                       "gate": (result.window or {}).get("gate")}
            write_json(auxiliary / (station["name"] + ".json"), payload)
            write_json(receipt, payload)
            result.window["backup"] = payload
            return result
        # Recoverable failures may still have usable inventory from earlier
        # stations; an empty unresolved set means nothing to re-observe.
        nominal = next((row for row in base_route()["stations"] if row["name"] == station["name"]), station)
        # An empty unresolved set must never move the robot: no backup window
        # is meaningful when every slot is already decided.  After every
        # failed backup the candidate list is re-scored against what is still
        # unresolved, so the next pose targets the slots that actually remain.
        used, tried, attempts = [], set(), 0

        def fresh_candidates():
            if not remaining:
                return []
            rows = [row for row in self._candidate_viewpoints(nominal, remaining)
                    if tuple(row["map"]) not in tried]
            if rows:
                return rows
            return [row for row in self.station_alternates(nominal)
                    if tuple(row["map"]) not in tried
                    and math.dist(row["map"], station["map"]) >= .1]

        queue = fresh_candidates()
        termination = ("ALL_CONFIRMED" if not remaining else
                       ("NO_GAIN" if not queue else None))
        gained_any = False
        # P0: 探测只用于评分。operator_service 只保留最后一张预览，多探几个点
        # 后手里的回执可能已被顶掉；选定后若回执不是当前预览，就对选中点重做
        # 预览再走原确认链。最终预览失败、地图变化或 STOP/PAUSE 一律不派发。
        probe_count, preview_count, dispatch_count, reroutes, skipped = 0, 0, 0, 0, []
        replan_s = 0.0
        while termination is None and attempts < 4:
            if self.node.stop_requested() or self.node.pause_requested() or (cancel and cancel()):
                termination = "STOPPED" if self.node.stop_requested() else "PAUSED"
                break
            pick = backup_route_guard.choose_reachable(
                queue, self._probe_backup, tried=tried,
                max_probes=backup_route_guard.MAX_PROBES_PER_ROUND)
            probe_count += pick["probes"]
            preview_count += pick["probes"]
            skipped.extend(pick["skipped"])
            # 规划探测失败的候选记为已排除，后续轮次不再重复探测，避免浪费探测预算。
            for item in pick["skipped"]:
                if item["reason"] == backup_route_guard.SKIP_PLANNING_FAILED:
                    tried.add(tuple(item["map"]))
            alternate = pick["chosen"]
            if alternate is None:
                # 探测预算用完但还有候选没验证 -> 不能写成「无安全路线」。
                if backup_route_guard.has_unprobed(pick["skipped"]):
                    termination = backup_route_guard.PROBE_BUDGET_EXHAUSTED
                else:
                    termination = backup_route_guard.NO_SAFE_ROUTE
                break
            label, yaw = alternate["alternate"], alternate["yaw"]
            target = {**alternate, "name": station["name"] + "_backup_" + label}
            plan = pick["plan"]
            if not pick.get("chosen_is_last_probe"):
                # 回执已不是当前预览：对选中点重做预览（计入预览次数与耗时账）。
                started = monotonic()
                plan = self._probe_backup(target)
                replan_s += monotonic() - started
                preview_count += 1
                if plan is None:
                    skipped.append({"side": label, "map": list(alternate["map"]),
                                    "reason": backup_route_guard.SKIP_REPREVIEW_FAILED})
                    tried.add(tuple(alternate["map"]))
                    queue = fresh_candidates()
                    if not queue:
                        termination = backup_route_guard.NO_SAFE_ROUTE
                        break
                    continue
            if plan.get("map_version") is not None:
                try:
                    now_map = c2.read_state(self.run).get("map_version")
                except Exception:
                    now_map = None
                if now_map != plan.get("map_version"):
                    skipped.append({"side": label, "map": list(alternate["map"]),
                                    "reason": backup_route_guard.SKIP_MAP_CHANGED})
                    tried.add(tuple(alternate["map"]))
                    queue = fresh_candidates()
                    if not queue:
                        termination = backup_route_guard.NO_SAFE_ROUTE
                        break
                    continue
            if self.node.stop_requested() or self.node.pause_requested() or (cancel and cancel()):
                termination = "STOPPED" if self.node.stop_requested() else "PAUSED"
                break
            tried.add(tuple(alternate["map"]))
            attempts += 1
            self.set_activity("BACKUP_NAVIGATION", station=station["name"],
                              viewpoint=label, map=target["map"])
            before_leg = self.leg_number
            nav = self.navigate(target, timeout_s=30, obstacle_retry=False,
                                prepared_plan=plan)
            for number in range(before_leg + 1, self.leg_number + 1):
                leg = patrol / f"leg_{number:02d}_{target['name']}.json"
                if leg.is_file():
                    leg.replace(auxiliary / leg.name)
            # 只有 confirm 被接受才算「已派发」；navigate() 被调用不等于派发。
            dispatched = not (nav.stopped or nav.paused or getattr(nav, "rejected", False))
            if dispatched:
                dispatch_count += 1
            used.append({"side": label, "reached": bool(nav.ok), "nav_status": nav.status,
                         "target_map": target["map"], "reason": None if nav.ok else nav.reason(),
                         "dispatched": bool(dispatched)})
            if nav.stopped or nav.paused:
                result.stopped, result.paused = nav.stopped, nav.paused
                termination = "STOPPED" if nav.stopped else "PAUSED"
                break
            if not nav.ok:
                # 途中路径失效/停滞：有界地重新验证并换可达点，不重复派同一个点。
                reroutes += 1
                queue = fresh_candidates()
                if not backup_route_guard.reroute_allowed(reroutes) or not queue:
                    termination = backup_route_guard.NO_SAFE_ROUTE
                    break
                continue
            # Let the base settle: image-time TF must be stable or the 8 s
            # backup window would reject every frame as moving.
            try:
                self.settle(watch=watch, max_s=6.0)
            except Exception:
                pass
            self.set_activity("BACKUP_OBSERVATION", station=station["name"],
                              viewpoint=label)
            window = self._observe({**station, "map": [target["map"][0], target["map"][1]],
                                    "yaw": yaw, "observe_s": 8.0,
                                    "slots": list(remaining)},
                                   watch=watch, attempt=attempt, cancel=cancel,
                                   ignore_pause=ignore_pause, backup=True)
            used[-1]["window"] = window.window
            backup_verdict = self._window_verdict(window)
            used[-1]["verdict"] = backup_verdict
            self.last_station = station["name"]
            after = unresolved()
            newly = set(remaining) - set(after)
            remaining = after
            used[-1]["newly_confirmed_slots"] = sorted(newly)
            gained_any = gained_any or bool(newly)
            if window.stopped or window.paused:
                result.stopped, result.paused = window.stopped, window.paused
                termination = "STOPPED" if window.stopped else "PAUSED"
                break
            if backup_verdict in no_move_verdicts:
                # A camera/pose fault at a backup pose moves no evidence
                # either; further viewpoints would only spend navigation legs.
                termination = "SENSOR_FAULT_NO_MOVE"
                break
            if not remaining:
                termination = "ALL_CONFIRMED"
                break
            queue = fresh_candidates()
            if not queue:
                # Explicit stop conditions: no candidate promises evidence
                # (NO_GAIN), or candidates existed but the budget ran out.
                termination = ("NO_GAIN" if not gained_any else
                               ("BUDGET_EXHAUSTED" if attempts >= 4
                                else "CANDIDATES_EXHAUSTED"))
                break
            termination = None  # a further candidate exists; the loop decides
        if termination is None:
            termination = ("BUDGET_EXHAUSTED" if attempts >= 4
                           else "CANDIDATES_EXHAUSTED")
        reached = [row for row in used if row.get("reached")]
        payload = {"run_id": self.run.name, "task_id": self.task_id,
                   "station": station["name"], "station_id": station["name"],
                   # W2.69.2 F5.1-F: every field the closeout audit requires.
                   "observation_id": (result.window or {}).get("window_file"),
                   "trigger_reason": trigger, "primary_window_verdict": verdict,
                   "unresolved_slots": sorted(before),
                   "unresolved_before": sorted(before),
                   "used": used, "unresolved": remaining,
                   "remaining_unknown_slots": list(remaining),
                   "attempts": attempts,
                   "newly_confirmed_slots": sorted(before - set(remaining)),
                   "candidate_viewpoints": [row["side"] for row in used] +
                   [row["alternate"] for row in queue],
                   "selected_viewpoint": (reached[-1]["target_map"] if reached else None),
                   "navigation_result": [{k: row.get(k) for k in
                                          ("side", "reached", "nav_status", "reason")}
                                         for row in used],
                   "termination_reason": termination,
                   # P0: 探测/派发计数与被跳过候选，供离线回放与人工复核。
                   "probe_count": probe_count,
                   "preview_count": preview_count,
                   "dispatch_count": dispatch_count,
                   "confirm_replan_s": round(replan_s, 3),
                   "skipped": skipped,
                   "pending_review": bool(remaining),
                   "reason": ("无需备用观察：本观察位已全部确认" if not before else
                              ("无安全可达备用点，保留待复核：" + ",".join(remaining)
                               if termination == backup_route_guard.NO_SAFE_ROUTE
                               else ("探测预算用完，仍有候选未验证：" + ",".join(remaining)
                                     if termination == backup_route_guard.PROBE_BUDGET_EXHAUSTED
                                     else ("备用视角仍未识别" if remaining else "备用视角已补充证据"))))}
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
        raw_diag = {"no_image": 0, "out_of_window": 0, "duplicate_stamp": 0,
                    "tf_miss": 0, "decode_err": 0, "saved": 0}
        self.event("observation_start", station=name, attempt=attempt, sim=start)
        c2.write_json(folder / "active_window.json", {"station": name, "tag": tag, "start_sim": start,
                                                      "duration_sim": station["observe_s"]})
        try:
            while self.now() < end and monotonic() - starts_wall < 120:
                if self.node.stop_requested() or paused():
                    break
                current = self.now()
                if current >= next_raw:
                    with self._image_lock:
                        candidates = list(reversed(self._recent_images))
                    if not candidates and self.latest_image is not None:
                        candidates = [self.latest_image]
                    if not candidates:
                        raw_diag["no_image"] += 1
                    else:
                        in_win = [m for m in candidates
                                  if start <= m.header.stamp.sec + m.header.stamp.nanosec / 1e9 <= end]
                        if not in_win:
                            raw_diag["out_of_window"] += 1
                        else:
                            # Prefer slightly older in-window frame if newest is ahead of /tf
                            saved = None
                            last_reason = "tf_miss"
                            for cand in in_win:
                                saved, last_reason = self._save_raw_message(tag, len(raw), cand)
                                if saved:
                                    break
                            raw_diag[last_reason] = raw_diag.get(last_reason, 0) + 1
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
            # W2.69.2 F5.1-C: diagnostics for *why* a window has no frames.
            # Counts only; the acceptance bounds are unchanged.
            gate = self.window_gate_counts(station, start, actual_end)
            out.detail["gate"] = gate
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
                          "raw_diag": raw_diag,
                          "gate": gate,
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

    def window_gate_counts(self, station, start, end):
        """W2.69.2 F5.1-C: per-window frame-gate diagnostics (counts only).

        Answers *why* a window produced no usable frame:
          * records_in_window — perception messages stamped inside the window
          * tf_ok_frames      — of those, how many had a valid image-time TF
          * anchor_frames     — of those, how many were inside 0.15 m/0.18 rad
          * stamp_frames      — of those, how many had any decidable slot
        A zero `records_in_window` is a vision-stream problem; zero
        `tf_ok_frames`/`anchor_frames` is a pose problem; frames that pass the
        gate but have no decidable slot is a viewpoint/occlusion problem.
        Uses the same arithmetic as select_window; it never filters anything
        itself and cannot change acceptance.
        """
        rows = self.records.snapshot()
        finite = lambda value: type(value) in (int, float) and math.isfinite(value)
        anchor = station["map"]
        counts = {"records_in_window": 0, "tf_ok_frames": 0,
                  "anchor_frames": 0, "stamp_frames": 0}
        stamps = set()
        for original in rows:
            try:
                stamp = original["sim_stamp"]
                if not finite(stamp) or not start <= stamp <= end or stamp in stamps:
                    continue
                counts["records_in_window"] += 1
                tf = original.get("tf") or {}
                pose = tf.get("map") or {}
                if (tf.get("ok") is not True
                        or not all(finite(pose.get(k)) for k in ("x", "y", "yaw"))):
                    continue
                counts["tf_ok_frames"] += 1
                if (math.dist([pose["x"], pose["y"]], anchor) > .15
                        or abs(wrap(pose["yaw"] - station["yaw"])) > .18):
                    continue
                counts["anchor_frames"] += 1
                stamps.add(stamp)
                if original.get("decidable_slots"):
                    counts["stamp_frames"] += 1
            except (KeyError, TypeError, ValueError, AttributeError):
                continue
        return counts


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
            # W2.69.2: telemetry only (what phase the driver is in).  It is
            # published so an operator or a test can time a STOP/PAUSE against
            # a known phase; nothing reads it back into a decision.
            "activity": dict(self.driver.activity),
            "nearby_used": {name: len(points) for name, points in
                            (getattr(engine, "_nearby_used_cache", {}) or {}).items()},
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
                self.driver.set_activity("IDLE")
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
