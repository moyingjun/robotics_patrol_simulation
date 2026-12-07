"""C4 workbench backend: one process, outside the isolated ROS namespace.

It never publishes ROS messages.  Every motion effect goes through the frozen
surfaces that already own them:

  * Phase A operator socket  draft -> preview -> confirm (navigation legs),
                             pause (cancel a moving leg), stop (STOP latch)
  * Motion arbiter socket    claim / keys / gamepad / release (TELEOP only,
                             and only while control/w2_mode.json says TELEOP)
  * patrol_worker.py         file-based start / pause / resume of the W2.60
                             MissionEngine (runs inside the namespace)

The coordinator (coordinator.py) sequences the six mode switches through the
methods at the bottom of Workbench.
"""
import json
from math import hypot, isfinite
from pathlib import Path
import socket
import sys
from threading import Event, Lock, RLock, Thread
from time import monotonic, sleep, time as epoch_time
from uuid import uuid4

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from coordinator import Coordinator, MODES, MODE_LABEL          # noqa: E402
from context import Catalog                                      # noqa: E402
from task_contract import TaskPreviews
from task_workflow import TaskWorkflow
from task_evidence import RecordTail, task_root, save_report, list_reports

ART = HERE.parents[2]
C2_HOST = ART / "navigation_operator/host"
sys.path.insert(0, str(C2_HOST))
sys.path.insert(0, str(HERE))              # driver_c5 lives beside this module
import driver_c2 as c2                                           # noqa: E402
import driver_c5 as c4                                           # noqa: E402

SCHEMA_STATE = "w26715.s2.c4.state.1"
MOTION_SOCKET = "/tmp/w267-closeout-{run}/motion.sock"
TELEOP_GAP_S = 0.35
AI_LEG_TIMEOUT_S = 170.0
# Consecutive AI goals can resolve to the viewpoint the robot already occupies
# (e.g. two slots inspected from one rack observation pose).  Phase A still
# plans and validates coverage for the second goal; when that plan is shorter
# than this floor it is recorded as a subsumed observation instead of being
# dispatched as a zero-length Nav2 action (which has no command chain and can
# never pass the frozen arrival analysis).
AI_SUBSUME_M = 0.20


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name("." + path.name + "." + uuid4().hex + ".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def append_jsonl(path, row):
    with Path(path).open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")


def age(path):
    # st_mtime is wall-clock (epoch); only time.time() compares to it.  Using
    # monotonic() here yields ~-1.8e9 s and makes every file look fresh.
    from time import time
    try:
        return time() - Path(path).stat().st_mtime
    except OSError:
        return None


def mm(value):
    return int(round(float(value) * 1000.0))


def urad(value):
    return int(round(float(value) * 1_000_000.0))


class Operator:
    def __init__(self, run):
        self.run = Path(run)

    def call(self, body, timeout=45):
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(timeout)
            wire.connect(str(self.run / "operator.sock"))
            wire.sendall((json.dumps(body, ensure_ascii=False, allow_nan=False) + "\n").encode())
            with wire.makefile("rb") as response:
                line = response.readline(1 << 20)
        return json.loads(line)


class Motion:
    """Thin client of the frozen arbiter socket (never speaks ROS itself)."""

    def __init__(self, run):
        self.run = Path(run)
        self.path = Path(MOTION_SOCKET.format(run=self.run.name))

    def call(self, body, timeout=0.6):
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(timeout)
            wire.connect(str(self.path))
            wire.sendall((json.dumps(body, ensure_ascii=False, allow_nan=False) + "\n").encode())
            with wire.makefile("rb") as response:
                return json.loads(response.readline(16384))


class Workbench(TaskWorkflow):
    def __init__(self, run):
        self.run = Path(run)
        self.control = self.run / "control"
        self.operator = Operator(self.run)
        self.motion = Motion(self.run)
        self.catalog = Catalog()
        self.lock = RLock()
        self.started = monotonic()
        self.stop_requested_at = None
        self.previews = TaskPreviews(self.run.name)
        self.preview_inflight = 0
        self.patrol_pending = None
        self.vision_records = RecordTail(self.run / "vision/records.jsonl", limit=60)
        self.active_capture = None

        # mode / switch state ---------------------------------------------------
        self.mode = "PATROL"
        self.generation = 0
        self.switch = {"phase": "READY", "origin": None, "target": None, "error": None,
                       "steps": [], "started": None, "finished": None, "busy": False,
                       "request_count": 0}
        self.switch_thread = None
        self.events = self.control / "switch-events.jsonl"

        # patrol ----------------------------------------------------------------
        self.patrol_seq = int((read_json(self.control / "patrol_cmd.json", {}) or {}).get("seq") or 0)

        # teleop ----------------------------------------------------------------
        self.sessions = {}
        self.teleop_last = None

        # AI --------------------------------------------------------------------
        self.ai = {"phase": "IDLE", "error": None, "goals": [], "index": -1, "legs": [],
                   "started_at": None, "finished_at": None, "return_home": False,
                   "preview": None, "plan_id": None}
        self.ai_cancel = Event()
        self.ai_thread = None

        # manual Nav2 point navigation inside TELEOP ---------------------------
        # Not a fourth top-level mode: while TELEOP owns the workbench, a map
        # right-click may preview a real Nav2 ComputePathToPose plan and, after
        # operator confirmation, hand a NavigateToPose goal to the operator
        # service.  The arbiter still enforces "no human lease while Nav2 owns
        # motion"; every dispatch is the same confirmed-plan admission as AI.
        self.manual_nav = {"phase": "IDLE", "plan": None, "pending": None,
                           "error": None, "notice": "", "target": None,
                           "started_at": None, "finished_at": None, "nav_uuid": None,
                           "remaining_m": None, "cancel_requested": False,
                           "replacing": False}
        self.manual_lock = RLock()
        self.manual_op_lock = Lock()

        self.motion_cache = {"at": 0.0, "value": None}
        self.operator_cache = {"at": 0.0, "value": None}
        self.log_rows = []
        # Restore the mode the supervisor booted with BEFORE the coordinator
        # writes control/w2_mode.json, so a backend restart cannot silently
        # reset a TELEOP/AI grant back to PATROL.
        previous = read_json(self.control / "w2_mode.json", {}) or {}
        if previous.get("run_id") not in (None, self.run.name):
            previous = {}
        mode = previous.get("mode") if previous.get("mode") in MODES else "PATROL"
        generation = int(previous.get("generation") or 0)
        self.mode, self.generation = mode, generation
        self.coordinator = Coordinator(self, mode=mode, generation=generation,
                                       quiesce_timeout=35.0, settle_timeout=20.0)
        self.restore()
        self._event("workbench_start", run_id=self.run.name, mode=mode, generation=generation)

    # --------------------------------------------------------------- helpers --
    def _event(self, event, **fields):
        row = {"event": event, "monotonic": monotonic(), "utc": epoch_time(), **fields}
        append_jsonl(self.events, row)
        self.log_rows.append({**row, "text": self._event_text(row)})
        self.log_rows = self.log_rows[-400:]

    @staticmethod
    def _event_text(row):
        event = row.get("event")
        text = {
            "requested": "请求切换：{origin} → {target}",
            "quiescing": "回收旧模式控制权（{origin}）",
            "patrol_paused": "巡检引擎已暂停",
            "teleop_released": "人工驾驶租约已释放",
            "ai_cancelled": "AI 任务已取消",
            "settling": "等待物理停稳（≥0.6 s 零速）",
            "settled": "物理停稳确认",
            "authority_transferred": "控制权已授予 {mode}",
            "ready": "切换完成：{mode}（generation {generation}）",
            "failed": "切换失败：{reason}",
            "noop": "目标模式与当前一致",
            "workbench_start": "工作台后端启动",
            "restored": "恢复上次模式 {mode}",
            "patrol_started": "开始巡检：{stations}",
            "patrol_pause": "请求暂停巡检",
            "patrol_resume": "继续巡检",
            "teleop_claim": "人工驾驶接管（{source}）",
            "teleop_release": "人工驾驶释放（{reason}）",
            "teleop_blur": "驾驶页面失焦，已释放",
            "teleop_lost": "驾驶输入中断，已释放",
            "ai_start": "AI 任务开始：{count} 个目标",
            "ai_preview": "AI 第 {index} 段路线已预览",
            "ai_confirm": "AI 第 {index} 段已确认执行",
            "ai_arrived": "AI 第 {index} 段到达",
            "ai_failed": "AI 第 {index} 段失败：{reason}",
            "ai_done": "AI 任务结束：{state}",
            "stop_requested": "安全停止已请求",
            "mode_denied": "当前模式未授权该操作",
            "manual_nav_preview": "地图导航：已计算 Nav2 路线（{length} m）",
            "manual_nav_preview_failed": "地图导航：路线计算失败（{reason}）",
            "manual_nav_confirm": "地图导航：已确认，Nav2 开始执行",
            "manual_nav_cancel": "地图导航：已请求取消",
            "manual_nav_done": "地图导航：已到达并停稳",
            "manual_nav_idle": "地图导航：已取消或清除",
            "manual_nav_failed": "地图导航：失败（{reason}）",
        }.get(event)
        if not text:
            return event or "?"
        try:
            return text.format(**{k: v for k, v in row.items() if isinstance(v, (str, int, float, bool))})
        except (KeyError, IndexError, ValueError):
            return text

    def operator_state(self):
        now = monotonic()
        if now - self.operator_cache["at"] >= 0.12:
            self.operator_cache = {"at": now, "value": read_json(self.run / "state.json", {}) or {}}
        return dict(self.operator_cache["value"])

    def motion_state(self):
        now = monotonic()
        if now - self.motion_cache["at"] >= 0.12:
            try:
                value = self.motion.call({"op": "state", "run_id": self.run.name}, timeout=0.5)
            except (OSError, ValueError):
                value = {"ok": False, "error": "arbiter socket unavailable"}
            self.motion_cache = {"at": now, "value": value}
        return dict(self.motion_cache["value"] or {"ok": False})

    def stop_latched(self):
        return self.stop_requested_at is not None or (self.control / "stop_state.json").exists()

    def log_switch(self, row):
        self._event("coordinator:" + str(row.get("event")), **{k: v for k, v in row.items()
                                                                if k not in ("event", "monotonic")})

    # ------------------------------------------------------------ coordinator --
    def set_mode(self, mode, generation, why):
        with self.lock:
            if why == "switch" and self.stop_latched():
                return False
            self.previews.invalidate()
            self.ai["preview"] = None
            write_json(self.control / "w2_mode.json",
                       {"mode": mode, "generation": int(generation), "why": why,
                        "run_id": self.run.name, "written_at": monotonic()})
            self.mode = mode
            self.generation = int(generation)
        self._event("set_mode", mode=mode, generation=int(generation), why=why)
        return True

    # -- patrol -----------------------------------------------------------------
    def patrol_status(self):
        status = read_json(self.control / "patrol_status.json", {}) or {}
        with self.lock:
            pending = self.patrol_pending
            if pending and status.get("seq_seen", 0) >= pending.get("seq", 1 << 50):
                self.patrol_pending = None
        return status

    def patrol_command(self, op, **extra):
        with self.lock:
            self.patrol_seq += 1
            write_json(self.control / "patrol_cmd.json",
                       {"seq": self.patrol_seq, "op": op, "requested_at": monotonic(), **extra})
            return self.patrol_seq

    def patrol_engine_alive(self):
        status = self.patrol_status()
        return bool(status.get("engine_alive"))

    def pause_patrol(self, why):
        if self.patrol_engine_alive():
            self.patrol_command("pause", why=why)
        return {"ok": True, "busy": self.patrol_engine_alive(), "why": why}

    def ensure_patrol_paused(self, why):
        if self.patrol_engine_alive():
            self.patrol_command("pause", why=why)
        return {"ok": True}

    # -- teleop -----------------------------------------------------------------
    def release_teleop(self, why):
        released = []
        with self.lock:
            sessions = dict(self.sessions)
        for sid, session in sessions.items():
            answer = self._motion_call({"op": "release", "run_id": self.run.name,
                                        "token": session["token"], "reason": why})
            released.append({"session": sid, "answer": answer})
        with self.lock:
            self.sessions.clear()
        self.teleop_last = monotonic()
        return {"ok": True, "released": released, "why": why}

    def _motion_call(self, body, timeout=0.8):
        try:
            return self.motion.call(body, timeout=timeout)
        except (OSError, ValueError) as error:
            return {"ok": False, "error": f"{type(error).__name__}: {error}"}

    # -- AI ---------------------------------------------------------------------
    def cancel_ai(self, why):
        with self.lock:
            self.ai_cancel.set()
            self.previews.invalidate("AI")
            self.ai["preview"] = None
            running = bool(self.ai_thread and self.ai_thread.is_alive())
            if running:
                self.ai["phase"] = "CANCELING"
            if self.active_capture:
                write_json(self.control / "observation_cancel" / (self.active_capture + ".json"),
                           {"run_id": self.run.name, "reason": why})
        # The AI thread observes the flag even if a confirm RPC was in flight;
        # it repeatedly requests cancellation once the owned action is active.
        return {"ok": True, "canceled": running, "why": why, "drained": not running}

    def task_quiet(self, origin):
        with self.lock:
            quiet = self.preview_inflight == 0 and not (self.ai_thread and self.ai_thread.is_alive())
        if origin == "PATROL" and self.patrol_engine_alive():
            quiet = quiet and bool(self.patrol_status().get("pause_ready"))
        return quiet and not self.patrol_status().get("capture_active")

    # -- readiness ---------------------------------------------------------------
    def mode_ready(self, target):
        motion = self.motion_state()
        if motion.get("ok") is False:
            return False, "运动仲裁器不可达。"
        if target == "TELEOP":
            if self.stop_latched():
                return False, "安全停止已锁存。"
            if not motion.get("ready"):
                return False, "机器人未停稳，暂不能接管人工驾驶。"
            return True, ("键盘/浏览器手柄/实体手柄可用；"
                          f"实体手柄{'在线' if motion.get('gamepad_ready') else '未连接'}")
        if target == "PATROL":
            if self.stop_latched():
                return False, "安全停止已锁存。"
            if not (self.control / "patrol_worker_ready.json").is_file():
                return False, "巡检执行器未就绪。"
            status = self.patrol_status()
            updated = status.get("updated_monotonic")
            if type(updated) not in (int, float) or not 0 <= monotonic() - updated <= 3.0:
                return False, "巡检执行器状态未更新，暂不能切换。"
            if status.get("engine_alive") and not status.get("pause_ready"):
                return False, "巡检任务尚未确认暂停。"
            if status.get("state") in ("FAILED", "REJECTED") and not status.get("engine_alive"):
                return True, "上一轮未完成，结果已保留。请从当前位置重新预览并开始巡检。"
            if status.get("home_paused"):
                return True, "巡检已暂停（仅剩 HOME 返航），点击继续完成返航"
            done = status.get("state") in ("COMPLETED", "INCOMPLETE", "ABORTED_SAFE_HOME",
                                           "STOPPED")
            return True, ("巡检已结束，可查看归档或新开一轮" if done else
                          ("巡检已暂停，点击继续从检查点恢复" if status.get("pause_requested")
                           else "巡检运行中"))
        if target == "AI":
            if self.stop_latched():
                return False, "安全停止已锁存。"
            state = self.operator_state()
            if not state.get("pose") or not state.get("restful"):
                return False, "定位或停稳状态不可用。"
            return True, "地图目标与多段导航可用"
        return False, f"未知模式 {target}"

    # ------------------------------------------------------------- restore ----
    def restore(self):
        self._event("restored", mode=self.mode, generation=self.generation)

    # --------------------------------------------------------------- switch ---
    def switch_target(self, target, reason="operator"):
        if target not in MODES:
            return {"ok": False, "error": f"unknown mode {target}"}
        with self.lock:
            if self.switch.get("busy"):
                return {"ok": False, "error": "另一个模式切换正在进行"}
            if target == self.mode:
                self.switch.update({"phase": "READY", "origin": self.mode, "target": target,
                                    "error": None, "steps": [], "busy": False})
                return {"ok": True, "noop": True, "mode": self.mode}
            with self.manual_lock:
                nav_phase = self.manual_nav["phase"]
            if self.mode == "TELEOP" and nav_phase in ("PREVIEW", "NAVIGATING", "CANCELING"):
                return {"ok": False,
                        "error": "请先取消地图导航（Esc 或“取消导航”），再切换模式。"}
            if self.stop_latched():
                self._event("switch_refused", reason="STOP_LATCHED")
                return {"ok": False, "error": "安全停止已锁存，普通模式切换不能解除它。",
                        "step": "PRECHECK", "reason": "STOP_LATCHED"}
            self.previews.invalidate()
            self.ai["preview"] = None
            self.switch.update({"busy": True, "phase": "SWITCH_REQUESTED", "origin": self.mode,
                                "target": target, "error": None, "steps": [],
                                "started": monotonic(), "finished": None})
        self._event("switch_requested", origin=self.mode, target=target)

        def worker():
            answer = self.coordinator.request(target, reason)
            snapshot = self.coordinator.snapshot()
            with self.lock:
                self.switch.update({
                    "busy": False, "phase": snapshot["phase"], "origin": snapshot["origin"],
                    "target": snapshot["target"], "error": snapshot["error"],
                    "steps": snapshot["steps"], "started": snapshot["started"],
                    "finished": snapshot["finished"], "request_count": snapshot["request_count"],
                })
            self._event("switch_finished", target=target, ok=bool(answer.get("ok")),
                        phase=snapshot["phase"], error=snapshot.get("error"))

        self.switch_thread = Thread(target=worker, name="c4-switch", daemon=True)
        self.switch_thread.start()
        return {"ok": True, "accepted": True, "phase": "SWITCH_REQUESTED"}

    def switch_phase(self):
        return self.switch.get("phase")

    # ------------------------------------------------------------- teleop API --
    def teleop_claim(self, source, client):
        if self.mode != "TELEOP":
            return {"ok": False, "error": f"当前模式 {MODE_LABEL.get(self.mode, self.mode)} 未授予驾驶权限"}
        if self.stop_latched():
            return {"ok": False, "error": "安全停止已锁存。"}
        if source not in ("keyboard", "browser_gamepad", "ros_joy"):
            return {"ok": False, "error": "invalid source"}
        with self.manual_lock:
            nav_phase = self.manual_nav["phase"]
        if nav_phase in ("NAVIGATING", "CANCELING"):
            return {"ok": False,
                    "error": "地图导航行驶中，不能同时人工驾驶。请先按 Esc 取消导航。"}
        if nav_phase == "PREVIEW":
            # Taking the wheel discards the unconfirmed plan.  The operator
            # service also invalidates a preview on the next owner observation;
            # the local clear makes that deterministic for the page.
            with self.manual_lock:
                self.manual_nav.update({"phase": "IDLE", "plan": None, "pending": None,
                                        "target": None, "remaining_m": None,
                                        "error": None, "notice": ""})
            self._event("manual_nav_idle", reason="drive_claimed")
        with self.lock:
            if self.sessions:
                return {"ok": False, "error": "驾驶租约已被其他会话占用"}
        if source == "browser_gamepad":
            body = {"op": "claim_browser_gamepad", "run_id": self.run.name, "client": client}
        elif source == "ros_joy":
            body = {"op": "claim_gamepad", "run_id": self.run.name, "client": client}
        else:
            body = {"op": "claim", "run_id": self.run.name, "client": client}
        answer = self._motion_call(body)
        if not answer.get("ok"):
            return {"ok": False, "error": answer.get("error") or "接管被拒绝"}
        token = answer.pop("token", None)
        if not token:
            return {"ok": False, "error": "仲裁器未返回租约令牌"}
        sid = uuid4().hex[:12]
        with self.lock:
            self.sessions[sid] = {"token": token, "source": source, "client": client,
                                  "last": monotonic(), "seq": 0, "keys": [],
                                  "lock": Lock()}
        self.teleop_last = monotonic()
        self._event("teleop_claim", source=source)
        return {"ok": True, "session": sid, "source": source}

    def _session(self, sid):
        with self.lock:
            return self.sessions.get(sid)

    def teleop_keys(self, sid, keys, focused, deadman, edge=None):
        session = self._session(sid)
        if not session:
            return {"ok": False, "error": "驾驶会话不存在或已释放"}
        # The server handles each POST on its own thread, so two frames can
        # interleave here; the arbiter rejects a seq that arrives out of order
        # and drops the lease.  One lock per session keeps assign-and-send
        # atomic (the page also serializes, but the host must not depend on it).
        with session["lock"]:
            if self._session(sid) is not session:
                return {"ok": False, "error": "驾驶会话不存在或已释放"}
            session["seq"] += 1
            session["last"] = monotonic()
            session["keys"] = list(keys or [])
            answer = self._motion_call({"op": "keys", "run_id": self.run.name,
                                        "token": session["token"], "seq": session["seq"],
                                        "keys": list(keys or []), "focused": bool(focused),
                                        "deadman": bool(deadman)})
        if not answer.get("ok"):
            self._drop_session(sid, "keys_rejected", answer.get("error"))
        return answer

    def teleop_gamepad(self, sid, forward, left, buttons, low, connected, focused):
        session = self._session(sid)
        if not session:
            return {"ok": False, "error": "驾驶会话不存在或已释放"}
        with session["lock"]:
            if self._session(sid) is not session:
                return {"ok": False, "error": "驾驶会话不存在或已释放"}
            session["seq"] += 1
            session["last"] = monotonic()
            answer = self._motion_call({"op": "gamepad", "run_id": self.run.name,
                                        "token": session["token"], "seq": session["seq"],
                                        "forward": float(forward), "left": float(left),
                                        "buttons": list(buttons or []), "low": bool(low),
                                        "connected": bool(connected), "focused": bool(focused)})
        if not answer.get("ok"):
            self._drop_session(sid, "gamepad_rejected", answer.get("error"))
        return answer

    def teleop_release(self, sid, reason="operator"):
        session = self._session(sid)
        if not session:
            return {"ok": True, "note": "已释放"}
        answer = self._motion_call({"op": "release", "run_id": self.run.name,
                                    "token": session["token"], "reason": reason})
        self._drop_session(sid, reason, None)
        return {"ok": True, "answer": answer}

    def _drop_session(self, sid, reason, error):
        with self.lock:
            self.sessions.pop(sid, None)
        self.teleop_last = monotonic()
        self._event("teleop_release", reason=reason, error=error)

    def teleop_watchdog(self):
        while True:
            sleep(0.1)
            if not self.sessions:
                continue
            now = monotonic()
            stale = [sid for sid, row in list(self.sessions.items())
                     if now - row["last"] > TELEOP_GAP_S]
            for sid in stale:
                self._event("teleop_lost", session=sid)
                self.teleop_release(sid, "input_gap")

    # ------------------------------------------- manual map navigation (TELEOP) --
    def _manual_gate(self):
        if self.mode != "TELEOP":
            return "地图点选导航只在“人工驾驶”页面可用。"
        if self.stop_latched():
            return "安全停止已锁存。"
        with self.lock:
            if self.switch.get("busy"):
                return "模式切换进行中，请稍候。"
        return None

    def _manual_plan_view(self, plan):
        if not plan:
            return None
        return {
            "plan_id": plan["plan_id"], "plan_hash": plan["plan_hash"],
            "map_version": plan["map_version"], "revision": plan["revision"],
            "start_pose": plan["start_pose"], "goal_pose": plan["goal_pose"],
            "path": plan["path"], "length_m": plan.get("length_m"),
            "eta_s": plan.get("eta_s"), "eta_method": plan.get("eta_method"),
            "expires_in_s": max(0.0, round(float(plan.get("expires") or 0.0) - monotonic(), 1)),
            "planner": "nav2_compute_path_to_pose",
        }

    def _manual_wait_restful(self, timeout=3.5):
        deadline = monotonic() + timeout
        state = {}
        while monotonic() < deadline:
            state = self.operator_state()
            if (state.get("pose") and state.get("restful") and state.get("arbiter_ready")
                    and state.get("owner") is None and state.get("active_uuid") is None):
                return state, None
            sleep(0.08)
        return state, "请先松开驾驶按键，等待机器人停稳并释放控制权。"

    def _manual_release_drive(self):
        self.release_teleop("map_navigation")
        state, error = self._manual_wait_restful(3.5)
        if error:
            raise RuntimeError(error)
        return state

    def _manual_finish(self, phase, error=None, notice="", keep_plan=False):
        with self.manual_lock:
            row = self.manual_nav
            row.update({"phase": phase, "error": error, "notice": notice,
                        "finished_at": monotonic(), "pending": None,
                        "cancel_requested": False, "replacing": False})
            row["remaining_m"] = 0.0 if phase == "DONE" else None
            if not keep_plan:
                row["plan"] = None
                row["target"] = None
        event = {"DONE": "manual_nav_done", "FAILED": "manual_nav_failed"}.get(
            phase, "manual_nav_idle")
        self._event(event, reason=error or notice or phase)

    def _manual_preview_locked(self, x, y, yaw):
        try:
            state = self._manual_release_drive()
        except RuntimeError as error:
            return {"ok": False, "error": str(error)}
        pose = state.get("pose") or {}
        target_yaw = float(pose.get("yaw", 0.0)) if yaw is None else yaw
        target = {"kind": "point", "x": x, "y": y, "yaw": target_yaw}
        try:
            draft = self.operator.call({"op": "draft", "run_id": self.run.name,
                                        "map_version": state.get("map_version"),
                                        "target": target}, timeout=20)
        except (OSError, ValueError) as error:
            self._event("manual_nav_preview_failed", reason=type(error).__name__)
            return {"ok": False, "error": "路线服务连接中断，请稍后重试。"}
        if not draft.get("ok"):
            reason = draft.get("error") or "目标位置不可用。"
            self._event("manual_nav_preview_failed", reason=reason)
            return {"ok": False, "error": reason}
        try:
            answer = self.operator.call({"op": "preview", "run_id": self.run.name,
                                         "revision": draft.get("revision")}, timeout=70)
        except (OSError, ValueError) as error:
            self._event("manual_nav_preview_failed", reason=type(error).__name__)
            return {"ok": False, "error": "路线计算超时或连接中断，请重新选点。"}
        if not answer.get("ok"):
            reason = answer.get("error") or "无法计算到该位置的路线。"
            self._event("manual_nav_preview_failed", reason=reason)
            return {"ok": False, "error": reason}
        plan = answer.get("plan")
        if not plan or not plan.get("path"):
            self._event("manual_nav_preview_failed", reason="empty_plan")
            return {"ok": False, "error": "路线服务未返回有效路径。"}
        with self.manual_lock:
            self.manual_nav.update({
                "phase": "PREVIEW", "plan": plan,
                "target": {"x_mm": mm(x), "y_mm": mm(y), "yaw_urad": urad(target_yaw)},
                "pending": None, "error": None,
                "notice": "已计算 Nav2 路线，确认后开始前往。",
                "started_at": None, "finished_at": None, "nav_uuid": None,
                "remaining_m": plan.get("length_m"), "cancel_requested": False,
                "replacing": False})
        self._event("manual_nav_preview", length=f"{float(plan.get('length_m') or 0):.2f}")
        return {"ok": True, "phase": "PREVIEW", "plan": self._manual_plan_view(plan)}

    def manual_preview(self, x, y, yaw=None):
        gate = self._manual_gate()
        if gate:
            return {"ok": False, "error": gate}
        try:
            x, y = float(x), float(y)
            yaw = None if yaw is None else float(yaw)
        except (TypeError, ValueError):
            return {"ok": False, "error": "地图坐标无效。"}
        if not (isfinite(x) and isfinite(y) and (yaw is None or isfinite(yaw))):
            return {"ok": False, "error": "地图坐标无效。"}
        with self.manual_lock:
            phase = self.manual_nav["phase"]
        if phase in ("NAVIGATING", "CANCELING"):
            return {"ok": False, "phase": phase,
                    "error": "机器人正在执行地图导航；右键新目标可替换，或先按 Esc 取消。"}
        if not self.manual_op_lock.acquire(blocking=False):
            return {"ok": False, "error": "上一个地图操作仍在处理，请稍候。"}
        try:
            return self._manual_preview_locked(x, y, yaw)
        finally:
            self.manual_op_lock.release()

    def map_navigation_admission(self):
        """Allow the gateway to gate dispatch after validating the current preview."""
        return None

    def manual_confirm(self, body):
        body = body or {}
        gate = self._manual_gate()
        if gate:
            return {"ok": False, "error": gate}
        if not self.manual_op_lock.acquire(blocking=False):
            return {"ok": False, "error": "上一个地图操作仍在处理，请稍候。"}
        try:
            with self.manual_lock:
                phase = self.manual_nav["phase"]
                plan = self.manual_nav["plan"]
            if phase != "PREVIEW" or not plan:
                return {"ok": False, "error": "没有待确认的地图路线，请先右键选择目标。"}
            with self.lock:
                if self.sessions:
                    return {"ok": False, "error": "请先松开驾驶按键，再确认导航。"}
            if any(body.get(key) != plan[key]
                   for key in ("plan_id", "plan_hash", "map_version", "revision")):
                self._manual_finish("IDLE", notice="路线已更新，请重新确认。")
                return {"ok": False, "error": "路线预览已更新，请重新确认。"}
            state, error = self._manual_wait_restful(2.5)
            if error:
                return {"ok": False, "error": error}
            if state.get("phase") != "preview":
                self._manual_finish("IDLE", notice="路线预览已失效。")
                return {"ok": False, "error": "路线预览已失效，请重新选择目标。"}
            denied = self.map_navigation_admission()
            if denied:
                return denied
            payload = {"op": "confirm", "run_id": self.run.name, "confirmed": True,
                       "plan_id": plan["plan_id"], "plan_hash": plan["plan_hash"],
                       "map_version": plan["map_version"], "start_pose": plan["start_pose"],
                       "goal_pose": plan["goal_pose"], "revision": plan["revision"]}
            try:
                answer = self.operator.call(payload, timeout=70)
            except (OSError, ValueError):
                self._manual_finish("FAILED", error="导航确认请求失败，请重新选择目标。")
                return {"ok": False, "error": "导航确认请求失败，请重新选择目标。"}
            if not answer.get("ok"):
                reason = answer.get("error") or "确认已失效，请重新计算路线。"
                self._manual_finish("IDLE", notice=reason)
                return {"ok": False, "error": reason}
            with self.manual_lock:
                self.manual_nav.update({"phase": "NAVIGATING", "started_at": monotonic(),
                                        "finished_at": None, "error": None,
                                        "notice": "已确认，Nav2 正在执行。",
                                        "nav_uuid": None, "cancel_requested": False,
                                        "pending": None})
            self._event("manual_nav_confirm", plan_id=plan["plan_id"])
            return {"ok": True, "phase": "NAVIGATING"}
        finally:
            self.manual_op_lock.release()

    def _manual_pause_operator(self, timeout=8.0):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            state = self.operator_state()
            phase = state.get("phase")
            if phase == "navigating":
                try:
                    answer = self.operator.call({"op": "pause", "run_id": self.run.name},
                                                timeout=8)
                except (OSError, ValueError) as error:
                    return False, f"取消请求失败：{type(error).__name__}"
                if answer.get("ok"):
                    return True, None
                if self.operator_state().get("phase") in (
                        "arrived", "review_required", "ready", "draft",
                        "stopped", "stop_failed"):
                    return True, None
                return False, answer.get("error") or "导航未接受取消请求。"
            if phase in ("arrived", "review_required", "ready", "draft",
                         "stopped", "stop_failed"):
                return True, None
            if phase == "preview":
                with self.manual_lock:
                    started = self.manual_nav.get("started_at") or 0.0
                if monotonic() - started >= 2.5:
                    return True, None
            sleep(0.15)
        return False, "导航尚未进入可取消状态，请稍后重试。"

    def manual_cancel(self, reason="operator"):
        if not self.manual_op_lock.acquire(blocking=False):
            return {"ok": False, "error": "上一个地图操作仍在处理，请稍候。"}
        try:
            with self.manual_lock:
                phase = self.manual_nav["phase"]
            if phase in ("IDLE", "DONE", "FAILED"):
                self._manual_finish("IDLE", notice="已清除地图导航。")
                return {"ok": True, "phase": "IDLE", "cleared": True}
            if phase == "PREVIEW":
                try:
                    state = self.operator_state()
                    self.operator.call({"op": "draft", "run_id": self.run.name,
                                        "map_version": state.get("map_version"),
                                        "target": None}, timeout=6)
                except (OSError, ValueError):
                    pass
                self._manual_finish("IDLE", notice="已清除地图目标。")
                self._event("manual_nav_cancel", reason=reason)
                return {"ok": True, "phase": "IDLE", "cleared": True}
            if phase == "CANCELING":
                return {"ok": True, "phase": "CANCELING", "canceling": True}
            with self.manual_lock:
                self.manual_nav.update({"phase": "CANCELING", "cancel_requested": True,
                                        "notice": "正在取消导航并确认停稳。"})
            self._event("manual_nav_cancel", reason=reason)
            ok, error = self._manual_pause_operator()
            if not ok:
                with self.manual_lock:
                    self.manual_nav.update({"phase": "NAVIGATING", "error": error,
                                            "notice": "取消失败，导航仍在执行。"})
                return {"ok": False, "error": error}
            return {"ok": True, "phase": "CANCELING", "canceling": True}
        finally:
            self.manual_op_lock.release()

    def manual_replace(self, x, y, yaw=None):
        gate = self._manual_gate()
        if gate:
            return {"ok": False, "error": gate}
        try:
            x, y = float(x), float(y)
            yaw = None if yaw is None else float(yaw)
        except (TypeError, ValueError):
            return {"ok": False, "error": "地图坐标无效。"}
        if not (isfinite(x) and isfinite(y) and (yaw is None or isfinite(yaw))):
            return {"ok": False, "error": "地图坐标无效。"}
        with self.manual_lock:
            phase = self.manual_nav["phase"]
        if phase not in ("NAVIGATING", "CANCELING"):
            return self.manual_preview(x, y, yaw)
        if not self.manual_op_lock.acquire(blocking=False):
            return {"ok": False, "error": "上一个地图操作仍在处理，请稍候。"}
        try:
            with self.manual_lock:
                self.manual_nav.update({
                    "phase": "CANCELING", "replacing": True, "cancel_requested": True,
                    "pending": {"x_mm": mm(x), "y_mm": mm(y)},
                    "error": None, "notice": "正在取消当前导航，随后重新规划。"})
            self._event("manual_nav_cancel", reason="replace_target")
            ok, error = self._manual_pause_operator()
            if not ok:
                with self.manual_lock:
                    self.manual_nav.update({"phase": "CANCELING", "replacing": False,
                                            "error": error,
                                            "notice": "取消失败，旧导航终态未确认。"})
                return {"ok": False, "error": error}
            deadline = monotonic() + 28
            terminal = None
            while monotonic() < deadline:
                if self.stop_latched():
                    self._manual_finish("FAILED", error="安全停止已锁存，导航已终止。")
                    return {"ok": False, "error": "安全停止已锁存。"}
                state = self.operator_state()
                if (not state.get("active_uuid") and state.get("restful")
                        and state.get("phase") in ("arrived", "review_required", "ready",
                                                   "draft", "preview")):
                    terminal = state.get("phase")
                    break
                sleep(0.15)
            if terminal is None:
                with self.manual_lock:
                    self.manual_nav.update({
                        "phase": "CANCELING", "replacing": False,
                        "error": "旧导航尚未确认停稳，不能下发新目标。",
                        "notice": "取消失败：仍在校验旧导航终态。"})
                return {"ok": False, "error": "旧导航尚未确认停稳，不能下发新目标。"}
            with self.manual_lock:
                self.manual_nav.update({"phase": "IDLE", "plan": None, "pending": None,
                                        "replacing": False, "remaining_m": None,
                                        "error": None, "notice": ""})
            answer = self._manual_preview_locked(x, y, yaw)
            if answer.get("ok"):
                with self.manual_lock:
                    self.manual_nav["notice"] = "已替换导航目标，确认后开始前往。"
                answer["replaced"] = True
            else:
                self._manual_finish("IDLE", notice="旧导航已停稳；新目标未能规划。")
            return answer
        finally:
            self.manual_op_lock.release()

    def manual_watch(self):
        while True:
            sleep(0.2)
            with self.manual_lock:
                phase = self.manual_nav["phase"]
                replacing = self.manual_nav["replacing"]
                plan = self.manual_nav["plan"]
            if phase not in ("NAVIGATING", "CANCELING") or replacing:
                continue
            if self.stop_latched():
                if self.operator_state().get("phase") in ("stopped", "stop_failed"):
                    self._manual_finish("FAILED", error="安全停止已锁存，导航已终止。")
                continue
            state = self.operator_state()
            op_phase = state.get("phase")
            if op_phase == "navigating":
                pose = state.get("pose")
                goal = (plan or {}).get("goal_pose") or {}
                if pose and all(isinstance(goal.get(key), (int, float))
                                for key in ("x", "y")):
                    remaining = hypot(goal["x"] - pose["x"], goal["y"] - pose["y"])
                    with self.manual_lock:
                        if self.manual_nav["phase"] in ("NAVIGATING", "CANCELING"):
                            self.manual_nav["remaining_m"] = round(remaining, 3)
                            self.manual_nav["nav_uuid"] = state.get("active_uuid")
                continue
            if op_phase == "arrived":
                settle = state.get("settle") or {}
                with self.manual_lock:
                    self.manual_nav.update({"pose_error_m": settle.get("pose_error_m"),
                                            "yaw_error_rad": settle.get("yaw_error_rad")})
                self._manual_finish("DONE", notice="已到达目标并停稳。", keep_plan=True)
                continue
            if op_phase in ("stopped", "stop_failed"):
                self._manual_finish("FAILED", error="安全停止已触发，导航已终止。")
                continue
            if op_phase in ("dispatching", "pausing", "settling", "stopping"):
                continue
            if op_phase not in ("review_required", "ready", "draft", "preview"):
                continue
            with self.manual_lock:
                started = self.manual_nav.get("started_at") or 0.0
                canceled = self.manual_nav["cancel_requested"]
            if op_phase == "preview" and monotonic() - started < 2.5:
                continue
            if canceled:
                self._manual_finish("IDLE", notice="导航已取消，机器人已停稳。")
            else:
                settle = state.get("settle") or {}
                reason = settle.get("reason") if isinstance(settle, dict) else None
                self._manual_finish("FAILED",
                                    error=reason or "导航已结束，但未确认到达目标。")

    # ------------------------------------------------------------------ AI ----
    def _ai_target(self, goal):
        if goal["kind"] == "inspection":
            # kind=inspection goes to the operator's slot catalog, which resolves
            # the station that overlooks the slot and plans a real observation.
            return {"kind": "inspection", "id": goal["id"]}
        if goal["kind"] == "station":
            # Observation-station goals drive to the frozen route pose; the
            # inspection target must be accepted by the Phase A operator, whose
            # catalog holds racks and slots only.
            station = goal["id"]
            if station.startswith("view:"):
                station = station.split(":", 1)[1]
            for row in self.catalog.stations:
                if row["internal_id"] == station:
                    return {"kind": "point", "x": row["pose_m"][0], "y": row["pose_m"][1],
                            "yaw": row["pose_m"][2]}
            if station.startswith("obs_"):
                station = station.split("_", 1)[1]
            return {"kind": "inspection", "id": station}
        return {"kind": "point", "x": goal["x_mm"] / 1000.0, "y": goal["y_mm"] / 1000.0,
                "yaw": (goal.get("yaw_urad") or 0) / 1_000_000.0}

    def _ai_plan(self, goal):
        state = self.operator_state()
        if not (state.get("restful") and state.get("arbiter_ready") and state.get("pose")):
            raise RuntimeError("请等待机器人定位、停稳并释放控制权。")
        if state.get("owner") is not None or state.get("active_uuid") is not None:
            raise RuntimeError("控制权未释放，暂不能规划。")
        answer = self.operator.call({"op": "route_only", "run_id": self.run.name,
            "map_version": state["map_version"], "target": self._ai_target(goal),
            "prepare_first": True}, timeout=55)
        if not answer.get("ok"):
            raise RuntimeError(answer.get("error") or "现场路线计算失败")
        return answer.get("first_plan") or {**answer["leg"], "plan_id": "stationary-" + uuid4().hex}

    def _ai_capture(self, goal, plan, index):
        if goal["kind"] == "point":
            return {"required": False, "reason": "POINT_NAVIGATION"}
        if goal["kind"] == "station":
            station = next(s for s in self.catalog.stations if s["id"] == goal["id"])
            slots = station["slot_ids"]
            name = station["internal_id"]
        else:
            slots = (plan.get("observation") or {}).get("slots") or []
            name = "AI_" + str(index + 1)
        if not slots:
            return {"required": True, "ok": False, "error": "路线没有可采集货位，未生成识别结论。"}
        capture_id = uuid4().hex
        pose = plan["goal_pose"]
        route = self.catalog.route
        duration = next((s["observe_s"] for s in route["stations"] if s["name"] == name),
                        route["stations"][0]["observe_s"])
        requested_slots = set()
        for requested in self.ai["goals"]:
            if requested["kind"] == "station":
                requested_slots.update(next(s["slot_ids"] for s in self.catalog.stations if s["id"] == requested["id"]))
            elif requested["kind"] == "inspection":
                requested_slots.update(sid for sid, row in self.catalog.slot_scene.items()
                                       if requested["id"] in (sid, row["rack_id"]))
        with self.lock:
            if self.ai_cancel.is_set() or self.stop_latched():
                return {"required": True, "ok": False, "canceled": True}
            self.active_capture = capture_id
            self.ai["stage"] = "OBSERVING"
            self.patrol_command("observe", task_id=self.ai["task_id"], capture_id=capture_id,
                station={"name": name, "map": [pose["x"], pose["y"]], "yaw": pose["yaw"],
                         "slots": slots, "observe_s": duration}, target_slots=sorted(requested_slots))
        destination = self.control / "observations" / (capture_id + ".json")
        deadline = monotonic() + 150
        try:
            while monotonic() < deadline:
                if self.ai_cancel.is_set() or self.stop_latched():
                    write_json(self.control / "observation_cancel" / (capture_id + ".json"),
                               {"run_id": self.run.name, "reason": "cancel_or_stop"})
                result = read_json(destination)
                if (result and result.get("run_id") == self.run.name and result.get("task_id") == self.ai["task_id"]
                        and result.get("capture_id") == capture_id):
                    self.ai["observations"].append(result.get("window") or
                        {"station": name, "ok": False, "error": result.get("error")})
                    return {"required": True, **result}
                sleep(.08)
            # A hung collector must not reopen mode handoff or leave motion enabled.
            self.stop()
            raise RuntimeError("观测执行器未确认退出，已请求安全停止。")
        finally:
            with self.lock:
                self.active_capture = None
                self.ai["stage"] = None

    def _ai_run(self, goals, return_home):
        folder = self.run / "ai" / self.ai["task_id"]
        state_name = "COMPLETED"
        try:
            datum = (read_json(self.run / "map.json", {}) or {}).get("datum") or [2.6, 0.0, 0.0]
            offset = [-float(datum[0]), -float(datum[1])]
            folder.mkdir(parents=True, exist_ok=True)
            sequence = list(goals)
            home_goal = None
            if return_home:
                home = self.catalog.home_pose()["pose_m"]
                home_goal = {"kind": "point", "x_mm": mm(home[0]), "y_mm": mm(home[1]),
                             "yaw_urad": urad(home[2])}
            plan_queue = sequence + ([home_goal] if home_goal else [])
            state_name = self._ai_loop(plan_queue, folder, offset)
        except Exception as error:          # recorded in the summary, never hidden
            state_name = "FAILED"
            self.ai.update({"error": f"{type(error).__name__}: {error}"})
            self._event("ai_failed", index=len(self.ai.get("legs") or []) + 1,
                        reason=str(error))
        self.ai.update({"phase": state_name, "finished_at": monotonic()})
        summary = {**self.ai, "schema": "w26715.s2.c4.ai.1", "run_id": self.run.name}
        try:
            write_json(folder / "summary.json", summary)
        except (OSError, ValueError) as error:
            self.ai["report_error"] = str(error)
            self._event("summary_failed", task_id=self.ai["task_id"], reason=str(error))
        try:
            save_report(self.run, self.ai["task_id"], "AI", state_name, goals,
                        self.ai["legs"], self.ai.get("observations") or [],
                        error=self.ai.get("error"), return_home=return_home)
        except (OSError, ValueError) as error:
            self.ai["report_error"] = str(error)
            self._event("report_failed", task_id=self.ai["task_id"], reason=str(error))
        self._event("ai_done", state=state_name)

    def _ai_loop(self, plan_queue, folder, offset):
        state_name = "COMPLETED"
        incomplete = False
        for index, goal in enumerate(plan_queue):
            if self.ai_cancel.is_set():
                state_name = "CANCELED"
                break
            self.ai["index"] = index
            try:
                if index == 0:
                    plan = self._ai_first_plan
                    if plan is None:
                        leg = self._ai_first_leg
                        state = self.operator_state()
                        pose, target = state.get("pose") or {}, leg["goal_pose"]
                        if (not leg.get("already_at_target") or not state.get("restful")
                                or state.get("owner") is not None or state.get("active_uuid") is not None
                                or not pose or hypot(pose["x"]-target["x"], pose["y"]-target["y"]) > .12
                                or abs((pose["yaw"]-target["yaw"]+3.14159265359) % 6.28318530718-3.14159265359) > .15):
                            raise RuntimeError("机器人已离开预览起点，请重新预览。")
                        plan = {**leg, "plan_id": "stationary-" + uuid4().hex}
                else:
                    plan = self._ai_plan(goal)
            except (OSError, ValueError, RuntimeError) as error:
                reason = str(error)
                self.ai.update({"error": reason})
                self._event("ai_failed", index=index + 1, reason=reason)
                state_name = "FAILED"
                break
            if (self.ai_cancel.is_set() or self.stop_latched() or self.mode != "AI"
                    or self.generation != self._ai_generation):
                # A canceled or superseded task cannot submit its next leg.
                state_name = "STOPPED" if self.stop_latched() else "CANCELED"
                break
            self.ai["plan_id"] = plan["plan_id"]
            self._event("ai_preview", index=index + 1, plan_id=plan["plan_id"],
                        length_m=plan.get("length_m"))
            length = plan.get("length_m")
            current = self.operator_state()
            current_pose, target_pose = current.get("pose") or {}, plan.get("goal_pose") or {}
            stationary = (length is not None and float(length) <= AI_SUBSUME_M and current_pose and target_pose
                and current.get("restful") is True and current.get("owner") is None and current.get("active_uuid") is None
                and hypot(current_pose["x"]-target_pose["x"], current_pose["y"]-target_pose["y"]) <= .12
                and abs((current_pose["yaw"]-target_pose["yaw"]+3.14159265359) % 6.28318530718-3.14159265359) <= .15)
            if stationary:
                # Only driving is subsumed. A station or slot still requires a
                # real image-time-bound observation window at this pose.
                record = {
                    "schema": "w26715.s2.c4.ai_subsumed.2",
                    "index": index + 1, "goal": goal, "ok": True,
                    "canceled": False, "subsumed": True,
                    "status": "SUBSUMED", "reason": "planned_view_already_occupied",
                    "plan_id": plan["plan_id"],
                    "plan_length_m": round(float(length), 3),
                    "goal_pose": plan.get("goal_pose"),
                    "observation": plan.get("observation"),
                    "at_monotonic": monotonic(),
                }
                c2.write_json(folder / f"leg_{index + 1:02d}.json", record)
                self.ai["legs"].append({
                    "index": index + 1, "goal": goal, "ok": True,
                    "canceled": False, "status": "SUBSUMED",
                    "plan_id": plan["plan_id"], "subsumed": True,
                    "reason": "planned_view_already_occupied"})
                self._event("ai_subsumed", index=index + 1,
                            reason="planned_view_already_occupied",
                            plan_id=plan["plan_id"],
                            length_m=round(float(length), 3))
                capture = self._ai_capture(goal, plan, index)
                self.ai["legs"][-1]["observation"] = capture
                record["observation_result"] = capture
                write_json(folder / f"leg_{index + 1:02d}.json", record)
                if capture.get("canceled") or self.ai_cancel.is_set() or self.stop_latched():
                    return "STOPPED" if self.stop_latched() else "CANCELED"
                incomplete = incomplete or (capture.get("required") and not capture.get("ok"))
                continue
            try:
                with (folder / "driver-events.jsonl").open("a", encoding="utf-8") as log:
                    sent = c2.confirm_leg(self.operator, self.run, plan, log)
            except RuntimeError as error:
                self.ai.update({"error": str(error)})
                self._event("ai_failed", index=index + 1, reason=str(error))
                state_name = "FAILED"
                break
            self._event("ai_confirm", index=index + 1, plan_id=plan["plan_id"])
            deadline = monotonic() + AI_LEG_TIMEOUT_S
            canceled = False
            while monotonic() < deadline:
                if self.stop_latched():
                    state_name = "STOPPED"
                    break
                if self.ai_cancel.is_set():
                    self.ai["phase"] = "CANCELING"
                    canceled = True
                state = self.operator_state()
                if canceled and state.get("phase") == "navigating":
                    try:
                        self.operator.call({"op": "pause", "run_id": self.run.name}, timeout=8)
                    except (OSError, ValueError):
                        pass  # retry while this task is still draining
                if state.get("phase") in ("arrived", "review_required", "stopped",
                                          "stop_failed") and state.get("sample_at", 0) >= sent:
                    break
                sleep(0.12)
            else:
                self.ai.update({"error": "AI 导航超时，已请求安全停止。"})
                self.stop()
                state_name = "FAILED"
                break
            if state_name == "STOPPED":
                break
            state = self.operator_state()
            # Grade against the intended target (station pose or map point),
            # never against the plan's own goal -- that check would be vacuous.
            intended = self._ai_target(goal)
            if intended["kind"] == "point":
                target = (intended["x"], intended["y"], intended.get("yaw") or 0.0)
            else:
                target = (plan["goal_pose"]["x"], plan["goal_pose"]["y"],
                          plan["goal_pose"]["yaw"])
            # c4.analyse_leg: same frozen analysis, but an event with no plan_id
            # and no uuid (Phase A's planning-path navigation_error) is no longer
            # charged to this leg -- see host/driver_c5.py.
            record = c4.analyse_leg(self.run, plan, c2.load_events(self.run), state, sent,
                                    monotonic(), offset, target, "PREV", f"goal_{index + 1}")
            record["goal"] = goal
            record["canceled"] = canceled
            c2.write_json(folder / f"leg_{index + 1:02d}.json", record)
            self.ai["legs"].append({"index": index + 1, "goal": goal,
                                    "ok": bool(record["ok"]), "canceled": canceled,
                                    "status": record["action"]["terminal_status"],
                                    "plan_id": plan["plan_id"]})
            if canceled:
                state_name = "CANCELED"
                break
            if not record["ok"]:
                self._event("ai_failed", index=index + 1, reason="arrival_check_failed")
                state_name = "FAILED"
                break
            self._event("ai_arrived", index=index + 1)
            capture = self._ai_capture(goal, plan, index)
            self.ai["legs"][-1]["observation"] = capture
            record["observation_result"] = capture
            write_json(folder / f"leg_{index + 1:02d}.json", record)
            if capture.get("canceled") or self.ai_cancel.is_set() or self.stop_latched():
                return "STOPPED" if self.stop_latched() else "CANCELED"
            incomplete = incomplete or (capture.get("required") and not capture.get("ok"))
        return "INCOMPLETE" if state_name == "COMPLETED" and incomplete else state_name

    # ------------------------------------------------------------- snapshot ---
    def snapshot(self):
        state = self.operator_state()
        motion = self.motion_state()
        status = self.patrol_status()
        map_json = read_json(self.run / "map.json", {}) or {}
        inventory = read_json(self.run / "inventory.json", {}) or {}
        if inventory.get("run_id") != self.run.name or not inventory.get("task_id"):
            inventory = {}
        telemetry = read_json(self.run / "telemetry/latest.json", {}) or {}
        obstacle = read_json(self.run / "telemetry/obstacle_demo.json", {}) or {}
        telemetry_age = age(self.run / "telemetry/latest.json")
        obstacle_age = age(self.run / "telemetry/obstacle_demo.json")
        produced = telemetry.get("produced_at")
        camera_age = age(self.run / "camera.jpg")
        state_age = age(self.run / "state.json")
        gt_age = age(self.run / "gt.jsonl")
        pose = state.get("pose")
        velocity = state.get("velocity") or {}
        with self.lock:
            switch = dict(self.switch)
            # The coordinator's own live snapshot carries QUIESCING -> SETTLING
            # -> AUTHORITY_TRANSFER while the worker thread is still running;
            # the UI track reads these phases from here.
            live = self.coordinator.snapshot()
            for key in ("phase", "origin", "target", "error", "steps",
                        "started", "finished", "request_count"):
                switch[key] = live.get(key)
            mode = self.mode
            generation = self.generation
            sessions = {sid: {"source": row["source"], "client": row["client"],
                              "last_age_s": round(monotonic() - row["last"], 2)}
                        for sid, row in self.sessions.items()}
            ai = dict(self.ai)
            with self.manual_lock:
                manual = {key: value for key, value in self.manual_nav.items()
                          if key != "plan"}
                manual_plan = self.manual_nav.get("plan")
        stations = []
        for name, row in (status.get("stations") or {}).items():
            stations.append({"name": name, "state": row})
        switch["steps"] = switch.get("steps")[-30:] if switch.get("steps") else []
        payload = {
            "schema": SCHEMA_STATE,
            "source": "LIVE",
            "run_id": self.run.name,
            "now": monotonic(),
            "system": {
                "ros": state_age is not None and state_age <= 3.0,
                "gazebo": gt_age is not None and gt_age <= 3.0,
                "nav2": bool(state.get("arbiter_ready")),
                "operator_phase": state.get("phase"),
                "arbiter_state": motion.get("state"),
                "arbiter_ready": bool(motion.get("ready")),
                "restful": bool(state.get("restful")),
                "stop_latched": self.stop_latched(),
                "stop": read_json(self.control / "cancel_result.json"),
            },
            "mode": {"current": mode, "label": MODE_LABEL.get(mode, mode),
                     "generation": generation, "switch": switch,
                     "labels": MODE_LABEL},
            "robot": {
                "pose": {"x_mm": mm(pose["x"]), "y_mm": mm(pose["y"]),
                         "yaw_urad": urad(pose["yaw"])} if pose else None,
                "velocity": {"linear": velocity.get("linear"), "angular": velocity.get("angular")}
                if velocity else None,
                "owner": state.get("owner"),
                "active_uuid": state.get("active_uuid"),
                "trajectory": state.get("trajectory") or [],
                "executed_path": state.get("actual_path") or [],
                "plan": (state.get("plan") or {}).get("path"),
                "goal": (state.get("plan") or {}).get("goal_pose"),
            },
            "map": {"version": state.get("map_version") or map_json.get("version"),
                    "digest": (map_json.get("version") or ""),
                    "datum": map_json.get("datum")},
            "patrol": {
                "state": status.get("state"),
                "phase": status.get("engine_phase"),
                "label": status.get("label"),
                # W2.69.2: driver phase telemetry, so an operator (or a test)
                # can see primary window / backup navigation / nearby escape.
                "activity": status.get("activity") or {},
                "nearby_used": status.get("nearby_used") or {},
                "route": status.get("route") or [],
                "stations": status.get("stations") or {},
                "station_order": status.get("station_order") or [],
                "completed": status.get("completed") or [],
                "missing": status.get("missing") or [],
                "degraded_reasons": status.get("degraded_reasons") or {},
                "terminal_reason": status.get("terminal_reason"),
                "terminal_note": status.get("terminal_note"),
                "observations": status.get("observations") or [],
                "pause_requested": bool(status.get("pause_requested")),
                "pause_ready": bool(status.get("pause_ready")),
                "pause_stage": status.get("pause_stage"),
                "task_id": status.get("task_id"),
                "pending": self.patrol_pending,
                "engine_alive": bool(status.get("engine_alive")),
                "home_paused": bool(status.get("home_paused")),
                "error": status.get("error"),
                "mission_ok": status.get("mission_ok"),
            },
            "teleop": {
                "mode_gate": motion.get("mode_gate"),
                "owner": motion.get("owner"),
                "lease_client": motion.get("lease_client"),
                "gamepad_ready": bool(motion.get("gamepad_ready")),
                "sessions": sessions,
                "last_release_age_s": round(monotonic() - self.teleop_last, 2)
                if self.teleop_last else None,
            },
            "ai": ai,
            "manual_nav": {**manual, "plan": self._manual_plan_view(manual_plan),
                           "remaining_method": "直线距离（显示值，非沿路径剩余）"},
            "telemetry": {
                "available": telemetry_age is not None and telemetry_age <= 5.0,
                "schema": telemetry.get("schema"),
                "run_id": telemetry.get("run_id"),
                "sequence": telemetry.get("sequence"),
                "source": telemetry.get("source"),
                "produced_age_ms": int(max(0.0, (epoch_time() - produced) * 1000.0))
                if isinstance(produced, (int, float)) else None,
                "sim_now_s": telemetry.get("sim_now_s"),
                "map_mode": telemetry.get("map_mode"),
                "map_publisher": telemetry.get("map_publisher"),
                "pose": telemetry.get("pose"),
                "odom_twist": telemetry.get("odom_twist"),
                "cmd_vel": telemetry.get("cmd_vel"),
                "scan": telemetry.get("scan"),
                "global_plan": telemetry.get("global_plan"),
                "mppi": telemetry.get("mppi"),
                "local_costmap": telemetry.get("local_costmap"),
                "global_costmap": telemetry.get("global_costmap"),
                "amcl_pose": telemetry.get("amcl_pose"),
                "tf": telemetry.get("tf"),
                "map": telemetry.get("map"),
                "config": telemetry.get("config"),
            },
            "obstacle": {
                "status": obstacle.get("status"),
                "active": bool(obstacle.get("active")),
                "pose_map": obstacle.get("pose_map"),
                "pose_world": obstacle.get("pose_world"),
                "method": obstacle.get("method"),
                "updated_age_ms": int(obstacle_age * 1000.0)
                if obstacle_age is not None else None,
                "timeline": (obstacle.get("timeline") or [])[-4:],
            },
            "camera": {"age_s": round(camera_age, 2) if camera_age is not None else None,
                       "ok": camera_age is not None and camera_age <= 2.5},
            "inventory": {**inventory, "slots": inventory.get("slots") or [],
                          "source": inventory.get("source") or "NOT_OBSERVED",
                          "identities": inventory.get("identities") or []},
            "reports": list_reports(self.run),
            "log": self.log_rows[-45:],
        }
        write_json(self.control / "w2_state.json", payload)
        return payload

    def context_payload(self):
        map_json = read_json(self.run / "map.json", {})
        if not map_json or not map_json.get("cells"):
            raise ValueError("live map is not ready")
        digest = map_json.get("version") or ""
        return self.catalog.build_context(map_json, digest)

    # --------------------------------------------------------------- control ---
    def patrol_start(self, stations=None, label=None, *, payload=None):
        return self.task_patrol_start(stations, label, payload=payload)

    def patrol_action(self, op):
        if op not in ("pause", "resume"):
            return {"ok": False, "error": "unknown patrol op"}
        if op == "resume":
            if self.mode != "PATROL" or self.switch.get("busy") or self.stop_latched():
                return {"ok": False, "error": "模式交接未完成或 STOP 已锁存，不能恢复。"}
            if not self.patrol_status().get("pause_ready"):
                return {"ok": False, "error": "正在取消导航或确认停稳，请稍候。"}
        if not self.patrol_engine_alive():
            status = self.patrol_status()
            if op == "resume" and status.get("home_paused"):
                # Every station is observed; only the HOME leg is left.
                self.patrol_command("resume_home")
                self._event("patrol_resume", leg="HOME")
                return {"ok": True, "leg": "HOME"}
            return {"ok": False, "error": "没有正在运行的巡检任务"}
        self.patrol_command(op)
        self._event("patrol_" + op)
        return {"ok": True}

    def stop(self):
        with self.lock:
            if self.stop_requested_at is not None:
                return {"ok": True, "note": "STOP 已请求", "requested_at": self.stop_requested_at}
            self.stop_requested_at = monotonic()
            self.ai_cancel.set()
            self.previews.invalidate()
            self.ai["preview"] = None
        with self.manual_lock:
            if self.manual_nav["phase"] == "PREVIEW":
                self.manual_nav.update({"phase": "IDLE", "plan": None, "pending": None,
                                        "target": None, "remaining_m": None})
                self._event("manual_nav_idle", reason="stop_requested")
        try:
            answer = self.operator.call({"op": "stop", "run_id": self.run.name}, timeout=12)
        except (OSError, ValueError) as error:
            answer = {"ok": False, "error": f"{type(error).__name__}: {error}"}
        self._event("stop_requested", answer=answer.get("ok"))
        return {"ok": True, "answer": answer}
