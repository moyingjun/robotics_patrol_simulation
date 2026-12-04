"""Serve the integrated operator surface on the candidate's private socket."""
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
from threading import Lock, Thread
from time import monotonic, sleep
from urllib.parse import urlsplit

from runtime12 import ASSETS, HERE, W10, runtime10
from console import ApiError, CONTENT_POLICY
import mission10
from console_state import compact
from execution import execute
from planner import build, frozen
from planner10 import Catalog
from planning import PlanningError

KEYBOARD_KEYS = {"Space", "KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp",
                 "ArrowDown", "ArrowLeft", "ArrowRight", "Control", "Shift"}
MOTION_FIELDS = {
    "claim": {"run_id", "op", "client"},
    "claim_gamepad": {"run_id", "op", "client"},
    "keys": {"run_id", "op", "token", "seq", "keys", "focused", "deadman"},
    "release": {"run_id", "op", "token", "reason"},
}
TASK_FIELDS = {
    "area": {"area"},
    "level": {"area", "level"},
    "slots": {"slots"},
    "random": {"area", "level", "quantity"},
    "language": {"instruction"},
}


def task_request(body, catalog):
    kind = body.get("kind")
    if not isinstance(kind, str) or kind not in TASK_FIELDS:
        raise ApiError(400, "请选择巡检范围。")
    if set(body) != {"kind", "recovery", *TASK_FIELDS[kind]} or type(body["recovery"]) is not bool:
        raise ApiError(400, "请补全巡检条件。")
    options = {"auto_recovery": body["recovery"]}
    request = {"parser": "RULES", "options": options, "routine": kind != "language"}
    if kind == "language":
        instruction = body["instruction"]
        if not isinstance(instruction, str) or not instruction.strip() or len(instruction) > 200:
            raise ApiError(400, "请输入 1–200 字的巡检指令。")
    elif kind == "slots":
        slots = body["slots"]
        if (not isinstance(slots, list) or not slots or any(type(s) is not str for s in slots)
                or len(slots) != len(set(slots)) or set(slots) - catalog.slots.keys()):
            raise ApiError(400, "请从当前地图登记中选择货位。")
        request["slots"] = slots
        # The signature binds the complete selected list even where displaying every ID would exceed 200 characters.
        instruction = f"巡检 {len(slots)} 个货位"
    else:
        area, level = body["area"], body.get("level")
        if not isinstance(area, str) or area not in catalog.areas:
            raise ApiError(400, "请选择当前仓库的区域。")
        scope = [row for row in catalog.layout.values() if catalog.area(row["rack_id"]) == area]
        if kind == "level" or level is not None:
            if type(level) is not int:
                raise ApiError(400, "请选择楼层。")
            scope = [row for row in scope if int(row["level"][1:]) == level]
            if not scope:
                raise ApiError(400, "所选区域没有该楼层的货位。")
        where = f"{area} 区" + (f"第{level}层" if level is not None else "")
        if kind == "random":
            count = body["quantity"]
            if type(count) is not int or not 1 <= count <= len(scope):
                raise ApiError(400, f"抽检数量应为 1–{len(scope)}。")
            instruction = f"{where}随机抽查 {count} 个货位"
        else:
            instruction = f"巡检 {where}所有货位"
    request["instruction"] = instruction if kind == "language" else instruction + "，完成后返回 HOME。"
    return request


def build_for_console(console, run, body, parent):
    body = dict(body)
    routine = body.pop("routine", False)
    item = build(console, run, body, parent)
    if routine:
        item["navigation_authority"]["motion_mode"] = "AUTO_PATROL"
        item["plan_hash"] = frozen.plan_hash(item)
    return item


class SharedMission(mission10.MissionService):
    def __init__(self, run):
        super().__init__(run)
        self.reservation = run / "control/mission-reserved"
        self.stop_lock = Lock()
        self.stop_requested = False
        self.gamepad_process = None
        self.gamepad_pending_until = 0.0

    def gamepad_status(self):
        if self.gamepad_process is None:
            return "idle"
        code = self.gamepad_process.poll()
        if code is None:
            return "starting" if monotonic() < self.gamepad_pending_until else "listening"
        return "not_detected" if code == 12 else "unavailable"

    def connect_gamepad(self, body):
        if body != {"run_id": self.run.name}:
            raise ApiError(409, "仿真实例已变化，请刷新。")
        if not self.lock.acquire(blocking=False):
            raise ApiError(409, "正在处理任务，请稍后再连接手柄。")
        try:
            if self.stop_requested or self.closing or self.active or not self.restful():
                raise ApiError(409, "请先结束巡检，等待机器人停稳并放权。")
            if self.gamepad_process is None or self.gamepad_process.poll() is not None:
                driver = HERE.parent / "stop_evidence_tools/joy_inputs.sh"
                env = {**os.environ, "W260_RUN_TOKEN": self.run.name, "W266_RUN_TOKEN": self.run.name}
                with (HERE / "raw" / self.run.name / "gamepad-input.log").open("ab") as log:
                    self.gamepad_process = subprocess.Popen(
                        ["bash", str(driver)], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                self.gamepad_pending_until = monotonic() + 8.0
            return {"status": self.gamepad_status()}
        finally:
            self.lock.release()

    def close_gamepad(self):
        process = self.gamepad_process
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=4)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=2)

    def prepare(self, body):
        with self.lock:
            if self.stop_requested or not self.restful():
                raise PlanningError("请先释放驾驶控制，等机器人停稳后再计算路线。")
            return super().prepare(body)

    def confirm(self, body, requester):
        with self.lock:
            if self.stop_requested:
                raise PlanningError("安全停止已提交。")
            try:
                with self.reservation.open("x", encoding="utf-8") as stream:
                    stream.write(self.run.name)
            except FileExistsError as error:
                raise PlanningError("当前有巡检正在确认或执行。") from error
            try:
                return super().confirm(body, requester)
            except Exception:
                self.reservation.unlink(missing_ok=True)
                raise

    def execute(self, ticket, item):
        try:
            execute(self, ticket, item)
        finally:
            with self.lock:
                self.reservation.unlink(missing_ok=True)

    def status(self, mid=None):
        info = super().status(mid)
        if mid:
            info["recovery"] = compact(info, self.ticket(mid))
        return info

    def operator_motion(self, body):
        op = body.get("op")
        if not isinstance(op, str) or set(body) != MOTION_FIELDS.get(op):
            raise ApiError(400, "驾驶请求无效。")
        if body["run_id"] != self.run.name:
            raise ApiError(409, "仿真实例已变化，请刷新。")
        if op in {"claim", "claim_gamepad"}:
            if not isinstance(body["client"], str) or not 1 <= len(body["client"]) <= 80:
                raise ApiError(400, "驾驶请求无效。")
            if not self.lock.acquire(blocking=False):
                raise ApiError(409, "正在处理巡检请求，请稍后。")
            try:
                if self.active or self.stop_requested or self.closing:
                    raise ApiError(409, "当前巡检或安全停止占用操作权。")
                return self.send_motion(body)
            finally:
                self.lock.release()
        if not isinstance(body["token"], str) or len(body["token"]) != 32:
            raise ApiError(400, "驾驶授权无效。")
        if op == "release" and (not isinstance(body["reason"], str) or len(body["reason"]) > 80):
            raise ApiError(400, "放权请求无效。")
        if op == "keys" and (
            type(body["seq"]) is not int or body["seq"] < 0
            or not isinstance(body["keys"], list) or len(body["keys"]) > len(KEYBOARD_KEYS)
            or any(not isinstance(key, str) or key not in KEYBOARD_KEYS for key in body["keys"])
            or type(body["focused"]) is not bool or type(body["deadman"]) is not bool
        ):
            raise ApiError(400, "键盘输入无效。")
        return self.send_motion(body)

    def send_motion(self, body):
        try:
            response = mission10.motion(self.run, body)
        except OSError as error:
            raise ApiError(503, "驾驶接口暂未就绪。") from error
        if not response.get("ok"):
            guidance = "等待机器人停稳、巡检结束或操作权释放后再申请。"
            if body["op"] == "claim_gamepad":
                guidance = "请先连接实际手柄，按住使能键，并等待机器人停稳。"
            raise ApiError(409, guidance)
        return response

    def emergency_stop(self, body):
        if body != {"run_id": self.run.name}:
            raise ApiError(409, "仿真实例已变化，请刷新。")
        with self.stop_lock:
            if not self.stop_requested:
                self.stop_requested = True
                Thread(target=self.stop_worker, daemon=True).start()
        return {"accepted": True}

    def stop_worker(self):
        try:
            mission10.stop_formal(self.run)
        except (OSError, ValueError) as error:
            print(f"STOP: {error}", flush=True)

    def workspace(self):
        state = self.status()
        try:
            auto = self.console.state("auto")
        except ApiError:
            auto = {}
        current = auto.get("run", {}).get("id") == self.run.name
        stop = mission10.read(self.run / "control/stop_progress.json")
        receipt = mission10.read(self.run / "control/cancel_result.json")
        inventory = auto.get("inventory") or {}
        fresh = current and inventory.get("run_id") == self.run.name and inventory.get("source") != "last_run"
        counts = {}
        for row in inventory.get("slots", ()) if fresh else ():
            name = str(row.get("state", "UNKNOWN")).upper()
            counts[name] = counts.get(name, 0) + 1
        anomalies = inventory.get("anomalies")
        state.update(robot=auto.get("robot") if current else None,
                     map=auto.get("map") if current else None,
                     camera=bool(current and (auto.get("camera") or {}).get("connected")),
                     gamepad_input=self.gamepad_status(),
                     inventory={"counts": counts, "anomalies": len(anomalies) if isinstance(anomalies, list) else None} if counts else None,
                     stop=(receipt or stop or {"phase":"STOP_REQUESTED"}) if self.stop_requested or receipt or stop else None)
        return state


mission10.MissionService = SharedMission
mission10.build = build_for_console
runtime10.HERE = HERE
reference = runpy.run_path(str(W10 / "web10.py"))
service = reference["service"]
UnixHTTP = reference["UnixHTTP"]


class Handler(reference["Handler"]):
    def get(self):
        name = urlsplit(self.path).path
        if name in ASSETS:
            self.local()
            asset, media = ASSETS[name]
            return self.output(200, (HERE / asset).read_bytes(), media, CONTENT_POLICY)
        if name == "/api/mission/operator/state":
            self.local()
            return self.output(200, service.workspace())
        if name == "/api/mission/operator/catalog":
            self.local()
            catalog = Catalog(service.run)
            entries = sorted(catalog.layout.values(), key=lambda row: row["slot_id"])
            return self.output(200, {"slots": [{"id": row["slot_id"], "area": catalog.area(row["rack_id"]),
                                               "level": int(row["level"][1:])} for row in entries]})
        if name not in {"/api/auto/map", "/api/auto/camera", "/api/mission/state", "/api/mission/history"}:
            raise ApiError(404, "请从工作台首页继续。")
        return super().get()

    def post(self):
        action = urlsplit(self.path).path
        if action in {"/api/mission/confirm", "/api/mission/pause", "/api/mission/resume"}:
            return super().post()
        if action not in {"/api/mission/operator/motion", "/api/mission/operator/stop",
                          "/api/mission/operator/create", "/api/mission/operator/gamepad"}:
            raise ApiError(404, "请从工作台首页继续。")
        self.local(write=True)
        body = self.body()
        if action.endswith("/motion"):
            return self.output(200, service.operator_motion(body))
        if action.endswith("/stop"):
            return self.output(202, service.emergency_stop(body))
        if action.endswith("/gamepad"):
            return self.output(202, service.connect_gamepad(body))
        try:
            plan = service.prepare(task_request(body, Catalog(service.run)))
        except PlanningError as error:
            raise ApiError(409, str(error)) from error
        return self.output(200, plan)


def main():
    path = Path(os.environ["W09_SOCKET_DIR"]) / "web.sock"
    try:
        with UnixHTTP(str(path), Handler) as server:
            os.chmod(path, 0o600)
            server.timeout = .3

            def close(_signal, _frame):
                service.closing = True

            signal.signal(signal.SIGTERM, close)
            print("Integrated operator console serving private Unix socket.", flush=True)
            while not service.closing:
                server.handle_request()
            deadline = monotonic() + 45
            while service.active and monotonic() < deadline:
                sleep(.1)
    finally:
        service.close_gamepad()
        path.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
