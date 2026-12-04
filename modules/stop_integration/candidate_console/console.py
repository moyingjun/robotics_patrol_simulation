"""W2.67-07 loopback console. Scoped adapters for the two existing stacks."""

import argparse
import importlib.util
import json
import math
import re
import sys
import threading
import time
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlencode, urlsplit
from urllib.request import ProxyHandler, Request, build_opener

from model_input import ModelInput, NoRedirect
from planning import Grid, PlanningError, Pose, Warehouse, length, order_stations, read_json


HERE = Path(__file__).resolve().parent
RUN_ID = re.compile(r"[a-zA-Z0-9_-]{1,100}")
MAP_ID = re.compile(r"sha256:[0-9a-f]{16}")
MAX_RESPONSE = 12 * 1024 * 1024
CONTENT_POLICY = "default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'"
MOCK_SCRIPT_HASH = "sha256-Vq1bm4RIQhrxaRfk2aceM+OBhm+LdnNfEHDRvK6u33w="


class ApiError(Exception):
    def __init__(self, status, message):
        self.status, self.message = status, message


def finite_range(value, minimum, maximum):
    return type(value) in (int, float) and minimum <= value <= maximum


def map_contract(project):
    path = project / "modules/map_and_control_ui/src/w266_map_contract.py"
    spec = importlib.util.spec_from_file_location("w266_map_contract", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def require_id(value, pattern, message):
    if not isinstance(value, str) or not pattern.fullmatch(value):
        raise ApiError(400, message)
    return value


def require_target(current, requested):
    if not requested or current != requested:
        raise ApiError(409, "运行身份已变化，请刷新页面")


class Stack:
    def __init__(self, port):
        self.origin = f"http://127.0.0.1:{port}"

    def request(self, path, payload=None, kind="json"):
        headers = {"Accept": "application/json" if kind == "json" else "*/*"}
        data = None
        if payload is not None:
            headers.update({"Origin": self.origin, "Content-Type": "application/json"})
            data = json.dumps(payload).encode()
        request = Request(self.origin + path, headers=headers, data=data)
        try:
            with build_opener(ProxyHandler({}), NoRedirect()).open(request, timeout=3) as upstream:
                raw = upstream.read(MAX_RESPONSE + 1)
                media = upstream.headers.get_content_type()
                status = upstream.status
        except HTTPError as error:
            code = error.code
            with error:
                try:
                    obj = json.loads(error.read(8192))
                    message = obj.get("message") or obj.get("error")
                except (ValueError, TypeError, AttributeError):
                    message = None
            fallback = f"后端 {self.origin.rsplit(':', 1)[-1]} 返回 HTTP {code}"
            raise ApiError(code if 400 <= code < 600 else 502,
                           message if isinstance(message, str) else fallback) from error
        except (URLError, OSError, TimeoutError) as error:
            raise ApiError(503, f"无法连接后端 {self.origin.rsplit(':', 1)[-1]}") from error
        if len(raw) > MAX_RESPONSE:
            raise ApiError(502, "后端响应过大")
        if kind != "json":
            if media != kind:
                raise ApiError(502, "后端文件类型有误")
            return status, raw
        try:
            obj = json.loads(raw)
        except (ValueError, UnicodeDecodeError) as error:
            raise ApiError(502, "后端响应为无效 JSON") from error
        if not isinstance(obj, dict):
            raise ApiError(502, "后端响应结构有误")
        return status, obj

    def get(self, path, **params):
        return self.request(path + ("?" + urlencode(params) if params else ""))[1]


class Console:
    def __init__(self, project, planner=None, registration=None, model=None):
        self.auto, self.online = Stack(8808), Stack(8848)
        self.project = project
        self.warehouse = Warehouse(project)
        self.contract = map_contract(project)
        self.planner = planner
        self.registration = registration
        self.model = model or ModelInput()
        self.command_lock = threading.Lock()
        self.plan_lock = threading.Lock()

    def auto_state(self):
        state = self.auto.get("/api/state")
        if (state.get("console") or {}).get("mode") != "LIVE-SUPERVISOR":
            raise ApiError(502, "8808 不是 W2.60 巡检控制台")
        if type((state.get("run") or {}).get("active")) is not bool:
            raise ApiError(502, "8808 未提供有效的运行状态")
        return state

    def online_state(self):
        state = self.online.get("/api/state")
        if state.get("service") != "w266_map_gateway" or state.get("schema") != "w266-map-gateway/1":
            raise ApiError(502, "8848 不是 W2.67-05 网关")
        return state

    def state(self, stack):
        if stack == "online":
            data = self.online_state()
            data["source"] = "LIVE"
            return data
        data = self.auto_state()
        run = data["run"]
        if not run["active"]:
            manager = data.get("manager") or {}
            data = {k: data[k] for k in ("console", "map")}
            data["run"] = {"active": False}
            if manager.get("resumable") and manager.get("run_id") == run.get("id"):
                data["resumable_run"] = run["id"]
            data["last_task"] = {"id": run.get("id"), "phase": run.get("phase")}
        else:
            data.pop("last_run", None)
            if (data.get("manager") or {}).get("run_id") != run.get("id"):
                data["manager"] = None
            if (data.get("inventory") or {}).get("run_id") != run.get("id"):
                data["inventory"] = None
        return {**data, "source": "LIVE"}

    def archive(self, query):
        rid = (query.get("id") or [None])[0]
        active = self.auto_state()["run"]
        if rid is None:
            result = self.auto.get("/api/runs")
            current = self.auto_state()["run"]
            active_ids = {run["id"] for run in (active, current) if run["active"]}
            return {"source": "ARCHIVE", "runs": [r for r in result["runs"] if r["id"] not in active_ids]}
        require_id(rid, RUN_ID, "归档运行 ID 无效")
        if active["active"] and active.get("id") == rid:
            raise ApiError(409, "当前实时运行不可作为归档打开")
        data = self.auto.get("/api/run", id=rid)
        require_target((data.get("summary") or {}).get("id"), rid)
        current = self.auto_state()["run"]
        if current["active"] and current.get("id") == rid:
            raise ApiError(409, "该运行正在续跑")
        return {**data, "source": "ARCHIVE"}

    def camera(self, rid):
        def check():
            state = self.auto_state()
            run = state["run"]
            if not run["active"] or not (state.get("camera") or {}).get("connected"):
                raise ApiError(503, "当前巡检未连接相机")
            require_target(run.get("id"), rid)
            return run.get("pid"), run.get("started_epoch")
        generation = check()
        image = self.auto.request("/api/camera/latest.jpg", kind="image/jpeg")[1]
        if generation != check():
            raise ApiError(409, "相机所属的巡检进程已变化")
        return image

    def auto_action(self, action, body):
        if action not in {"start", "pause", "continue", "resume", "stop"}:
            raise ApiError(404, "巡检动作无效")
        with self.command_lock:
            state = self.auto_state()
            run = state["run"]
            rid = body.get("run_id")
            if action == "start":
                if run["active"]:
                    raise ApiError(409, "已有巡检任务")
                return self.auto.request("/api/mission/start", {"scenario": "SCN-A"})
            require_id(rid, RUN_ID, "需指定当前巡检运行")
            require_target(run.get("id"), rid)
            if action != "resume" and not run["active"]:
                raise ApiError(409, "当前巡检任务已退出")
            if action in {"pause", "continue"}:
                if run.get("stop_requested"):
                    raise ApiError(409, "安全停止已受理")
                result = self.auto.request("/api/mission/pause", {"paused": action == "pause"})
            elif action == "resume":
                if run["active"] or not (state.get("manager") or {}).get("resumable"):
                    raise ApiError(409, "此运行当前不能续跑")
                result = self.auto.request("/api/mission/resume", {"run_id": rid})
            else:
                result = self.auto.request("/api/mission/stop", {})
            require_target(result[1].get("run_id"), rid)
            return result

    def online_stop(self, body):
        rid = require_id(body.get("run_id"), RUN_ID, "需指定当前在线运行")
        with self.command_lock:
            require_target(self.online_state().get("run_id"), rid)
            return self.online.request("/api/operator/stop", {"run_id": rid, "operator": True, "action": "stop"})

    def online_grid(self, rid, mid):
        require_id(rid, RUN_ID, "在线运行 ID 无效")
        require_id(mid, MAP_ID, "地图版本无效")
        grid = self.online.get("/api/map/grid", v=mid)
        require_target(grid.get("run_id"), rid)
        if grid.get("stale") is not False or grid.get("source") != "nav_msgs/OccupancyGrid" or grid.get("map_id") != mid:
            raise ApiError(409, "地图已变化或过期，请刷新")
        return grid

    def navigation_state(self, state, rid, mid):
        require_target(state.get("run_id"), rid)
        robot, grid = state.get("robot") or {}, state.get("map") or {}
        supervisor = state.get("supervisor") or {}
        telemetry = supervisor.get("telemetry") or {}
        if (grid.get("map_id") != mid or grid.get("stale") is not False or robot.get("ok") is not True
                or robot.get("frame_id") != "map" or not finite_range(robot.get("age_s"), 0, 1.0)):
            raise ApiError(409, "地图或机器人实时定位有变化，请刷新")
        if (state.get("run_state") != "READY" or state.get("stop") or supervisor.get("navigation_open") is not True
                or not finite_range(state.get("supervisor_age_s"), 0, 5)
                or telemetry.get("active_goal") is not False):
            raise ApiError(409, "请在当前运行就绪、无活动目标且未锁定 STOP 时规划")
        return Pose.read(robot)

    def task(self, body):
        if "task" in body:
            task, source = body["task"], "STRUCTURED"
        else:
            text = body.get("instruction")
            if not isinstance(text, str) or not 1 <= len(text.strip()) <= 400:
                raise ApiError(400, "请输入 1 到 400 字的任务")
            if self.model.configured:
                task, source = self.model.interpret(text, self.warehouse), "MODEL"
            else:
                task, source = self.warehouse.interpret(text), "RULES"
        return {**self.warehouse.resolve(task), "parser": source, "execution": "DISABLED"}

    def registered_waypoints(self, task, rid, mid):
        if self.registration is None:
            raise ApiError(409, "缺少此在线地图的仓库坐标配准，当前只能解析货位")
        item = read_json(self.registration)
        if item.get("run_id") != rid or item.get("map_id") != mid or item.get("scenario") != "SCN-A":
            raise ApiError(409, "仓库配准与本次运行或地图版本不同")
        transform = Pose.read(item.get("world_to_map"))
        c, s = math.cos(transform.yaw), math.sin(transform.yaw)

        def to_map(waypoint):
            x, y = waypoint["world"]
            return Pose(transform.x + x * c - y * s, transform.y + x * s + y * c,
                        math.atan2(math.sin(waypoint["yaw"] + transform.yaw), math.cos(waypoint["yaw"] + transform.yaw)))

        stations = {s["name"]: to_map(s) for s in self.warehouse.route["stations"] if s["name"] in task["stations"]}
        return stations, to_map(self.warehouse.route["home"]) if task["return_home"] else None

    def preview(self, body, task=None):
        rid = require_id(body.get("run_id"), RUN_ID, "在线运行 ID 无效")
        mid = require_id(body.get("map_id"), MAP_ID, "地图版本无效")
        grid = Grid(self.contract, self.online_grid(rid, mid))
        if task is None:
            goals = grid.targets(body.get("mode"), body.get("poses"))
        else:
            stations, home = self.registered_waypoints(task, rid, mid)
            for point in [*stations.values(), *([home] if home is not None else [])]:
                grid.require_free(point)
        if self.planner is None:
            raise ApiError(503, "Nav2 预览桥未启动或 ROS 运行环境不可用")
        if not self.plan_lock.acquire(blocking=False):
            raise ApiError(409, "正在计算另一条路线")
        try:
            start = self.navigation_state(self.online_state(), rid, mid)
            deadline = time.monotonic() + 30

            def compute(origin, target):
                self.navigation_state(self.online_state(), rid, mid)
                return self.planner.compute(mid, origin, target, deadline)

            order = None
            if task is not None:
                policy = task["task"].get("order", "shortest")
                order, _ = order_stations(start, stations, home, compute, policy)
                goals = [home if label == "HOME" else stations[label] for label in order]
            path = compute(start, goals)
            end = self.navigation_state(self.online_state(), rid, mid)
            if math.dist(start.xy(), end.xy()) > 0.20:
                raise ApiError(409, "规划期间机器人位置变化，请重新预览")
            return {"source": "NAV2", "run_id": rid, "map_id": mid, "path": path,
                    "waypoints": [asdict(pose) for pose in goals], "distance_m": length(path),
                    "order": order, "execution": "DISABLED"}
        finally:
            self.plan_lock.release()


def make_handler(console):
    assets = {
        "/": (HERE / "web/index.html", "text/html; charset=utf-8"),
        "/stop_evidence.js": (HERE / "web/stop_evidence.js", "text/javascript; charset=utf-8"),
        "/console.js": (HERE / "web/console.js", "text/javascript; charset=utf-8"),
        "/desk.css": (HERE / "web/desk.css", "text/css; charset=utf-8"),
    }
    prototype = console.project / "modules/map_and_control_ui/ui_prototype"
    for name, path, media in (
        ("prototype.css", "css/console.css", "text/css; charset=utf-8"),
        ("keyboard.js", "js/keyboard.js", "text/javascript; charset=utf-8"),
        ("gamepad.js", "js/gamepad.js", "text/javascript; charset=utf-8"),
    ):
        assets["/" + name] = (prototype / path, media)
    assets["/mock/"] = (prototype / "index.html", "text/html; charset=utf-8")
    assets["/mock/css/console.css"] = assets["/prototype.css"]
    for name in ("adapters", "app", "camera", "gamepad", "keyboard", "map-data", "map-engine"):
        path = f"js/{name}.js"
        assets[f"/mock/{path}"] = (prototype / path, "text/javascript; charset=utf-8")

    class Handler(BaseHTTPRequestHandler):
        def output(self, status, data, media="application/json; charset=utf-8", policy=CONTENT_POLICY):
            if not isinstance(data, bytes):
                data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", media)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", policy)
            self.end_headers()
            self.wfile.write(data)

        def local(self, write=False):
            host = self.headers.get("Host")
            allowed = {f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"}
            if host not in allowed or write and self.headers.get("Origin") != f"http://{host}":
                raise ApiError(403, "请从本机控制台操作")

        def body(self):
            if self.headers.get_content_type() != "application/json":
                raise ApiError(415, "请求需使用 JSON")
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 65000:
                    raise ValueError
                obj = json.loads(self.rfile.read(size))
                if not isinstance(obj, dict):
                    raise ValueError
                return obj
            except (ValueError, UnicodeDecodeError) as error:
                raise ApiError(400, "请求 JSON 或长度无效") from error

        def safe(self, action):
            try:
                self.connection.settimeout(5)
                action()
            except (BrokenPipeError, ConnectionResetError):
                pass
            except ApiError as error:
                self.output(error.status, {"error": error.message})
            except PlanningError as error:
                self.output(422, {"error": str(error)})
            except (ValueError, OSError, KeyError, TypeError) as error:
                self.log_error("%s", type(error).__name__)
                self.output(502, {"error": "本机配置或后端数据格式有误"})

        def do_GET(self):
            self.safe(self.get)

        def get(self):
            self.local()
            uri = urlsplit(self.path)
            path, query = uri.path, parse_qs(uri.query)
            first = lambda name: (query.get(name) or [None])[0]
            if path in assets:
                asset, media = assets[path]
                policy = CONTENT_POLICY
                if path == "/mock/":
                    policy += f"; script-src 'self' '{MOCK_SCRIPT_HASH}'"
                return self.output(200, asset.read_bytes(), media, policy)
            if path == "/api/settings":
                return self.output(200, {"model_configured": console.model.configured,
                                         "ros_preview_configured": console.planner is not None,
                                         "route": console.warehouse.route, "teleop": False,
                                         "nav_execution": False})
            if path in ("/api/auto/state", "/api/online/state"):
                return self.output(200, console.state(path.split("/")[2]))
            if path == "/api/auto/map":
                image = console.auto.request("/api/map.png", kind="image/png")[1]
                return self.output(200, image, "image/png")
            if path == "/api/auto/camera":
                rid = require_id(first("run"), RUN_ID, "相机请求缺少运行 ID")
                return self.output(200, console.camera(rid), "image/jpeg")
            if path == "/api/auto/log":
                rid = require_id(first("run"), RUN_ID, "日志请求缺少运行 ID")
                run = console.auto_state()["run"]
                require_target(run.get("id"), rid)
                if not run["active"]:
                    raise ApiError(409, "该运行日志已结束实时更新")
                data = console.auto.get("/api/log", run=rid, since=0)
                require_target(data.get("run_id"), rid)
                return self.output(200, {"run_id": rid, "items": data["items"][-30:]})
            if path == "/api/auto/archive":
                return self.output(200, console.archive(query))
            if path == "/api/online/grid":
                return self.output(200, console.online_grid(first("run"), first("v")))
            raise ApiError(404, "未找到此接口")

        def do_POST(self):
            self.safe(self.post)

        def post(self):
            self.local(write=True)
            request = self.body()
            path = urlsplit(self.path).path
            if path.startswith("/api/auto/action/"):
                return self.output(*console.auto_action(path.rsplit("/", 1)[-1], request))
            if path == "/api/online/stop":
                return self.output(*console.online_stop(request))
            if path == "/api/online/preview":
                return self.output(200, console.preview(request))
            if path == "/api/tasks/resolve":
                return self.output(200, console.task(request))
            if path == "/api/tasks/preview":
                task = console.task({"task": request.get("task")})
                return self.output(200, console.preview(request, task))
            raise ApiError(404, "未找到或未启用此接口")

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=HERE.parents[1])
    parser.add_argument("--port", type=int, default=8846)
    parser.add_argument("--nav2-preview", action="store_true")
    parser.add_argument("--registration", type=Path)
    args = parser.parse_args()
    if args.port in (8808, 8848) or not 1 <= args.port <= 65535:
        parser.error("Use a separate local port")
    console = Console(args.project_root, registration=args.registration)
    if args.nav2_preview:
        from nav2_preview import RosPlanner
        console.planner = RosPlanner(console.contract)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(console)) as server:
            print(f"W2.67-07 console on http://127.0.0.1:{args.port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if console.planner:
            console.planner.close()


if __name__ == "__main__":
    main()

