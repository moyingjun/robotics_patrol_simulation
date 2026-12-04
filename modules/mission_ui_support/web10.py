"""Extend the existing unified console with an isolated mission page."""
from pathlib import Path
import os
import socketserver
import signal
from time import monotonic, sleep
from urllib.parse import parse_qs, urlsplit

from runtime10 import HERE, PORT, R3
from console import CONTENT_POLICY, ApiError, make_handler
from mission10 import MissionService
from planning import PlanningError
from motion import Denied

service = MissionService(Path(os.environ["CLOSEOUT_FORMAL_RUN"]))
base = make_handler(service.console)
STYLE = HERE / "mission.css"
SCRIPT = HERE / "mission-ui.js"
PAGE = HERE / "mission-ui.html"


class Handler(base):
    def address_string(self):
        return "local-console"

    def get(self):
        self.local()
        uri = urlsplit(self.path)
        name = uri.path
        query = parse_qs(uri.query)
        if name == "/":
            static = R3 / "candidate_console/web/index.html"
            text = static.read_text(encoding="utf-8")
            mark = '<a class="ghost-btn" id="mock"'
            link = '<a class="ghost-btn" href="/ai/">AI 自主任务</a>'
            return self.output(200, text.replace(mark, link + mark, 1).encode(), "text/html; charset=utf-8", CONTENT_POLICY)
        if name in {"/ai/", "/mission.css", "/mission-ui.js"}:
            target, media = {"/ai/": (PAGE, "text/html; charset=utf-8"),
                             "/mission.css": (STYLE, "text/css; charset=utf-8"),
                             "/mission-ui.js": (SCRIPT, "text/javascript; charset=utf-8")}[name]
            return self.output(200, target.read_bytes(), media, CONTENT_POLICY)
        if name == "/api/mission/catalog":
            from planner10 import Catalog
            catalog = Catalog(service.run)
            return self.output(200, {"areas": sorted(catalog.areas),
                                     "levels": sorted({int(x["level"][1:]) for x in catalog.layout.values()})})
        if name == "/api/mission/state":
            return self.output(200, service.status(query.get("id", [None])[0]))
        if name == "/api/mission/history":
            return self.output(200, {"source": "ARCHIVE", "items": service.historical()})
        return super().get()

    def post(self):
        self.local(write=True)
        request = self.body()
        name = urlsplit(self.path).path
        if not name.startswith("/api/mission/"):
            raise ApiError(403, "任务控制必须经本地委托入口。")
        action = name.rsplit("/", 1)[-1]
        try:
            if action == "plan":
                if set(request) - {"instruction", "slots", "parser", "options", "parent_mission_id", "defer"}:
                    raise PlanningError("任务参数无效。")
                return self.output(200, service.prepare(request))
            if action == "confirm":
                return self.output(202, service.confirm(request, "browser"))
            return self.output(202, service.control(action, request))
        except (PlanningError, Denied) as error:
            return self.output(409, {"error": str(error)})


class UnixHTTP(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True
    server_port = PORT
    server_name = "127.0.0.1"


if __name__ == "__main__":
    path = Path(os.environ["W09_SOCKET_DIR"]) / "web.sock"
    try:
        with UnixHTTP(str(path), Handler) as server:
            os.chmod(path, 0o600)
            print("Mission API serving private Unix socket.", flush=True)
            server.timeout = .3
            def close(_signal, _frame):
                service.closing = True
            signal.signal(signal.SIGTERM, close)
            while not service.closing:
                server.handle_request()
            deadline = monotonic() + 45
            while service.active and monotonic() < deadline:
                sleep(.1)
    finally:
        path.unlink(missing_ok=True)
