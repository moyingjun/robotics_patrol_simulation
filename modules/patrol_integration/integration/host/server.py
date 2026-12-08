"""B workbench HTTP server: loopback gateway and same-origin control requests.

Reuses the C6 telemetry and motion adapters; B adds task receipts, observed
inventory and task-scoped read-only reports/evidence. Default gateway 8910;
the validated loopback browser proxy exposes port 8911 in mirrored WSL.
"""
import hashlib
import json
import math
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
from threading import Thread
from time import monotonic
from time import time as epoch_time
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "vendor" / "gamepad"))
sys.path.insert(0, str(HERE.parent / "vendor" / "ai_task"))

from patrol_backend import Workbench, read_json, write_json      # noqa: E402
from task_evidence import task_root, list_reports
from gamepad_actions import cancel_navigation              # noqa: E402
from usb_status import read_usb_status, usb_heartbeat      # noqa: E402

PORT = int(os.environ.get("W26717B_GATEWAY_PORT", "8910"))
ORIGIN = f"http://127.0.0.1:{PORT}"
WEB = HERE.parents[3] / "frontend/workbench"
DATA = HERE.parent / "data"
ASSETS = {
    "/": (WEB / "index.html", "text/html; charset=utf-8"),
    "/static/app.js": (WEB / "static/app.js", "text/javascript; charset=utf-8"),
    "/static/api.js": (WEB / "static/api.js", "text/javascript; charset=utf-8"),
    "/static/mapview.js": (WEB / "static/mapview.js", "text/javascript; charset=utf-8"),
    "/static/telemetry.js": (WEB / "static/telemetry.js", "text/javascript; charset=utf-8"),
    "/static/style.css": (WEB / "static/style.css", "text/css; charset=utf-8"),
    "/static/c6.css": (WEB / "static/c6.css", "text/css; charset=utf-8"),
    "/static/workbench.css": (WEB / "static/workbench.css", "text/css; charset=utf-8"),
    "/static/camera-pip.js": (WEB / "static/camera-pip.js", "text/javascript; charset=utf-8"),
    "/static/task-results.js": (WEB / "static/task-results.js", "text/javascript; charset=utf-8"),
    "/static/announcer.js": (WEB / "static/announcer.js", "text/javascript; charset=utf-8"),
    "/static/voice-events.js": (WEB / "static/voice-events.js", "text/javascript; charset=utf-8"),
    "/static/gamepad.js": (WEB / "static/gamepad.js", "text/javascript; charset=utf-8"),
    "/static/gamepad.css": (WEB / "static/gamepad.css", "text/css; charset=utf-8"),
    "/static/ai-task.js": (WEB / "static/ai-task.js", "text/javascript; charset=utf-8"),
    "/static/region-selection.js": (WEB / "static/region-selection.js",
                                    "text/javascript; charset=utf-8"),
    "/static/ai-task.css": (WEB / "static/ai-task.css", "text/css; charset=utf-8"),
}

TELEMETRY_LAYERS = {
    "/api/w2/telemetry/latest": "latest.json",
    "/api/w2/telemetry/scan": "scan.json",
    "/api/w2/telemetry/plan": "plan.json",
    "/api/w2/telemetry/mppi": "mppi.json",
    "/api/w2/telemetry/candidates": "mppi_candidates.json",
    "/api/w2/telemetry/costmap/local": "costmap_local.json",
    "/api/w2/telemetry/costmap/global": "costmap_global.json",
    "/api/w2/telemetry/map": "map.json",
    "/api/w2/telemetry/diagnostics": "diagnostics.json",
    "/api/w2/telemetry/obstacle": "obstacle_demo.json",
}

_AI_PLANNER = None


def ai_planner():
    """Lazy import: P3/jsonschema cost is only paid on the first AI request."""
    global _AI_PLANNER
    if _AI_PLANNER is None:
        import task_planner
        _AI_PLANNER = task_planner
    return _AI_PLANNER


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    bench = None

    # --------------------------------------------------------------- helpers --
    def local(self):
        # The launcher's forwarder speaks to us as 127.0.0.1:8884; a direct
        # WSL browser may also use localhost:8884.  Nothing else is accepted.
        return self.headers.get("Host") in (f"127.0.0.1:{PORT}", f"localhost:{PORT}")

    def body(self, limit=65536):
        size = int(self.headers.get("Content-Length") or 0)
        if not 0 < size <= limit:
            raise ValueError("invalid request size")
        if not self.headers.get("Content-Type", "").startswith("application/json"):
            raise ValueError("JSON content type required")
        payload = json.loads(self.rfile.read(size))
        if not isinstance(payload, dict):
            raise ValueError("JSON object required")
        return payload

    def write(self, body, kind="application/json; charset=utf-8", status=200, etag=None):
        if isinstance(body, dict):
            body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if etag:
            self.send_header("ETag", etag)
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; script-src 'self'; frame-ancestors 'none'")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except OSError:
            pass

    def not_modified(self, etag):
        self.send_response(304)
        self.send_header("ETag", etag)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

    def telemetry_layer(self, path):
        """Serve one collector layer with run binding + freshness metadata."""
        name = TELEMETRY_LAYERS[path]
        document = self.bench.run / "telemetry" / name
        try:
            stat = document.stat()
            payload = json.loads(document.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return self.write({"ok": False, "layer": name, "state": "NOT_AVAILABLE",
                               "error": "layer has not been produced yet"}, status=503)
        if not isinstance(payload, dict) or payload.get("run_id") != self.bench.run.name:
            return self.write({"ok": False, "layer": name, "state": "RUN_MISMATCH",
                               "error": "layer belongs to another run"}, status=409)
        if payload.get("state") == "NOT_AVAILABLE":
            # A bridge stub: the stream itself is unavailable, not this run.
            # 503 keeps the page's previous frame (if any) and shows the reason.
            return self.write({"ok": False, "layer": name, "state": "NOT_AVAILABLE",
                               "run_id": payload.get("run_id"),
                               "reason": payload.get("reason") or "stream unavailable",
                               "error": payload.get("reason") or "stream unavailable"},
                              status=503)
        payload["served_at"] = epoch_time()
        payload["served_file_age_ms"] = int(max(0.0, epoch_time() - stat.st_mtime) * 1000)
        if path == "/api/w2/telemetry/map":
            # Mode/publishers change independently of the occupancy bytes.
            identity = "|".join((str(payload.get("version") or "none"),
                                 str(payload.get("mode") or "?"),
                                 ",".join(payload.get("publishers") or [])))
            tag = '"' + hashlib.sha256(identity.encode()).hexdigest()[:24] + '"'
            if self.headers.get("If-None-Match") == tag:
                return self.not_modified(tag)
            return self.write(payload, etag=tag)
        return self.write(payload)

    def guard_origin(self):
        origin = self.headers.get("Origin")
        if not self.local() or origin not in (ORIGIN, f"http://localhost:{PORT}"):
            self.write({"ok": False, "error": "origin rejected"}, status=403)
            return False
        return True

    # ------------------------------------------------------------------ GET ---
    def do_GET(self):
        if not self.local():
            return self.write({"error": "host rejected"}, status=403)
        url = urlsplit(self.path)
        path = url.path
        if path in ASSETS:
            asset, kind = ASSETS[path]
            try:
                return self.write(asset.read_bytes(), kind)
            except OSError:
                return self.write({"error": "asset missing"}, status=500)
        if path == "/favicon.ico":
            return self.write(b"", status=204)
        try:
            if path == "/api/w2/status":
                payload = self.bench.snapshot()
                teleop = payload.setdefault("teleop", {})
                teleop["usb"] = read_usb_status(self.bench.run)
                return self.write(payload)
            if path == "/api/w2/context":
                return self.write(self.bench.context_payload())
            if path == "/api/w2/map":
                payload = read_json(self.bench.run / "map.json")
                if not payload:
                    raise OSError("map not ready")
                return self.write(payload)
            if path == "/api/w2/camera":
                photo = self.bench.run / "camera.jpg"
                if not photo.is_file() or epoch_time() - photo.stat().st_mtime > 2.5:
                    raise OSError("camera not current")
                return self.write(photo.read_bytes(), "image/jpeg")
            if path == "/api/w2/perception":
                rows = self.bench.vision_records.snapshot(limit=60)
                return self.write({"run_id": self.bench.run.name, "frames": [
                    {"sim_stamp": frame.get("sim_stamp"),
                     "markers": [m.get("marker_id") for m in frame.get("markers", [])],
                     "window": frame.get("window")} for frame in rows]})
            if path == "/api/w2/reports":
                return self.write({"run_id": self.bench.run.name, "reports": list_reports(self.bench.run)})
            if path.startswith("/api/w2/reports/"):
                filename = path.rsplit("/", 1)[1]
                task_id, extension = filename.rsplit(".", 1)
                if extension not in ("json", "md"):
                    raise ValueError("unknown report format")
                root = task_root(self.bench.run, task_id)
                basename = "acceptance_brief" if url.query == "kind=brief" else "report"
                report = read_json(root / (basename + ".json"), {}) or {}
                if report.get("run_id") != self.bench.run.name or report.get("task_id") != task_id:
                    raise ValueError("report identity mismatch")
                kind = "application/json; charset=utf-8" if extension == "json" else "text/markdown; charset=utf-8"
                return self.write((root / (basename + "." + extension)).read_bytes(), kind)
            if path.startswith("/api/w2/evidence/"):
                parts = path.removeprefix("/api/w2/evidence/").split("/")
                root = task_root(self.bench.run, parts[0]).resolve()
                asset = root.joinpath(*parts[1:]).resolve()
                if not asset.is_relative_to(root / "patrol") or asset.suffix not in (".json", ".jsonl", ".jpg", ".png"):
                    raise ValueError("unknown observation evidence")
                kind = {".jpg": "image/jpeg", ".png": "image/png"}.get(asset.suffix, "text/plain; charset=utf-8")
                return self.write(asset.read_bytes(), kind)
            if path in TELEMETRY_LAYERS:
                return self.telemetry_layer(path)
        except (OSError, ValueError) as error:
            return self.write({"ok": False, "error": str(error)}, status=503)
        return self.write({"error": "not found"}, status=404)

    # ----------------------------------------------------------------- POST ---
    def do_POST(self):
        if not self.guard_origin():
            return
        path = urlsplit(self.path).path
        try:
            payload = self.body()
        except (ValueError, json.JSONDecodeError) as error:
            return self.write({"ok": False, "error": str(error)}, status=400)
        routes = {
            "/api/w2/switch": self.on_switch,
            "/api/w2/patrol": self.on_patrol,
            "/api/w2/teleop": self.on_teleop,
            "/api/w2/nav": self.on_nav,
            "/api/w2/ai": self.on_ai,
            "/api/w2/stop": self.on_stop,
            "/api/w2/telemetry/config": self.on_telemetry_config,
            "/api/w2/demo/obstacle": self.on_obstacle,
        }
        handler = routes.get(path)
        if handler is None:
            return self.write({"ok": False, "error": "not found"}, status=404)
        if payload.get("run_id") != self.bench.run.name:
            return self.write({"ok": False, "error": "run mismatch"}, status=409)
        try:
            answer = handler(payload)
        except (OSError, ValueError, KeyError, TypeError) as error:
            answer = {"ok": False, "error": f"{type(error).__name__}: {error}"}
        status = 200 if answer.get("ok") else 409
        return self.write(answer, status=status)

    # --------------------------------------------------------------- routes ---
    def on_switch(self, payload):
        return self.bench.switch_target(str(payload.get("target") or ""),
                                        str(payload.get("reason") or "operator"))

    def on_patrol(self, payload):
        op = payload.get("op")
        if op == "preview":
            goals = self.bench.patrol_goals(payload.get("stations"))
            return self.bench.task_preview("PATROL", goals, True, payload)
        if op == "invalidate":
            return self.bench.invalidate_preview("PATROL", payload.get("preview_id"))
        if op == "start":
            return self.bench.task_patrol_start(payload.get("stations"), payload.get("label"), payload=payload)
        if op in ("pause", "resume"):
            return self.bench.patrol_action(op)
        return {"ok": False, "error": f"unknown patrol op {op}"}

    def on_teleop(self, payload):
        op = payload.get("op")
        if op == "claim":
            return self.bench.teleop_claim(str(payload.get("source") or ""),
                                           str(payload.get("client") or ""))
        if op == "keys":
            return self.bench.teleop_keys(payload.get("session"), payload.get("keys"),
                                          payload.get("focused"), payload.get("deadman"),
                                          payload.get("edge"))
        if op == "gamepad":
            return self.bench.teleop_gamepad(payload.get("session"), payload.get("forward", 0.0),
                                             payload.get("left", 0.0), payload.get("buttons"),
                                             payload.get("low"), payload.get("connected"),
                                             payload.get("focused"))
        if op == "release":
            return self.bench.teleop_release(payload.get("session"),
                                             str(payload.get("reason") or "operator"))
        if op == "cancel_navigation":
            with self.bench.manual_lock:
                nav_phase = self.bench.manual_nav["phase"]
            if nav_phase in ("PREVIEW", "NAVIGATING", "CANCELING"):
                return self.bench.manual_cancel("gamepad_x")
            return cancel_navigation(self.bench)
        if op == "usb_heartbeat":
            return usb_heartbeat(self.bench, payload.get("session"))
        return {"ok": False, "error": f"unknown teleop op {op}"}

    def on_nav(self, payload):
        """Manual map-point navigation inside the TELEOP page."""
        op = payload.get("op")
        if op == "preview":
            return self.bench.manual_preview(payload.get("x"), payload.get("y"),
                                             payload.get("yaw"))
        if op == "confirm":
            return self.bench.manual_confirm(payload)
        if op == "cancel":
            return self.bench.manual_cancel(str(payload.get("reason") or "operator"))
        if op == "replace":
            return self.bench.manual_replace(payload.get("x"), payload.get("y"),
                                             payload.get("yaw"))
        if op == "clear":
            return self.bench.manual_cancel("clear")
        return {"ok": False, "error": f"unknown nav op {op}"}

    def on_ai(self, payload):
        op = payload.get("op")
        goals = payload.get("goals") or []
        if op in ("parse", "plan", "region", "random", "order", "catalog"):
            context = self.bench.context_payload()
            return ai_planner().handle_request(
                op, payload, context,
                inventory=read_json(self.bench.run / "inventory.json"),
                cost_matrix=read_json(DATA / "cost_matrix.json", {}),
                map_document=read_json(self.bench.run / "map.json"),
            )
        if op == "preview":
            return self.bench.ai_preview_only(goals, payload.get("return_home", False), payload=payload)
        if op == "start":
            return self.bench.ai_start(goals, payload.get("return_home", False), payload=payload)
        if op == "invalidate":
            return self.bench.invalidate_preview("AI", payload.get("preview_id"))
        if op == "cancel":
            return self.bench.cancel_ai("operator")
        return {"ok": False, "error": f"unknown AI op {op}"}

    def on_stop(self, payload):
        return self.bench.stop()

    def on_telemetry_config(self, payload):
        config = {"mppi_candidates": bool(payload.get("mppi_candidates")),
                  "updated_at": epoch_time()}
        write_json(self.bench.run / "telemetry/config.json", config)
        return {"ok": True, "config": config}

    def on_obstacle(self, payload):
        op = payload.get("op")
        if op not in ("spawn", "remove"):
            return {"ok": False, "error": f"unknown obstacle op {op}"}
        entity = payload.get("entity") or "c6_dynamic_obstacle"
        if entity not in ("c6_dynamic_obstacle", "c6_dynamic_obstacle_2", "c6_dynamic_obstacle_3"):
            return {"ok": False, "error": "invalid obstacle entity"}
        request = {"op": op, "entity": entity,
                   "requested_at": epoch_time()}
        if op == "spawn":
            pose = payload.get("pose_map")
            if not (isinstance(pose, (list, tuple)) and len(pose) == 2):
                return {"ok": False, "error": "pose_map [x, y] required"}
            try:
                x, y = float(pose[0]), float(pose[1])
                yaw = float(payload.get("yaw") or 0.0)
            except (TypeError, ValueError):
                return {"ok": False, "error": "pose_map must be finite numbers"}
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
                return {"ok": False, "error": "pose_map must be finite numbers"}
            if not (-20.0 <= x <= 20.0 and -20.0 <= y <= 20.0):
                return {"ok": False, "error": "pose_map outside map bounds"}
            request["pose_map"] = [round(x, 3), round(y, 3)]
            request["yaw"] = yaw
        write_json(self.bench.run / "control/c6_obstacle_cmd.json", request)
        return {"ok": True, "request": request}

    def log_message(self, *args):
        pass


def main(run_dir):
    run = Path(run_dir).resolve()
    Handler.bench = Workbench(run)
    Thread(target=Handler.bench.teleop_watchdog, name="teleop-watchdog", daemon=True).start()
    Thread(target=Handler.bench.manual_watch, name="manual-nav-watch", daemon=True).start()

    def ticker():
        while True:
            try:
                Handler.bench.snapshot()
            except Exception:      # the page must not kill the sampler
                pass
            from time import sleep
            sleep(0.25)

    Thread(target=ticker, name="snapshot", daemon=True).start()
    with ThreadingHTTPServer(("127.0.0.1", PORT), Handler) as server:
        server.daemon_threads = True
        print(f"W2.67-17-B workbench http://127.0.0.1:{PORT}/ run={run.name}", flush=True)
        server.serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
