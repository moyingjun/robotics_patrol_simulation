#!/usr/bin/env python3
"""W2.66 map/operator gateway.

This process is a **consumer** of the real ``nav_msgs/OccupancyGrid`` on
``/map``.  It never creates a publisher, never creates a ``/map`` publisher and
never writes navigation state.  Every HTTP map response is rendered from the
latest real grid using :mod:`w266_map_contract`; a PNG is display-only and is
not a navigation truth source.

HTTP endpoints (the operator frontend uses only these):

* ``GET  /api/health``                 gateway + map readiness
* ``GET  /api/state``                  supervisor state, map metadata, robot pose
* ``GET  /api/map/meta``               current ``OccupancyGrid`` metadata
* ``GET  /api/map.png?v=<map_id>``     RGB PNG rendered from that grid
* ``GET  /api/operator/result``        last operator request result
* ``POST /api/operator/ack_degraded``  queue an explicit DEGRADED ack
* ``POST /api/operator/reset_fault``   queue an explicit FAULT reset request
* ``POST /api/operator/stop``          latch and verify STOP for the current run
* ``POST /api/operator/stop_probe``    one-shot acceptance target when enabled

ACK and reset queue requests for the supervisor health gate. STOP uses a
separate run-scoped journal and a worker that observes the ROS and Gazebo
stack before scoped teardown.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import math
import os
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Sequence
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
from w266_stop_control import StopControl, read_state
from w26705_live_api import clean_telemetry, supervisor_age, ui_asset

WEB_DIR = ROOT / "web"
SCHEMA = "w266-map-gateway/1"
DEFAULT_PORT = 8848
DEFAULT_STALE_AFTER_S = 12.0
CONTROL_ACTIONS = {
    "ack_degraded": "ack_degraded.json",
    "reset_fault": "reset_fault.json",
}

sys.path.insert(0, str(ROOT / "src"))

import w266_map_contract as contract  # noqa: E402


class GatewayError(RuntimeError):
    """Base error for the gateway."""


class NoMapError(GatewayError):
    """No real OccupancyGrid has been received yet."""


class ApiError(GatewayError):
    """An HTTP request that must be rejected."""

    def __init__(self, status: int, code: str, message: str) -> None:
        super().__init__(message)
        self.status = status
        self.code = code


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def read_json(path: str | Path, default: Any = None) -> Any:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def json_bytes(payload: dict[str, Any]) -> bytes:
    return (json.dumps(payload, indent=2, ensure_ascii=False) + "\n").encode("utf-8")


@dataclass(frozen=True)
class MapFrame:
    """One immutable snapshot of the real OccupancyGrid."""

    info: contract.MapInfo
    data: tuple[int, ...]
    map_id: str
    received_monotonic: float
    received_utc: str
    update_count: int

    def meta(self, now_monotonic: float | None = None, stale_after_s: float = DEFAULT_STALE_AFTER_S) -> dict[str, Any]:
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        age = max(0.0, now - self.received_monotonic)
        payload = contract.make_meta_json(self.info, self.data)
        payload.update(
            {
                "schema": SCHEMA,
                "source": "nav_msgs/OccupancyGrid",
                "navigation_truth": "nav_msgs/OccupancyGrid",
                "png_role": "display_only",
                "received_utc": self.received_utc,
                "age_s": round(age, 3),
                "stale": age >= stale_after_s,
                "update_count": self.update_count,
                "png_url": f"/api/map.png?v={self.map_id}",
            }
        )
        return payload


class MapStore:
    """Thread-safe latest-map store; subscriber-side only."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._frame: MapFrame | None = None
        self._png_cache: dict[str, bytes] = {}
        self._count = 0

    def ingest(
        self,
        info: contract.MapInfo,
        data: Sequence[int],
        *,
        now_monotonic: float | None = None,
        received_utc: str | None = None,
    ) -> MapFrame:
        cleaned = contract.validate_occupancy_data(info, data)
        map_id = contract.compute_map_id(info, cleaned)
        frame = MapFrame(
            info=info,
            data=cleaned,
            map_id=map_id,
            received_monotonic=time.monotonic() if now_monotonic is None else float(now_monotonic),
            received_utc=received_utc or utc_now(),
            update_count=self._count + 1,
        )
        with self._lock:
            self._count += 1
            frame = MapFrame(
                info=frame.info,
                data=frame.data,
                map_id=frame.map_id,
                received_monotonic=frame.received_monotonic,
                received_utc=frame.received_utc,
                update_count=self._count,
            )
            self._frame = frame
            if len(self._png_cache) > 4:
                self._png_cache.clear()
        return frame

    def current(self) -> MapFrame | None:
        with self._lock:
            return self._frame

    def meta(self, now_monotonic: float | None = None) -> dict[str, Any]:
        frame = self.current()
        if frame is None:
            raise NoMapError("no OccupancyGrid received on /map")
        return frame.meta(now_monotonic)

    def png_bytes(self) -> bytes:
        frame = self.current()
        if frame is None:
            raise NoMapError("no OccupancyGrid received on /map")
        with self._lock:
            cached = self._png_cache.get(frame.map_id)
        if cached is not None:
            return cached
        png = contract.render_png_bytes(frame.info, frame.data)
        with self._lock:
            if self._frame is not None and self._frame.map_id == frame.map_id:
                self._png_cache[frame.map_id] = png
        return png


@dataclass(frozen=True)
class RobotPose:
    ok: bool
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    updated_monotonic: float = 0.0
    updated_utc: str = ""

    def to_dict(self, now_monotonic: float | None = None) -> dict[str, Any]:
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        return {
            "ok": self.ok,
            "frame_id": "map",
            "base_frame_id": "base_footprint",
            "x": self.x,
            "y": self.y,
            "yaw": self.yaw,
            "age_s": round(max(0.0, now - self.updated_monotonic), 3) if self.updated_monotonic else None,
            "updated_utc": self.updated_utc,
        }


class PoseStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pose = RobotPose(ok=False)

    def update(self, x: float, y: float, yaw: float, now_monotonic: float | None = None) -> RobotPose:
        pose = RobotPose(
            ok=True,
            x=float(x),
            y=float(y),
            yaw=float(yaw),
            updated_monotonic=time.monotonic() if now_monotonic is None else float(now_monotonic),
            updated_utc=utc_now(),
        )
        with self._lock:
            self._pose = pose
        return pose

    def clear(self) -> None:
        with self._lock:
            self._pose = RobotPose(ok=False)

    def current(self) -> RobotPose:
        with self._lock:
            return self._pose


def parse_operator_request(payload: Any, expected_action: str) -> dict[str, Any]:
    """Validate an operator request; never trust a bare UI click.

    The request must be a JSON object with ``operator: true`` and the exact
    action name.  A missing/False operator flag is a 403, not a silent no-op.
    """
    if not isinstance(payload, dict):
        raise ApiError(400, "invalid_json", "request body must be a JSON object")
    if payload.get("operator") is not True:
        raise ApiError(403, "operator_required", "operator=true is required")
    action = payload.get("action")
    if action != expected_action:
        raise ApiError(400, "wrong_action", f"action must be {expected_action!r}")
    note = payload.get("note", "")
    if note is not None and not isinstance(note, str):
        raise ApiError(400, "invalid_note", "note must be a string")
    return {
        "operator": True,
        "action": expected_action,
        "note": (note or "")[:500],
    }


def write_control_request(
    run_dir: str | Path,
    action: str,
    request: dict[str, Any],
    *,
    request_id: str | None = None,
    requested_utc: str | None = None,
) -> dict[str, Any]:
    """Atomically queue an operator request; no supervisor state is written."""
    if action not in CONTROL_ACTIONS:
        raise ApiError(404, "unknown_action", f"unknown operator action {action!r}")
    control = Path(run_dir) / "control"
    control.mkdir(parents=True, exist_ok=True)
    request_id = request_id or uuid.uuid4().hex
    payload = {
        "operator": True,
        "action": action,
        "request_id": request_id,
        "requested_utc": requested_utc or utc_now(),
        "note": request.get("note", ""),
    }
    target = control / CONTROL_ACTIONS[action]
    temp = target.with_name(f".{target.name}.{request_id}.tmp")
    temp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(temp, target)
    return payload


def map_meta_payload(
    store: MapStore,
    now_monotonic: float | None = None,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
) -> dict[str, Any]:
    frame = store.current()
    if frame is None:
        raise ApiError(503, "no_map", "no OccupancyGrid received on /map")
    return frame.meta(now_monotonic, stale_after_s)


def collect_state(
    run_dir: str | Path,
    store: MapStore,
    pose: PoseStore,
    now_monotonic: float | None = None,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
) -> dict[str, Any]:
    run = Path(run_dir)
    supervisor = read_json(run / "supervisor_state.json", None)
    if not isinstance(supervisor, dict):
        supervisor = {
            "state": "UNKNOWN",
            "reason": "supervisor_state_missing",
            "navigation_open": False,
        }
    run_meta = read_json(run / "run_meta.json", {})
    if not isinstance(run_meta, dict):
        run_meta = {}
    operation = read_json(run / "control" / "operator_result.json", None)
    if not isinstance(operation, dict):
        operation = None
    frame = store.current()
    map_payload = None
    if frame is not None:
        map_payload = frame.meta(now_monotonic, stale_after_s)
    return {
        "schema": SCHEMA,
        "ok": True,
        "service": "w266_map_gateway",
        "run_id": run_meta.get("run_id"),
        "run_state": run_meta.get("state"),
        "supervisor": supervisor,
        "map": map_payload,
        "robot": pose.current().to_dict(now_monotonic),
        "operation_result": operation,
        "navigation_truth": "nav_msgs/OccupancyGrid",
        "png_role": "display_only",
    }


def _content_type(path: Path) -> str:
    return {
        ".html": "text/html; charset=utf-8",
        ".js": "application/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8",
        ".png": "image/png",
    }.get(path.suffix.lower(), "application/octet-stream")


def make_handler(
    store: MapStore,
    run_dir: str | Path,
    pose: PoseStore | None = None,
    *,
    web_dir: str | Path = WEB_DIR,
    clock: Callable[[], float] = time.monotonic,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
    stop_control: StopControl | None = None,
    acceptance_probe: bool = False,
) -> type[BaseHTTPRequestHandler]:
    """Build an HTTP handler class; pure standard library, testable."""
    pose_store = pose or PoseStore()
    web_root = Path(web_dir)
    probe_started = False

    def current_run(request_run_id):
        meta = read_json(Path(run_dir) / "run_meta.json", {})
        if not isinstance(meta, dict) or not meta.get("run_id"):
            raise ApiError(409, "run_not_ready", "no identified online run")
        if request_run_id != meta["run_id"]:
            raise ApiError(409, "run_mismatch", "reload the operator page")
        return meta

    def start_probe():
        nonlocal probe_started
        if not acceptance_probe or probe_started:
            raise ApiError(409, "probe_disabled", "the one-shot acceptance probe is unavailable")
        state = collect_state(run_dir, store, pose_store, clock(), stale_after_s)
        frame = store.current()
        robot = state["robot"]
        supervisor = state["supervisor"]
        if (state["run_state"] != "READY" or not supervisor.get("navigation_open")
                or supervisor.get("telemetry", {}).get("active_goal") is not False
                or frame is None or frame.meta(clock(), stale_after_s)["stale"]
                or not robot["ok"] or robot["age_s"] is None or robot["age_s"] > 1):
            raise ApiError(409, "probe_not_ready", "READY, fresh map and fresh TF required")
        # A4 O-14 proven fixed target. No user-supplied coordinates or retries.
        goal = contract.validate_goal(frame.info, frame.data, 1.2, 0.0, 0.0,
                                      robot_xy=(robot["x"], robot["y"]))
        if not goal.ok:
            raise ApiError(422, "probe_goal_invalid", goal.reason)
        if store.current() is not frame:
            raise ApiError(409, "map_changed", "map changed during probe validation")
        root = Path(run_dir)
        with (root / "logs" / "stop_probe_nav2.log").open("ab") as log:
            subprocess.Popen(
                [sys.executable, "-B", str(ROOT / "tools" / "w266_send_goal.py"),
                 "--x", "1.2", "--y", "0", "--yaw", "0", "--timeout", "35",
                 "--server-timeout", "3", "--send-timeout", "3",
                 "--run-dir", str(root), "--result-json", str(root / "stop_probe_goal.json")],
                stdout=log, stderr=subprocess.STDOUT,
            )
        probe_started = True


    class Handler(BaseHTTPRequestHandler):
        server_version = "W266MapGateway/1"
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args: Any) -> None:
            sys.stderr.write(
                "%s - - [%s] %s\n"
                % (self.address_string(), self.log_date_time_string(), fmt % args)
            )

        def _send(self, status: int, body: bytes, content_type: str, extra: dict[str, str] | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for key, value in (extra or {}).items():
                self.send_header(key, value)
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(body)

        def _json(self, status: int, payload: dict[str, Any], extra: dict[str, str] | None = None) -> None:
            self._send(status, json_bytes(payload), "application/json; charset=utf-8", extra)

        def do_HEAD(self) -> None:
            self.do_GET()

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            try:
                if path == "/api/health":
                    frame = store.current()
                    self._json(
                        200,
                        {
                            "ok": True,
                            "schema": SCHEMA,
                            "service": "w266_map_gateway",
                            "map_ready": frame is not None,
                            "map_id": frame.map_id if frame else None,
                            "navigation_truth": "nav_msgs/OccupancyGrid",
                            "png_role": "display_only",
                        },
                    )
                    return
                if path == "/api/map/meta":
                    self._json(200, map_meta_payload(store, clock(), stale_after_s))
                    return
                if path == "/api/map/grid":
                    frame = store.current()
                    if frame is None:
                        raise ApiError(503, "no_map", "no OccupancyGrid received on /map")
                    meta = frame.meta(clock(), stale_after_s)
                    requested = parse_qs(parsed.query).get("v", [None])[0]
                    if requested and requested != frame.map_id:
                        raise ApiError(409, "map_version_mismatch", "refresh state before requesting the grid")
                    if meta["stale"]:
                        raise ApiError(503, "map_stale", "the latest OccupancyGrid is stale")
                    run_meta = read_json(Path(run_dir) / "run_meta.json", {})
                    self._json(200, {**meta, "run_id": run_meta.get("run_id"),
                                    "data": list(frame.data)})
                    return
                if path == "/api/map.png":
                    try:
                        png = store.png_bytes()
                        frame = store.current()
                    except NoMapError as exc:
                        raise ApiError(503, "no_map", str(exc))
                    requested = parse_qs(parsed.query).get("v", [None])[0]
                    etag = f'"{frame.map_id if frame else ""}"'
                    if self.headers.get("If-None-Match") == etag:
                        self._send(304, b"", "image/png", {"ETag": etag})
                        return
                    extra = {"ETag": etag}
                    if frame is not None:
                        extra["X-W266-Map-Id"] = frame.map_id
                        extra["X-W266-Map-Source"] = "OccupancyGrid"
                    if requested and frame is not None and requested != frame.map_id:
                        extra["X-W266-Requested-Version"] = requested
                    self._send(200, png, "image/png", extra)
                    return
                if path == "/api/state":
                    state = collect_state(run_dir, store, pose_store, clock(), stale_after_s)
                    stop = stop_control.snapshot() if stop_control else read_state(run_dir)
                    if stop:
                        state["supervisor"] = {**state["supervisor"], "navigation_open": False}
                    state["supervisor_age_s"] = supervisor_age(
                        state["supervisor"].get("generated_utc")
                    )
                    state["supervisor"] = clean_telemetry(state["supervisor"])
                    if stop and stop.get("request_id") and stop.get("run_id") == state["run_id"]:
                        try:
                            progress = read_json(run_dir / "control" / "stop_progress.json", None)
                        except (OSError, ValueError):
                            progress = None
                        if (isinstance(progress, dict) and progress.get("run_id") == stop["run_id"]
                                and progress.get("request_id") == stop["request_id"]):
                            stop = {**stop, "progress": progress}
                    state["stop"] = stop
                    state["acceptance_probe_available"] = (
                        acceptance_probe and not probe_started and not stop
                        and state["run_state"] == "READY"
                    )
                    state["stop_available"] = stop_control is not None and state["run_state"] == "READY"
                    self._json(200, state)
                    return
                if path == "/api/operator/result":
                    result = read_json(Path(run_dir) / "control" / "operator_result.json", None)
                    self._json(200, {"ok": True, "result": result})
                    return
                candidate_asset = ui_asset(path)
                if path in ("/live", "/mock"):
                    self._send(303, b"", "text/plain", {"Location": path + "/"})
                    return
                if candidate_asset is not None:
                    target = candidate_asset
                elif path in ("/", "/index.html", "/operator.html"):
                    target = web_root / "operator.html"
                elif path in ("/operator.js", "/operator.css"):
                    target = web_root / path.lstrip("/")
                else:
                    raise ApiError(404, "not_found", f"no route {path!r}")
                if not target.is_file():
                    raise ApiError(404, "missing_asset", f"missing {target.name}")
                self._send(200, target.read_bytes(), _content_type(target))
            except ApiError as exc:
                self._json(exc.status, {"ok": False, "error": exc.code, "detail": str(exc)})
            except Exception as exc:  # never leak a stack trace to the browser
                self._json(500, {"ok": False, "error": "internal_error", "detail": str(exc)})

        def require_local_operator(self) -> None:
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            try:
                hostname = urlparse("//" + host).hostname
                local_peer = ipaddress.ip_address(self.client_address[0]).is_loopback
            except ValueError:
                local_peer = False
                hostname = None
            if (not local_peer or hostname not in {"127.0.0.1", "localhost", "::1"}
                    or origin != f"http://{host}"):
                raise ApiError(403, "local_origin_required", "use the local operator page")
            if self.headers.get_content_type() != "application/json":
                raise ApiError(415, "json_required", "application/json required")

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            action_by_path = {
                "/api/operator/ack_degraded": "ack_degraded",
                "/api/operator/reset_fault": "reset_fault",
                "/api/operator/stop": "stop",
                "/api/operator/stop_probe": "stop_probe",
            }
            action = action_by_path.get(parsed.path)
            try:
                if action is None:
                    raise ApiError(404, "not_found", f"no POST route {parsed.path!r}")
                length = int(self.headers.get("Content-Length", "0") or "0")
                if length <= 0 or length > 8192:
                    raise ApiError(400, "invalid_length", "body must be 1..8192 bytes")
                raw = self.rfile.read(length)
                try:
                    payload = json.loads(raw.decode("utf-8"))
                except (UnicodeDecodeError, ValueError):
                    raise ApiError(400, "invalid_json", "body is not UTF-8 JSON")
                request = parse_operator_request(payload, action)
                if action in {"stop", "stop_probe"}:
                    self.require_local_operator()
                    if stop_control is None:
                        raise ApiError(503, "stop_unavailable", "no live stop worker")
                    meta = current_run(payload.get("run_id"))
                    if meta.get("state") != "READY" and not stop_control.snapshot():
                        raise ApiError(409, "run_not_ready", "online run is not READY")
                    if action == "stop":
                        with submission_lock(run_dir):
                            state = stop_control.request(meta["run_id"])
                        self._json(202, {"accepted": True, "stop": state})
                        return
                    with stop_control.lock:
                        if stop_control.latched:
                            raise ApiError(409, "stop_latched", "this run is stopped or stopping")
                        start_probe()
                    self._json(202, {"accepted": True, "action": action})
                    return
                if stop_control is not None:
                    with stop_control.lock:
                        if stop_control.latched:
                            raise ApiError(409, "stop_latched", "start a new run after teardown")
                        queued = write_control_request(run_dir, action, request)
                else:
                    if read_state(run_dir):
                        raise ApiError(409, "stop_latched", "start a new run after teardown")
                    queued = write_control_request(run_dir, action, request)
                self._json(
                    202,
                    {
                        "ok": True,
                        "accepted": True,
                        "action": action,
                        "request_id": queued["request_id"],
                        "note": "queued; the supervisor performs its own health gate",
                        "navigation_changed": False,
                    },
                )
            except ApiError as exc:
                self._json(exc.status, {"ok": False, "error": exc.code, "detail": str(exc)})
            except Exception as exc:
                self._json(500, {"ok": False, "error": "internal_error", "detail": str(exc)})

    return Handler


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise ValueError("invalid quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _map_info_from_msg(msg: Any) -> contract.MapInfo:
    origin = msg.info.origin
    yaw = _yaw_from_quaternion(
        origin.orientation.x,
        origin.orientation.y,
        origin.orientation.z,
        origin.orientation.w,
    )
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    return contract.MapInfo(
        width=int(msg.info.width),
        height=int(msg.info.height),
        resolution=float(msg.info.resolution),
        origin_x=float(origin.position.x),
        origin_y=float(origin.position.y),
        origin_yaw=float(yaw),
        frame_id=str(msg.header.frame_id),
        stamp_ns=stamp_ns,
    )


from stop_submission import submission_lock


def execute_operator_stop(run_dir):
    result = subprocess.run(
        [sys.executable, "-B", str(ROOT / "tools" / "w266_stop_stack.py"),
         "--run-dir", str(run_dir), "--cancel-goal", "--keep-gateway"],
        capture_output=True, encoding="utf-8", errors="replace", timeout=82,
    )
    log = Path(run_dir) / "logs" / "stop_worker.log"
    log.write_text(f"exit={result.returncode}\n{result.stdout}\n{result.stderr}", encoding="utf-8")
    payload = json.loads(result.stdout)
    if payload.get("cancel") is None:
        payload["cancel"] = {"ok": False, "error": payload.get("error", "cancel_evidence_missing")}
    if result.returncode and payload.get("ok"):
        raise RuntimeError(f"stop helper returned inconsistent exit {result.returncode}")
    return payload


def run_gateway(args: argparse.Namespace) -> int:  # pragma: no cover - live ROS path
    try:
        import rclpy
        from nav_msgs.msg import OccupancyGrid
        from rclpy.executors import ExternalShutdownException
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
    except Exception as exc:
        print(json.dumps({"ok": False, "error": f"ROS import failed: {exc}"}))
        return 2

    run_dir = Path(args.run_dir).resolve()
    run_dir.mkdir(parents=True, exist_ok=True)
    store = MapStore()
    pose = PoseStore()
    server: ThreadingHTTPServer | None = None
    node = None
    try:
        rclpy.init()
        node = Node("w266_map_gateway")
        node.set_parameters([Parameter("use_sim_time", value=True)])
        buffer = Buffer()
        TransformListener(buffer, node)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        def on_map(msg: Any) -> None:
            try:
                info = _map_info_from_msg(msg)
                store.ingest(info, tuple(int(value) for value in msg.data))
            except Exception as exc:
                node.get_logger().warn(f"ignored invalid /map: {exc}")

        node.create_subscription(OccupancyGrid, "/map", on_map, qos)
        stop_control = StopControl(run_dir, lambda: execute_operator_stop(run_dir))
        server = ThreadingHTTPServer(
            (args.bind, int(args.port)),
            make_handler(
                store, run_dir, pose, stale_after_s=float(args.stale_after),
                stop_control=stop_control,
                acceptance_probe=os.environ.get("W266_A41_STOP_TEST") == "1",
            ),
        )
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        thread.start()
        write_state = {
            "schema": SCHEMA,
            "service": "w266_map_gateway",
            "port": int(args.port),
            "bind": args.bind,
            "started_utc": utc_now(),
            "navigation_truth": "nav_msgs/OccupancyGrid",
            "publishes_map": False,
        }
        (run_dir / "gateway_state.json").write_text(
            json.dumps(write_state, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        node.get_logger().info(f"gateway listening on {args.bind}:{args.port}")
        pose_tick = 0.0
        last_tf_stamp_ns = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now - pose_tick >= 0.2:
                pose_tick = now
                try:
                    transform = buffer.lookup_transform("map", "base_footprint", Time())
                    stamp = transform.header.stamp
                    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                    sim_ns = node.get_clock().now().nanoseconds
                    if stamp_ns <= 0 or sim_ns <= 0 or abs(sim_ns - stamp_ns) > 1_000_000_000:
                        pose.clear()
                        continue
                    if last_tf_stamp_ns is not None and stamp_ns <= last_tf_stamp_ns:
                        if stamp_ns < last_tf_stamp_ns:
                            pose.clear()
                            last_tf_stamp_ns = stamp_ns
                        continue
                    translation = transform.transform.translation
                    rotation = transform.transform.rotation
                    pose.update(
                        translation.x,
                        translation.y,
                        _yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
                        now,
                    )
                    last_tf_stamp_ns = stamp_ns
                except Exception:
                    pose.clear()
        return 0
    except KeyboardInterrupt:
        return 0
    except ExternalShutdownException:
        return 0
    except OSError as exc:
        print(json.dumps({"ok": False, "error": f"gateway bind failed: {exc}"}))
        return 2
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        if node is not None:
            node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--stale-after", type=float, default=DEFAULT_STALE_AFTER_S)
    args = parser.parse_args(argv)
    if not (1 <= int(args.port) <= 65535):
        parser.error("--port must be in 1..65535")
    return run_gateway(args)


if __name__ == "__main__":
    sys.exit(main())
