#!/usr/bin/env python3
"""Minimal Chrome DevTools Protocol client for offline UI verification.

No third-party browser automation dependency is installed in this workspace;
this file uses the already-installed ``websocket-client`` package and the
system Chrome executable.  It only drives a local headless browser against the
offline mock server.
"""

from __future__ import annotations

import base64
import json
import math
import os
import socket
import subprocess
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

import websocket


class CdpError(RuntimeError):
    def __init__(self, payload):
        super().__init__(json.dumps(payload, ensure_ascii=False))
        self.payload = payload


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_http(url: str, timeout: float = 15.0) -> None:
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1) as response:
                response.read()
                return
        except (urllib.error.URLError, ConnectionError, TimeoutError) as exc:
            last = exc
            time.sleep(0.1)
    raise TimeoutError(f"timed out waiting for {url}: {last}")


class Chrome:
    def __init__(self, chrome_path: str, window_size: tuple[int, int] = (1440, 1100)):
        self.port = free_port()
        self.profile = Path(tempfile.mkdtemp(prefix="w26715_chrome_"))
        self.log = self.profile / "chrome.log"
        # Headless stays the default so every existing acceptance driver keeps
        # its exact behaviour.  Physical gamepads are only exposed by a normal
        # Chrome window, so the manual gamepad probe opts out explicitly.
        headless = os.environ.get("C6_CHROME_HEADLESS", "1").lower() not in ("0", "false", "no")
        args = [chrome_path]
        if headless:
            args.append("--headless=new")
        args += [
            f"--remote-debugging-port={self.port}",
            f"--user-data-dir={self.profile}",
            "--remote-allow-origins=*",
            "--no-first-run",
            "--no-default-browser-check",
            "--disable-gpu",
            "--no-sandbox",
            "--disable-dev-shm-usage",
            "--disable-background-timer-throttling",
            "--disable-renderer-backgrounding",
            "--disable-backgrounding-occluded-windows",
            "--hide-scrollbars",
            "--force-device-scale-factor=1",
            f"--window-size={window_size[0]},{window_size[1]}",
            "about:blank",
        ]
        self.proc = subprocess.Popen(
            args,
            stdout=subprocess.DEVNULL,
            stderr=open(self.log, "w", encoding="utf-8"),
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        wait_http(f"http://127.0.0.1:{self.port}/json/version", timeout=20)

    def page_ws(self) -> str:
        with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/json/list", timeout=5) as response:
            pages = json.load(response)
        for page in pages:
            if page.get("type") == "page":
                return page["webSocketDebuggerUrl"]
        target = urllib.parse.quote("about:blank", safe="")
        request = urllib.request.Request(
            f"http://127.0.0.1:{self.port}/json/new?{target}", method="PUT"
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            return json.load(response)["webSocketDebuggerUrl"]

    def close(self) -> None:
        try:
            self.proc.terminate()
            self.proc.wait(timeout=8)
        except Exception:
            try:
                self.proc.kill()
            except Exception:
                pass
        import shutil
        shutil.rmtree(self.profile, ignore_errors=True)


class CDP:
    def __init__(self, ws_url: str):
        self.ws = websocket.create_connection(ws_url, timeout=20, suppress_origin=True)
        self.next_id = 1
        self.events: list[dict] = []

    def send(self, method: str, params: dict | None = None, timeout: float = 30.0) -> dict:
        request_id = self.next_id
        self.next_id += 1
        self.ws.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"CDP timeout for {method}")
            self.ws.settimeout(remaining)
            raw = self.ws.recv()
            message = json.loads(raw)
            if message.get("id") == request_id:
                if "error" in message:
                    raise CdpError({"method": method, **message["error"]})
                return message.get("result", {})
            self.events.append(message)

    def evaluate(self, expression: str, *, await_promise: bool = False, timeout: float = 30.0):
        result = self.send(
            "Runtime.evaluate",
            {
                "expression": expression,
                "returnByValue": True,
                "awaitPromise": await_promise,
                "userGesture": True,
                "timeout": int(timeout * 1000),
            },
            timeout=timeout,
        )
        if result.get("exceptionDetails"):
            details = result["exceptionDetails"]
            text = details.get("text", "Runtime.evaluate exception")
            exception = details.get("exception", {})
            description = exception.get("description")
            raise RuntimeError(f"{text}: {description}" if description else text)
        remote = result.get("result", {})
        if remote.get("subtype") == "error":
            raise RuntimeError(remote.get("description", "JavaScript error"))
        return remote.get("value")

    def wait_for(self, expression: str, timeout: float = 10.0, interval: float = 0.1, label: str = ""):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            try:
                value = self.evaluate(expression)
                if value:
                    return value
            except Exception as exc:  # page may be navigating
                last = exc
            time.sleep(interval)
        suffix = f" ({label})" if label else ""
        raise TimeoutError(f"condition not met within {timeout}s{suffix}: {expression}; last={last}")

    def navigate(self, url: str, timeout: float = 20.0) -> None:
        self.send("Page.navigate", {"url": url})
        self.wait_for("document.readyState === 'complete'", timeout=timeout, label="page load")

    def reload(self, timeout: float = 20.0) -> None:
        self.send("Page.reload", {"ignoreCache": True})
        self.wait_for("document.readyState === 'complete'", timeout=timeout, label="reload")

    def screenshot(self, path: Path, *, full_page: bool = True) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        if full_page:
            metrics = self.send("Page.getLayoutMetrics")
            size = metrics.get("cssContentSize") or metrics.get("contentSize") or {}
            width = max(320, math.ceil(size.get("width", 1440)))
            height = max(320, math.ceil(size.get("height", 1100)))
            result = self.send("Page.captureScreenshot", {
                "format": "png",
                "captureBeyondViewport": True,
                "fromSurface": True,
                "clip": {"x": 0, "y": 0, "width": width, "height": height, "scale": 1},
            }, timeout=60)
        else:
            result = self.send("Page.captureScreenshot", {"format": "png", "fromSurface": True}, timeout=60)
        path.write_bytes(base64.b64decode(result["data"]))

    def mouse_click(self, x: float, y: float) -> None:
        self.send("Input.dispatchMouseEvent", {
            "type": "mousePressed", "x": x, "y": y, "button": "left", "buttons": 1, "clickCount": 1,
        })
        self.send("Input.dispatchMouseEvent", {
            "type": "mouseReleased", "x": x, "y": y, "button": "left", "buttons": 0, "clickCount": 1,
        })

    def mouse_drag(self, x1: float, y1: float, x2: float, y2: float, steps: int = 4) -> None:
        self.send("Input.dispatchMouseEvent", {
            "type": "mousePressed", "x": x1, "y": y1, "button": "left", "buttons": 1, "clickCount": 1,
        })
        for index in range(1, steps + 1):
            x = x1 + (x2 - x1) * index / steps
            y = y1 + (y2 - y1) * index / steps
            self.send("Input.dispatchMouseEvent", {
                "type": "mouseMoved", "x": x, "y": y, "button": "left", "buttons": 1,
            })
            time.sleep(0.03)
        self.send("Input.dispatchMouseEvent", {
            "type": "mouseReleased", "x": x2, "y": y2, "button": "left", "buttons": 0, "clickCount": 1,
        })

    def close(self) -> None:
        try:
            self.ws.close()
        except Exception:
            pass
