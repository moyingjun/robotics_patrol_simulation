"""Expose the isolated console on loopback and bridge only structured model requests."""
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import socket
import socketserver
import subprocess
import sys
import tempfile
from threading import Thread

from runtime09 import HERE, MODEL_KEYS, PORT
from model09 import interpret


class ModelHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(16)
        try:
            payload = json.loads(self.rfile.readline(4096))
            output = interpret(payload["instruction"])
        except (OSError, ValueError, KeyError, TypeError):
            output = {"ok": False, "reason": "invalid_model_request"}
        self.wfile.write(json.dumps(output, ensure_ascii=False).encode("utf-8") + b"\n")


class LocalConnection(HTTPConnection):
    def __init__(self, path):
        super().__init__(f"127.0.0.1:{PORT}", timeout=55)
        self.path = str(path)

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(self.timeout)
        self.sock.connect(self.path)


def web_handler(path):
    class Web(BaseHTTPRequestHandler):
        def do_GET(self):
            self.forward()

        def do_POST(self):
            if not self.path.startswith("/api/mission/"):
                return self.send_error(403)
            self.forward()

        def forward(self):
            origin = f"http://127.0.0.1:{PORT}"
            if self.headers.get("Host") != f"127.0.0.1:{PORT}":
                return self.send_error(403)
            if self.command == "POST" and self.headers.get("Origin") != origin:
                return self.send_error(403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 <= size <= 8192:
                    return self.send_error(413)
                outbound = {"Host": f"127.0.0.1:{PORT}"}
                for name in ("Origin", "Content-Type"):
                    if name in self.headers:
                        outbound[name] = self.headers[name]
                with_payload = self.rfile.read(size) if size else None
                conn = LocalConnection(path)
                try:
                    conn.request(self.command, self.path, body=with_payload, headers=outbound)
                    remote = conn.getresponse()
                    data = remote.read()
                    self.send_response(remote.status)
                    for name in ("Content-Type", "Content-Security-Policy", "Cache-Control"):
                        if remote.getheader(name):
                            self.send_header(name, remote.getheader(name))
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                finally:
                    conn.close()
            except (OSError, ValueError):
                self.send_error(503, "isolated runtime starting or stopped")
    return Web


def main():
    (HERE / "raw").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="w26709-") as tmp:
        socket_dir = Path(tmp)
        with socketserver.ThreadingUnixStreamServer(str(socket_dir / "model.sock"), ModelHandler) as model:
            model.daemon_threads = True
            Thread(target=model.serve_forever, daemon=True).start()
            env = {k: v for k, v in os.environ.items() if k not in MODEL_KEYS}
            env.pop("WSLENV", None)
            env["W09_SOCKET_DIR"] = tmp
            env["W09_OUTER_NET"] = os.readlink("/proc/self/ns/net")
            command = ["unshare", "-Urnm", "--propagation", "private", "bash", str(HERE / "isolated.sh")]
            with ThreadingHTTPServer(("127.0.0.1", PORT), web_handler(socket_dir / "web.sock")) as front:
                with (HERE / "raw/isolated-runtime.log").open("ab") as log:
                    child = subprocess.Popen(command, cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT)
                    front.timeout = .5
                    def interrupt(*_):
                        raise KeyboardInterrupt
                    signal.signal(signal.SIGTERM, interrupt)
                    try:
                        print(f"Mission console http://127.0.0.1:{PORT}/", flush=True)
                        while child.poll() is None:
                            front.handle_request()
                    except KeyboardInterrupt:
                        child.send_signal(signal.SIGINT)
                        child.wait(timeout=55)
                    return child.returncode


if __name__ == "__main__":
    sys.exit(main())
