"""HTTP forwarder 0.0.0.0:PORT -> 127.0.0.1:TARGET for the C4 workbench.

Same code as modules/navigation_operator/tools/api_proxy.py (read-only reuse):
WSL mirrored networking does not expose loopback to Windows, and the C4 server
checks its Host/Origin against 127.0.0.1:8884.  This forwarder rewrites those
two headers only; it adds no endpoints and keeps no state.
"""
import json
import sys
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LISTEN_PORT = int(sys.argv[1])
TARGET_HOST = sys.argv[2]
TARGET_PORT = int(sys.argv[3])
TARGET = f"http://{TARGET_HOST}:{TARGET_PORT}"
ORIGIN = f"http://{TARGET_HOST}:{TARGET_PORT}"


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def forward(self, method):
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length) if length else None
        headers = {key: value for key, value in self.headers.items()
                   if key.lower() not in {"host", "content-length", "origin", "connection"}}
        headers["Host"] = f"{TARGET_HOST}:{TARGET_PORT}"
        if self.headers.get("Origin"):
            headers["Origin"] = ORIGIN
        request = urllib.request.Request(TARGET + self.path, data=body, headers=headers, method=method)
        etag = None
        try:
            with urllib.request.urlopen(request, timeout=30) as response:
                data = response.read()
                status = response.status
                kind = response.headers.get("Content-Type", "application/octet-stream")
                etag = response.headers.get("ETag")
        except urllib.error.HTTPError as error:
            data, status = error.read(), error.code
            kind = error.headers.get("Content-Type", "application/json")
            etag = error.headers.get("ETag")
        except Exception as error:  # noqa: BLE001 - upstream failure is returned as 502
            data = json.dumps({"error": f"{type(error).__name__}: {error}"}).encode()
            status, kind = 502, "application/json"
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        if etag:
            # The C6 page checks conditional GET on /api/w2/telemetry/map
            # (map_etag_304); the gateway computes the ETag, so it must pass
            # through this forwarder unchanged.
            self.send_header("ETag", etag)
        self.end_headers()
        try:
            self.wfile.write(data)
        except OSError:
            pass

    def do_GET(self):
        self.forward("GET")

    def do_POST(self):
        self.forward("POST")

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    ThreadingHTTPServer(("0.0.0.0", LISTEN_PORT), Handler).serve_forever()
