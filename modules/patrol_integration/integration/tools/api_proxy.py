"""Loopback-only browser forwarder for the B workbench in mirrored WSL.

Validate the browser's Host/Origin before translating them to the private
backend origin. The proxy cannot admit another website's control request.
"""
import ipaddress
import json
import sys
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

SAFE_HEADERS = ("ETag", "Content-Security-Policy", "X-Content-Type-Options")
MAX_BODY = 65536


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    target_host = "127.0.0.1"
    target_port = 8910

    def respond(self, data, status, kind="application/json", headers=None):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for key in SAFE_HEADERS:
            if headers and headers.get(key):
                self.send_header(key, headers[key])
        self.end_headers()
        try:
            self.wfile.write(data)
        except OSError:
            pass

    def reject(self, message, status=403):
        # Close rejected bodies rather than interpreting their unread bytes
        # as a subsequent request on an HTTP/1.1 connection.
        self.close_connection = True
        self.respond(json.dumps({"ok": False, "error": message}).encode(), status)

    def request_valid(self, method):
        try:
            address = ipaddress.ip_address(self.client_address[0])
            local = address.is_loopback or bool(getattr(address, "ipv4_mapped", None)
                                                and address.ipv4_mapped.is_loopback)
        except ValueError:
            local = False
        host = self.headers.get("Host")
        port = self.server.server_port
        if not local or host not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            self.reject("host or client rejected")
            return False
        origin = self.headers.get("Origin")
        if (method == "POST" or origin is not None) and origin != f"http://{host}":
            self.reject("origin rejected")
            return False
        parts = urlsplit(self.path)
        if not self.path.startswith("/") or self.path.startswith("//") or parts.scheme or parts.netloc:
            self.reject("absolute request target rejected", 400)
            return False
        return True

    def upstream_timeout(self, method):
        return 300 if method == "POST" and urlsplit(self.path).path in (
            "/api/w2/ai", "/api/w2/patrol") else 30

    def forward(self, method):
        if not self.request_valid(method):
            return
        try:
            if self.headers.get("Transfer-Encoding") or len(self.headers.get_all("Content-Length", [])) > 1:
                raise ValueError("unsupported request framing")
            length = int(self.headers.get("Content-Length") or 0)
            if length < 0 or length > MAX_BODY or (method == "POST" and length == 0):
                raise ValueError("invalid request size")
        except ValueError as error:
            return self.reject(str(error), 400)
        self.connection.settimeout(10)
        try:
            body = self.rfile.read(length) if length else None
        except OSError:
            return self.reject("incomplete request body", 400)
        if body is not None and len(body) != length:
            return self.reject("incomplete request body", 400)
        headers = {key: value for key, value in self.headers.items()
                   if key.lower() not in {"host", "content-length", "origin", "connection",
                                          "transfer-encoding", "proxy-connection"}}
        target = f"http://{self.target_host}:{self.target_port}"
        headers["Host"] = f"{self.target_host}:{self.target_port}"
        if self.headers.get("Origin"):
            headers["Origin"] = target
        request = urllib.request.Request(target + self.path, data=body, headers=headers, method=method)
        timeout = 30
        if method == "POST" and urlsplit(self.path).path in ("/api/w2/ai", "/api/w2/patrol"):
            try:
                if json.loads(body).get("op") == "preview":
                    timeout = self.upstream_timeout(method)
            except (ValueError, AttributeError):
                pass
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                data, status = response.read(), response.status
                upstream = response.headers
        except urllib.error.HTTPError as error:
            data, status, upstream = error.read(), error.code, error.headers
        except (OSError, ValueError) as error:
            return self.respond(json.dumps({"error": f"{type(error).__name__}: {error}"}).encode(), 502)
        self.respond(data, status, upstream.get("Content-Type", "application/octet-stream"), upstream)

    def do_GET(self):
        self.forward("GET")

    def do_POST(self):
        self.forward("POST")

    def log_message(self, *args):
        pass


def main(argv):
    port, target_host, target_port = int(argv[0]), argv[1], int(argv[2])
    if not ipaddress.ip_address(target_host).is_loopback:
        raise ValueError("upstream must be loopback")
    Handler.target_host, Handler.target_port = target_host, target_port
    with ThreadingHTTPServer(("0.0.0.0", port), Handler) as server:
        server.daemon_threads = True
        server.serve_forever()


if __name__ == "__main__":
    main(sys.argv[1:])
