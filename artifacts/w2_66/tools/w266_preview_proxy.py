#!/usr/bin/env python3
"""A4 browser-preview proxy for the W2.66 operator page.

The in-app browser preview can only attach to a command it starts itself, while
the real map gateway binds 0.0.0.0:8848 inside WSL.  This proxy listens on a
separate port and forwards GET and POST requests unchanged; it is a test-only
transparent relay and never touches supervisor state.

    python3 -B tools/w266_preview_proxy.py --listen 8849 --target 127.0.0.1:8848
"""

from __future__ import annotations

import argparse
import http.client
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Sequence

HOP_BY_HOP = {
    "connection",
    "keep-alive",
    "proxy-authenticate",
    "proxy-authorization",
    "te",
    "trailers",
    "transfer-encoding",
    "upgrade",
}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"

    def log_message(self, *args) -> None:  # noqa: D401 - quiet test server
        return

    def _forward(self, method: str) -> None:
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length) if length else None
        connection = http.client.HTTPConnection(
            self.server.target_host, self.server.target_port, timeout=60
        )
        try:
            headers = {
                key: value
                for key, value in self.headers.items()
                if key.lower() not in HOP_BY_HOP | {"host"}
            }
            connection.request(method, self.path, body=body, headers=headers)
            response = connection.getresponse()
            payload = response.read()
            self.send_response(response.status)
            for key, value in response.getheaders():
                if key.lower() not in HOP_BY_HOP | {"date", "server", "content-length"}:
                    self.send_header(key, value)
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            self.wfile.flush()
        finally:
            connection.close()

    def do_GET(self) -> None:  # noqa: N802 - BaseHTTPRequestHandler API
        self._forward("GET")

    def do_POST(self) -> None:  # noqa: N802 - BaseHTTPRequestHandler API
        self._forward("POST")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen", type=int, default=8849)
    parser.add_argument("--target", default="127.0.0.1:8848")
    args = parser.parse_args(argv)
    host, _, port = args.target.rpartition(":")
    server = ThreadingHTTPServer(("127.0.0.1", args.listen), Handler)
    server.target_host = host or "127.0.0.1"
    server.target_port = int(port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
