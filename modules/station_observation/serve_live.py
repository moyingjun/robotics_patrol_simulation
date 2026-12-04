"""Windows loopback reader for one C3 run or the newest full run."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from time import time
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
PHASE_A = HERE.parent / "navigation_preview"
ASSETS = {
    "/": (HERE / "live.html", "text/html; charset=utf-8"),
    "/live.mjs": (HERE / "live.mjs", "text/javascript; charset=utf-8"),
    "/live.css": (HERE / "live.css", "text/css; charset=utf-8"),
    "/base.css": (PHASE_A / "style.css", "text/css; charset=utf-8"),
    "/map-transform.mjs": (PHASE_A / "map-transform.mjs", "text/javascript; charset=utf-8"),
}


def read(path):
    try:
        return json.loads(path.read_bytes())
    except (OSError, ValueError):
        return {}


def newest_full():
    for run in sorted((HERE / "runs").glob("w267s2c3_*"), reverse=True):
        try:
            if (run / "mode.txt").read_text().strip() == "full":
                return run
        except OSError:
            continue
    return None


def serve(run, port):
    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, content, MIME, status=200):
            self.send_response(status)
            self.send_header("Content-Type", MIME)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(content)
            except OSError:
                pass

        def do_GET(self):
            if self.headers.get("Host") != f"127.0.0.1:{port}":
                return self.send_bytes(b"", "text/plain", 403)
            path = urlsplit(self.path).path
            if path == "/favicon.ico":
                return self.send_bytes(b"", "image/x-icon", 204)
            if path in ASSETS:
                asset, mime = ASSETS[path]
                return self.send_bytes(asset.read_bytes(), mime)
            folder = run or newest_full()
            if path == "/api/state":
                state = read(folder / "live_state.json") if folder else {}
                if state:
                    cleanup = read(folder / "cleanup.json")
                    state["live"] = not cleanup and time() - state["sample_utc"] < 4
                    state["archive_complete"] = bool(cleanup)
                    state["physical_stop"] = read(folder / "control/cancel_result.json") or state.get("stop")
                return self.send_bytes(json.dumps(state, ensure_ascii=False).encode(), "application/json")
            public = {"/api/map": ("live_map.json", "application/json"),
                      "/api/camera": ("live_camera.jpg", "image/jpeg")}
            if folder and path in public:
                filename, mime = public[path]
                try:
                    return self.send_bytes((folder / filename).read_bytes(), mime)
                except OSError:
                    pass
            return self.send_bytes(b"", "text/plain", 404)

        def log_message(self, *_):
            pass

    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        print(f"C3 LIVE http://127.0.0.1:{port}/", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, help="Evidence directory for a single run")
    parser.add_argument("--port", type=int, default=8875)
    args = parser.parse_args()
    serve(args.run, args.port)
