"""Expose the private simulation and its archived stop receipt on loopback."""
import json
import os
from pathlib import Path
import re
import signal
import socketserver
import subprocess
import tempfile
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.parse import parse_qs, urlsplit

from runtime12 import ASSETS, HERE, runtime10
from console import CONTENT_POLICY
from history_view import records
import serve09

PORT = runtime10.PORT
serve09.PORT = PORT
serve09.interpret = lambda _instruction: {"ok": False, "reason": "model_disabled_in_candidate"}


def latest_run():
    try:
        run = (HERE / "raw/live.run").read_text(encoding="utf-8").strip()
    except OSError:
        return None
    return run if re.fullmatch(r"w260_\d{8}_\d{6}_w211r3_\d+", run) else None


def archived_state(previous_run):
    run = latest_run()
    receipt = None
    if run and run != previous_run:
        try:
            receipt = json.loads((HERE / "runs" / run / "control/cancel_result.json").read_text())
        except (OSError, ValueError):
            receipt = None
    phase = receipt.get("phase") if isinstance(receipt, dict) else None
    if phase == "STOPPED_SETTLED" and receipt.get("ok") is not True:
        phase = None
    return {"phase": "ARCHIVED", "run_id": run if run != previous_run else None,
            "stop": {"phase": phase if phase in {"STOPPED_SETTLED", "STOP_FAILED"} else "STOP_UNVERIFIED"}}


def handler(socket_path, archive):
    class Front(serve09.web_handler(socket_path)):
        def do_GET(self):
            if self.headers.get("Host") != f"127.0.0.1:{PORT}":
                return self.send_error(403)
            url = urlsplit(self.path)
            path = url.path
            if path in ASSETS:
                name, media = ASSETS[path]
                return self.show((HERE / name).read_bytes(), media)
            if archive and path == "/api/mission/operator/state":
                return self.show(json.dumps(archive).encode(), "application/json; charset=utf-8")
            if path == "/api/mission/operator/history":
                entry = records(parse_qs(url.query).get("id", [None])[0])
                if entry is None:
                    return self.send_error(404, "mission archive unavailable")
                return self.show(json.dumps(entry, ensure_ascii=False).encode(), "application/json; charset=utf-8")
            return super().do_GET()

        def do_POST(self):
            if archive:
                return self.send_error(503, "simulation is offline")
            return super().do_POST()

        def show(self, body, media):
            self.send_response(200)
            self.send_header("Content-Type", media)
            self.send_header("Content-Security-Policy", CONTENT_POLICY)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Front


def main():
    (HERE / "raw").mkdir(exist_ok=True)
    previous_run = latest_run()
    archive = {}
    with tempfile.TemporaryDirectory(prefix="w26709-") as tmp:
        sockets = Path(tmp)
        with socketserver.ThreadingUnixStreamServer(str(sockets / "model.sock"), serve09.ModelHandler) as model:
            model.daemon_threads = True
            Thread(target=model.serve_forever, daemon=True).start()
            env = {key: value for key, value in os.environ.items() if key not in serve09.MODEL_KEYS}
            env.pop("WSLENV", None)
            env.update(W09_SOCKET_DIR=tmp, W09_OUTER_NET=os.readlink("/proc/self/ns/net"))
            command = ["unshare", "-Urnm", "--propagation", "private", "bash", str(HERE / "isolated.sh")]
            with ThreadingHTTPServer(("127.0.0.1", PORT), handler(sockets / "web.sock", archive)) as front:
                front.timeout = .5
                with (HERE / "raw/isolated-runtime.log").open("ab") as log:
                    child = subprocess.Popen(command, cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT)

                def interrupt(*_):
                    raise KeyboardInterrupt

                signal.signal(signal.SIGTERM, interrupt)
                print(f"Mission console http://127.0.0.1:{PORT}/", flush=True)
                try:
                    while child.poll() is None:
                        front.handle_request()
                    archive.update(archived_state(previous_run))
                    print("Simulation released. Its stop result is available on the same page.", flush=True)
                    while True:
                        front.handle_request()
                except KeyboardInterrupt:
                    if child.poll() is None:
                        child.send_signal(signal.SIGINT)
                        child.wait(timeout=55)
                return child.returncode


if __name__ == "__main__":
    raise SystemExit(main())
