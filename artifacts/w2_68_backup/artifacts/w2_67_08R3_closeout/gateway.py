"""Keep the R2 operator API and delegate STOP to the warmed arbiter worker."""

import json
from pathlib import Path
import socket
import sys
from time import monotonic, sleep

from runtime import HERE, socket_path
import w266_map_gateway as gateway
import w266_online_launcher as launcher
from w266_stop_control import StopControl, stop_outcome, write_record
from w266_stop_stack import staged_teardown


def motion(run, payload):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(2)
        client.connect(str(socket_path(run)))
        client.sendall(json.dumps(payload, allow_nan=False).encode() + b"\n")
        with client.makefile("rb") as stream:
            return json.loads(stream.readline(65536))


def execute_stop(run):
    run = Path(run)
    result = run / "control/cancel_result.json"
    start = monotonic()
    while not result.exists() and monotonic() - start < 36:
        sleep(0.04)
    navigation = (json.loads(result.read_text(encoding="utf-8")) if result.exists() else
                  {"ok": False, "phase": "STOP_FAILED", "error": "arbiter_cancel_worker_unavailable"})
    meta = json.loads((run / "run_meta.json").read_text(encoding="utf-8"))
    closed = staged_teardown(launcher, meta["run_token"], True)
    ok, reason = stop_outcome(navigation, closed)
    reply = {"ok": ok, "reason": reason, "run_id": run.name, "monotonic": monotonic(),
             "cancel": navigation, "teardown": closed}
    write_record(run/"stop_verification.json", reply)
    return reply


make_handler = gateway.make_handler


def add_motion(store, run_dir, *args, **kwargs):
    run = Path(run_dir)
    base = make_handler(store, run, *args, **kwargs)

    class Handler(base):
        def do_GET(self):
            if self.path == "/drive/":
                return self._send(200, (HERE/"drive.html").read_bytes(), "text/html; charset=utf-8")
            return super().do_GET()

        def do_POST(self):
            if self.path != "/api/motion":
                return super().do_POST()
            try:
                self.require_local_operator()
                self.connection.settimeout(2)
                size = int(self.headers.get("Content-Length", "0"))
                if not 1 <= size <= 8192 or self.headers.get_content_type() != "application/json":
                    raise ValueError("invalid motion request")
                payload = json.loads(self.rfile.read(size))
                if not isinstance(payload, dict) or payload.get("run_id") != run.name:
                    raise ValueError("motion run mismatch")
                if payload.get("op") not in {"state", "claim", "keys", "release"}:
                    raise ValueError("motion operation is unavailable from the keyboard page")
                reply = motion(run, payload)
                self._json(200 if reply.get("ok") else 409, reply)
            except gateway.ApiError as err:
                self._json(err.status, {"ok": False, "error": str(err)})
            except (OSError, ValueError) as err:
                self._json(409, {"ok": False, "error": str(err)})

    return Handler


class TimedStop(StopControl):
    def _update(self, record, state, **details):
        if state == "STOP_REQUESTED":
            record["request_monotonic"] = monotonic()
        return super()._update(record, state, **details)


gateway.StopControl = TimedStop
gateway.make_handler = add_motion
gateway.execute_operator_stop = execute_stop
if __name__ == "__main__":
    sys.exit(gateway.main())

