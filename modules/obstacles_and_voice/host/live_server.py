"""W2.67-19 gateway using W2.67-17-B transport, control and telemetry."""
from http.server import ThreadingHTTPServer
from pathlib import Path
import sys
from threading import Thread
from time import sleep

from live_routes import CandidateRoutes, install

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'patrol_integration/integration/host'))
import server as base  # noqa: E402


class Handler(CandidateRoutes, base.Handler):
    def status_today(self):
        status = self.bench.snapshot()
        status.setdefault('teleop', {})['usb'] = base.read_usb_status(self.bench.run)
        return status


def serve(path, *, handler_class, workbench_factory):
    bench = workbench_factory(Path(path).resolve())

    class RunHandler(handler_class):
        pass

    RunHandler.bench = bench
    install(RunHandler)
    Thread(target=bench.teleop_watchdog, name='teleop-watchdog', daemon=True).start()
    Thread(target=bench.manual_watch, name='manual-nav-watch', daemon=True).start()

    def ticker():
        while True:
            try:
                bench.snapshot()
            except Exception:
                pass  # same watchdog behaviour as the W2.67-17-B gateway
            sleep(0.25)

    Thread(target=ticker, name='snapshot', daemon=True).start()
    with ThreadingHTTPServer(('127.0.0.1', base.PORT), RunHandler) as server:
        server.daemon_threads = True
        print(f'W2.67-19 workbench gateway :{base.PORT} run={bench.run.name}', flush=True)
        server.serve_forever()


def main(path):
    serve(path, handler_class=Handler, workbench_factory=base.Workbench)


if __name__ == '__main__':
    main(sys.argv[1])
