"""W2.67-21 browser fixture; historical photos and simulated mutations in memory."""
from http.server import ThreadingHTTPServer
import importlib.util
from pathlib import Path
import sys

ROUND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROUND / 'host'))
from gateway import PREVIOUS, Presentation, baseline  # noqa: E402

spec = importlib.util.spec_from_file_location('w26719_offline_fixture', PREVIOUS / 'tools/preview.py')
previous_preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous_preview)


class Handler(Presentation, previous_preview.Handler):
    archived_evidence = True


if __name__ == '__main__':
    base = baseline.base
    base.PORT = 8922
    base.ORIGIN = f'http://127.0.0.1:{base.PORT}'
    Handler.bench = previous_preview.Fixture()
    baseline.install(Handler)
    with ThreadingHTTPServer(('127.0.0.1', base.PORT), Handler) as server:
        server.daemon_threads = True
        print(f'W2.67-21 archive demonstration :{base.PORT}', flush=True)
        server.serve_forever()
