"""Offline acceptance only: archived photographs, in-memory obstacle actions."""
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
from time import monotonic, time
from urllib.parse import urlsplit

ROUND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROUND / 'host'))
from live_server import Handler as LiveHandler, base  # noqa: E402
from live_routes import OBSTACLE_ROUTE, WAV_ROUTE, install, sprint_page, BASE_WEB  # noqa: E402
from context import Catalog  # noqa: E402

PREVIEW_RUN_ID = 'w26717b_20261201T112450_b0b366de'


def resolve_preview_run() -> Path:
    override = os.environ.get('W26717B_ARCHIVE_RUN')
    if override:
        return Path(override)
    archive_root = Path(
        'D:/robotics_patrol_archive' if os.name == 'nt' else '/mnt/d/robotics_patrol_archive'
    )
    archived = archive_root / 'legacy_runs_20261203/w2_67_17_b/runs' / PREVIEW_RUN_ID
    if archived.is_dir():
        return archived
    return ROUND.parent / 'patrol_integration/integration/runs' / PREVIEW_RUN_ID


RUN = resolve_preview_run()


def load(relative):
    return json.loads((RUN / relative).read_text(encoding='utf-8'))


class Fixture:
    run = RUN

    def __init__(self):
        self.map_document = load('map.json')
        self.document = Catalog().build_context(self.map_document, self.map_document['version'])
        self.document['scene'] = 'formal'
        self.patrol = load('control/patrol_status.json')
        self.patrol.update(state='COMPLETED', pending=False, stop_latched=False)
        self.reports = base.list_reports(RUN)
        self.pose = load('telemetry/latest.json')['pose']
        self.obstacle = {'status': 'IDLE', 'active': False, 'timeline': []}

    def context_payload(self):
        return self.document

    def status(self, *, placement=False):
        return {'run_id': RUN.name, 'source': 'LIVE' if placement else 'MOCK', 'now': monotonic(),
                'system': {}, 'mode': {'current': 'PATROL', 'switch': {'phase': 'READY'}},
                'patrol': self.patrol, 'reports': self.reports, 'teleop': {},
                'manual_nav': {}, 'ai': {}, 'camera': {'ok': False}, 'robot': {},
                'map': {'version': self.map_document['version'], 'mode': 'static_amcl'},
                'telemetry': {'run_id': RUN.name, 'source': 'LIVE', 'available': placement,
                              'produced_age_ms': 0, 'pose': self.pose},
                'obstacle': self.obstacle, 'inventory': {}, 'log': []}

    def fake_actuation(self, payload):
        # Intentionally in-memory. Never instantiate the live Workbench or
        # write a command file to the historical directory.
        active = payload['op'] == 'spawn'
        requested_at = time()
        self.obstacle = {'status': 'ACTIVE' if active else 'REMOVED', 'active': active,
                         'pose_map': payload.get('pose_map'), 'timeline': [
            {'event': 'obstacle_spawned' if active else 'obstacle_removed', 'wall': requested_at}]}
        return {'ok': True, 'request': {'requested_at': requested_at}}


class Handler(LiveHandler):
    def status_today(self):
        return self.bench.status()

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/' and self.local():
            return self.write(sprint_page((BASE_WEB / 'index.html').read_bytes(), preview=True), 'text/html; charset=utf-8')
        if path.startswith('/api/w2/telemetry/') and self.local():
            return self.write({'source': 'UNAVAILABLE', 'run_id': RUN.name, 'available': False})
        return super().do_GET()

    def on_telemetry_config(self, payload):
        # Browser-only layers; no historical telemetry file is writable.
        return {'ok': True, 'config': {'mppi_candidates': bool(payload.get('mppi_candidates'))}}

    def do_POST(self):
        if urlsplit(self.path).path not in (OBSTACLE_ROUTE, WAV_ROUTE, '/api/w2/telemetry/config'):
            self.close_connection = True
            return self.write({'error': '离线验收：不提供机器人控制'}, status=405)
        return super().do_POST()

    def on_obstacle(self, payload):
        return self.obstacle_gate.perform(payload, lambda: self.bench.status(placement=True),
                                          self.bench.context_payload, lambda: load('telemetry/map.json'),
                                          self.bench.fake_actuation)


if __name__ == '__main__':
    base.PORT = 8916
    base.ORIGIN = f'http://127.0.0.1:{base.PORT}'
    Handler.bench = Fixture()
    install(Handler)
    with ThreadingHTTPServer(('127.0.0.1', base.PORT), Handler) as server:
        server.daemon_threads = True
        print(f'W2.67-19 OFFLINE browser fixture :{base.PORT}', flush=True)
        server.serve_forever()
