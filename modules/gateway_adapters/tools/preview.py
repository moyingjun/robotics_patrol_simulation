"""Loopback read-only browser preview for MOCK or one archived real patrol."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import re
import sys
from urllib.parse import parse_qs, urlsplit

ROUND = Path(__file__).resolve().parents[1]
ARTIFACTS = ROUND.parent
BASE = ARTIFACTS / 'patrol_integration'
ARCHIVE = BASE / 'integration/runs/w26717b_20261201T020652_60a0ed0d'
TASK = 'd9c67ae63c564180a3657ae34cd0a24d'
SCHEMA = 'w26718.slot_observations.v1'
sys.path.insert(0, str(BASE / 'tools'))
import formal_preview_context as formal


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def blank_slot(sid):
    return {'slot_id': sid, 'status': 'UNOBSERVED', 'reason': 'NOT_OBSERVED',
            'color': {'state': 'NOT_APPLICABLE', 'name': None, 'source': None},
            'observation': None, 'recognition': {'object_id': None, 'marker_id': None, 'confidence': None},
            'photo': None}


class Preview:
    def __init__(self, source):
        self.archive = source == 'archive'
        self.map = formal.load_archived_map(ARCHIVE / 'map.json' if self.archive else None)
        self.context = formal.build_formal_context(map_document=self.map)
        ids = [item['slot_id'] for item in self.context['slots']]
        self.resolve_photo = None
        if self.archive:
            sys.path.insert(0, str(ROUND / 'host'))
            from slot_observations import build_snapshot, resolve_photo
            self.snapshot = build_snapshot(ARCHIVE, TASK, ids)
            self.resolve_photo = resolve_photo
            if (self.snapshot.get('source'), self.snapshot.get('run_id'), self.snapshot.get('task_id')) != (
                    'LIVE_ARUCO', ARCHIVE.name, TASK):
                raise ValueError('archived task identity mismatch')
            label = '真实实跑归档 · 只读回看'
            note = '照片来自此归档巡检任务。未连接机器人，不是实时相机。'
        else:
            self.snapshot = read_json(ROUND / 'tests/fixtures/slot_observations_mock.json')
            if self.snapshot.get('source') != 'MOCK' or any(row.get('photo') is not None for row in self.snapshot['slots']):
                raise ValueError('invalid MOCK fixture')
            rows = {row['slot_id']: row for row in self.snapshot['slots']}
            if not rows.keys() <= set(ids):
                raise ValueError('fixture contains unknown catalog slots')
            self.snapshot['slots'] = [rows.get(sid, blank_slot(sid)) for sid in ids]
            label = 'MOCK · 交互样例'
            note = '状态和颜色是演示数据，没有本次相机照片。'
        if self.snapshot.get('schema') != SCHEMA or [row['slot_id'] for row in self.snapshot['slots']] != ids:
            raise ValueError('observation contract/catalog mismatch')
        run_id, task_id, evidence = (self.snapshot[k] for k in ('run_id', 'task_id', 'source'))
        self.context.update(run_id=run_id, task_id=task_id, source=evidence, evidence_level=evidence, read_only=True)
        self.context['ui'].update(source=label, note=note)
        # Never display expected SKU/identity as an observation.
        for item in self.context['slots']:
            item.pop('sku_id', None)
            item.pop('sku_name', None)
        self.status = {'schema': 'w26718.preview.v1', 'source': evidence, 'run_id': run_id, 'task_id': task_id,
                       'read_only': True, 'mode': {'current': 'PATROL', 'generation': 0, 'switch': {'phase': 'READY', 'busy': False}},
                       'system': {'ros': False, 'gazebo': False, 'nav2': False}, 'robot': {},
                       'map': {'version': self.context['map']['map_digest'], 'mode': 'static_amcl'},
                       'patrol': {'state': 'IDLE', 'route': [], 'stations': {}, 'completed': []},
                       'ai': {'phase': 'IDLE', 'goals': [], 'legs': []}, 'manual_nav': {'phase': 'IDLE'},
                       'teleop': {'sessions': {}}, 'camera': {'ok': False}, 'reports': [], 'inventory': None, 'log': []}
        page = (BASE / 'integration/web/index.html').read_text(encoding='utf-8')
        self.page = (page.replace('仓储巡检工作台 · W2.67-17-B 候选', '仓储巡检 · 货位观测候选')
                     .replace('<body>', '<body class="w26718-readonly" data-read-only="true">')
                     .replace('</head>', '<link rel="stylesheet" href="/static/readonly.css">\n</head>')
                     .replace('<h1>仓储巡检驾驶工作台</h1>', '<h1>仓储巡检 · 货位观测</h1>')
                     .replace('W2.67-16 · WASD 驾驶 + 右键点选导航 · Motion Arbiter 统一出口',
                              f'<strong>{label}</strong><span>{note}</span>')
                     .encode('utf-8'))

    def photo(self, query):
        if not self.resolve_photo or len(query) > 512:
            return None
        args = parse_qs(query, keep_blank_values=True, max_num_fields=3)
        keys = ('run_id', 'slot_id', 'capture_id')
        if set(args) != set(keys) or any(len(args[k]) != 1 for k in keys):
            return None
        return self.resolve_photo(self.snapshot, ARCHIVE, *(args[k][0] for k in keys))


def handler(view):
    class Handler(BaseHTTPRequestHandler):
        def send(self, data, code=200, kind='application/json; charset=utf-8'):
            if not isinstance(data, bytes):
                data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            self.send({'error': 'read-only observation preview'}, 405)

        def do_GET(self):
            url = urlsplit(self.path)
            path = url.path
            if path == '/':
                return self.send(view.page, kind='text/html; charset=utf-8')
            if match := re.fullmatch(r'/static/([a-zA-Z0-9_-]+\.(js|css))', path):
                name, suffix = match.groups()
                candidate = ROUND / 'web/static' / name
                baseline = BASE / 'integration/web/static' / name
                source = candidate if candidate.is_file() else baseline
                if source.is_file():
                    return self.send(source.read_bytes(), kind=('text/javascript' if suffix == 'js' else 'text/css') + '; charset=utf-8')
            apis = {'/api/w2/context': view.context, '/api/w2/status': view.status,
                    '/api/w2/map': view.map, '/api/w2/slot-observations': view.snapshot}
            if path in apis:
                return self.send(apis[path])
            if path == '/api/w2/slot-observations/photo':
                try:
                    photo = view.photo(url.query)
                    if photo:
                        return self.send(photo.read_bytes(), kind='image/jpeg')
                except (ValueError, OSError):
                    pass
            if path.startswith('/api/w2/telemetry/'):
                return self.send({'source': 'UNAVAILABLE', 'run_id': view.status['run_id'], 'available': False})
            return self.send({'error': 'not found'}, 404)

        def log_message(self, *_):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=('archive', 'mock'), required=True)
    parser.add_argument('--port', type=int, required=True)
    args = parser.parse_args()
    view = Preview(args.source)
    with ThreadingHTTPServer(('127.0.0.1', args.port), handler(view)) as server:
        print(f'READ_ONLY_READY {args.source} {view.snapshot["run_id"]} :{args.port}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
