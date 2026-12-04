"""Live observation overlay for the W2.67-17-B stack (read-only page, live data).

Serves the W2.67-18 candidate page and the normalized slot snapshot for the
*currently running* patrol task, while forwarding every other request
unchanged to the live workbench gateway.  It never starts, stops or drives
anything and never writes into the run directory.
"""

import argparse
import hashlib
import json
import re
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib import error as urlerror
from urllib import request as urlrequest
from urllib.parse import parse_qs, urlsplit

ROUND = Path(__file__).resolve().parents[1]
WEB = ROUND / 'web/static'
BASE = ROUND.parent / 'patrol_integration'
RUNS = BASE / 'integration/runs'
sys.path.insert(0, str(ROUND / 'host'))
from slot_observations import PHOTO_ROUTE, SCHEMA, build_snapshot, resolve_photo  # noqa: E402

SCRIPTS = {'app.js', 'mapview.js', 'task-results.js'}
STYLES = {'readonly.css'}
RUN_RE = re.compile(r'w26717b_[0-9TZ]+_[0-9a-f]{8}')
TASK_RE = re.compile(r'[0-9a-f]{32}')


def upstream_json(target, path):
    with urlrequest.urlopen(f'http://{target}{path}', timeout=5) as response:
        return json.loads(response.read().decode('utf-8'))


class Live:
    """Normalized snapshot for the live task; rebuilt only when evidence moves."""

    def __init__(self, target):
        self.target = target
        self.cache = None

    def locate(self):
        status = upstream_json(self.target, '/api/w2/status')
        run_id = status.get('run_id')
        task_id = ((status.get('patrol') or {}).get('task_id')
                   or (status.get('ai') or {}).get('task_id') or status.get('task_id'))
        if not RUN_RE.fullmatch(str(run_id)) or not TASK_RE.fullmatch(str(task_id)):
            return None
        for pointer in RUNS.glob('*/live.path'):
            run_dir = Path(pointer.read_text(encoding='utf-8').strip())
            if run_dir.name == run_id and (run_dir / 'tasks' / task_id).is_dir():
                return run_dir, task_id
        return None

    def snapshot(self, slot_ids):
        located = self.locate()
        if located is None:
            return None
        run_dir, task_id = located
        base = run_dir / 'tasks' / task_id
        stamps = []
        for name in ('inventory.json', 'patrol/observations.json', 'patrol/raw/meta.jsonl'):
            try:
                stamps.append((base / name).stat().st_mtime_ns)
            except OSError:
                stamps.append(0)
        key = (str(run_dir), task_id, tuple(slot_ids), tuple(stamps))
        if self.cache and self.cache[0] == key:
            return self.cache[1]
        snapshot = build_snapshot(run_dir, task_id, list(slot_ids))
        if snapshot.get('schema') != SCHEMA:
            return None
        self.cache = (key, snapshot)
        return snapshot

    def photo(self, query, snapshot):
        if snapshot is None or len(query) > 512:
            return None
        args = parse_qs(query, keep_blank_values=True, max_num_fields=3)
        keys = ('run_id', 'slot_id', 'capture_id')
        if set(args) != set(keys) or any(len(args[k]) != 1 for k in keys):
            return None
        located = self.locate()
        if located is None or args['run_id'][0] != located[0].name:
            return None
        return resolve_photo(snapshot, located[0], *(args[k][0] for k in keys))


def patch_page(html, label, note):
    return (html.replace('仓储巡检工作台 · W2.67-17-B 候选', '仓储巡检 · 实时货位观测')
            .replace('<body>', '<body data-slot-observations="true">', 1)
            .replace('</head>', '<link rel="stylesheet" href="/static/readonly.css">\n</head>', 1)
            .replace('<h1>仓储巡检驾驶工作台</h1>', '<h1>仓储巡检 · 实时货位观测</h1>', 1)
            .replace('W2.67-16 · WASD 驾驶 + 右键点选导航 · Motion Arbiter 统一出口',
                     f'<strong>{label}</strong><span>{note}</span>', 1)
            .encode('utf-8'))


def handler(live, target):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def send(self, data, code=200, kind='application/json; charset=utf-8', cache='no-store'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', cache)
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

        def forward(self, method):
            length = int(self.headers.get('Content-Length') or 0)
            body = self.rfile.read(length) if length else None
            headers = {k: v for k, v in self.headers.items()
                       if k.lower() not in {'host', 'content-length', 'connection',
                                            'transfer-encoding', 'proxy-connection'}}
            req = urlrequest.Request(f'http://{target}{self.path}', data=body,
                                     headers=headers, method=method)
            try:
                with urlrequest.urlopen(req, timeout=300) as response:
                    data, status, kind = response.read(), response.status, response.headers.get('Content-Type')
            except urlerror.HTTPError as exc:
                data, status, kind = exc.read(), exc.code, exc.headers.get('Content-Type')
            except OSError:
                return self.send(b'{"error":"upstream unavailable"}', 502)
            self.send(data, status, kind or 'application/octet-stream')

        def do_POST(self):
            # Mutating routes belong to the live server; nothing is added here.
            self.forward('POST')

        def do_GET(self):
            url = urlsplit(self.path)
            path = url.path
            snapshot = None
            if path == '/':
                try:
                    with urlrequest.urlopen(f'http://{target}/', timeout=10) as response:
                        page = response.read().decode('utf-8')
                except OSError:
                    return self.send(b'{"error":"upstream unavailable"}', 502)
                return self.send(patch_page(page, '实时任务 · 运行中',
                                            '货位状态与颜色来自本次运行已提交的观测窗口。'),
                                 kind='text/html; charset=utf-8')
            if path.startswith('/static/'):
                name = path[len('/static/'):]
                if re.fullmatch(r'[a-zA-Z0-9_-]+\.(js|css)', name) and (
                        name in SCRIPTS or name in STYLES):
                    source = WEB / name
                    if source.is_file():
                        kind = 'text/javascript' if name.endswith('.js') else 'text/css'
                        return self.send(source.read_bytes(), kind=f'{kind}; charset=utf-8')
            if path in ('/api/w2/slot-observations', PHOTO_ROUTE):
                try:
                    context = upstream_json(target, '/api/w2/context')
                    slot_ids = [row['slot_id'] for row in context.get('slots') or []
                                if isinstance(row, dict) and isinstance(row.get('slot_id'), str)]
                except (OSError, ValueError, KeyError):
                    slot_ids = []
                snapshot = live.snapshot(slot_ids) if slot_ids else None
                if path == PHOTO_ROUTE:
                    try:
                        photo = live.photo(url.query, snapshot)
                        if photo is not None:
                            return self.send(photo.read_bytes(), kind='image/jpeg')
                    except (OSError, ValueError):
                        pass
                    return self.send(b'{"error":"not found"}', 404, kind='application/json; charset=utf-8')
                if snapshot is None:
                    return self.send(json.dumps({
                        'schema': SCHEMA, 'run_id': None, 'task_id': None, 'source': 'LIVE_ARUCO',
                        'slots': [{'slot_id': sid, 'status': 'UNOBSERVED', 'reason': 'NOT_OBSERVED',
                                   'color': {'state': 'NOT_APPLICABLE', 'name': None, 'source': None},
                                   'observation': None,
                                   'recognition': {'object_id': None, 'marker_id': None, 'confidence': None},
                                   'photo': None} for sid in slot_ids],
                    }).encode('utf-8'))
                return self.send(json.dumps(snapshot, ensure_ascii=False).encode('utf-8'))
            return self.forward('GET')

        def log_message(self, *_):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--target', default='127.0.0.1:8910')
    args = parser.parse_args()
    live = Live(args.target)
    with ThreadingHTTPServer(('0.0.0.0', args.port), handler(live, args.target)) as server:
        server.daemon_threads = True
        print(f'LIVE_OVERLAY_READY :{args.port} -> {args.target}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
