"""W2.67-22 overlays on W2.67-21. Only the recheck route is new."""
import importlib.util
from pathlib import Path
import re
import sys
from threading import Lock
from urllib.parse import urlsplit

from recheck_flow import RecheckFlow
from llm_patrol import preview as preview_llm_patrol
from recheck_reasons import merge as merge_reasons

ROOT = Path(__file__).resolve().parents[1]
PREVIOUS = ROOT.parent / 'camera_and_voice'
spec = importlib.util.spec_from_file_location('w26721_gateway', PREVIOUS / 'host/gateway.py')
previous = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous)
base = previous.baseline.base
from live_routes import SLOTS_ROUTE, asset_type, sprint_page, BASE_WEB  # noqa: E402
from observations import public_status  # noqa: E402

ROUTE = '/api/w2/recheck'
OBSTACLE_ROUTE = '/api/w2/demo/obstacle'
FILES = {'app.js', 'mapview.js', 'recheck-panel.js', 'llm-patrol.js', 'obstacle-controls.js',
         'obstacle-drag.mjs', 'autonomy.css', 'rack-labels.js'}


class Autonomy:
    evidence_origin = 'LIVE'
    flow = None
    flow_lock = Lock()

    def make_flow(self):
        bench = self.bench

        def persist(record):
            task = record['task_id']
            if not re.fullmatch(r'[0-9a-f]{32}', task):
                raise OSError('invalid task receipt')
            directory = bench.run / 'control/recheck'
            directory.mkdir(exist_ok=True)
            base.write_json(directory / (task + '.json'), record)

        return RecheckFlow(origin='LIVE', status=lambda: public_status(self.status_today()),
            context=bench.context_payload, snapshot=self.committed_snapshot,
            preview=lambda stations, draft: bench.task_preview('PATROL', bench.patrol_goals(stations), True, draft),
            start=self.start_recheck,
            persist=persist)

    def start_recheck(self, stations, receipt):
        bench = self.bench
        with bench.lock:
            answer = bench.task_patrol_start(stations, '规则补检', payload=receipt)
            if answer.get('ok') is True:
                answer = {**answer, 'command_seq': bench.patrol_seq}
        return answer

    def get_flow(self):
        cls = type(self)
        with cls.flow_lock:
            if cls.flow is None:
                cls.flow = self.make_flow()
            return cls.flow

    def response_status(self):
        status = public_status(self.status_today())
        status['evidence_origin'] = self.evidence_origin
        if self.evidence_origin == 'LIVE' and status.get('source') != 'LIVE':
            status['evidence_origin'] = None
        obstacle = dict(status.get('obstacle') or {})
        if self.evidence_origin == 'LIVE':
            receipt = base.read_json(self.bench.run / 'telemetry/obstacle_demo.json', {}) or {}
            if (isinstance(receipt, dict) and receipt.get('run_id') == status.get('run_id')
                    and receipt.get('source') == 'LIVE' and receipt.get('entity') in ('c6_dynamic_obstacle', 'c6_dynamic_obstacle_2', 'c6_dynamic_obstacle_3')
                    and receipt.get('status') == obstacle.get('status')
                    and receipt.get('active') is obstacle.get('active')):
                obstacle.update(source='LIVE', entity=receipt['entity'])
                obstacle['instances'] = receipt.get('instances') or []
                for field in ('pose_confirmed', 'lidar_confirmed', 'costmap_confirmed', 'verified_absent', 'costmap_cleared'):
                    obstacle[field] = receipt.get(field)
                detour = base.read_json(self.bench.run / 'telemetry/obstacle_detour.json', {}) or {}
                if (detour.get('run_id') == receipt['run_id'] and receipt.get('spawned_at')
                        and detour.get('spawned_at') == receipt['spawned_at']):
                    obstacle['detour'] = detour.get('phase')
            else:
                obstacle = {'source': None, 'status': None, 'active': False}
        else:
            obstacle['source'] = self.evidence_origin
        status['obstacle'] = obstacle
        backup = base.read_json(self.bench.run / 'telemetry/backup_observation.json', {}) or {}
        if backup.get('run_id') == status.get('run_id') and backup.get('task_id') == status.get('task_id'):
            status['backup_observation'] = backup
        return status

    def page(self):
        page = sprint_page((BASE_WEB / 'index.html').read_bytes(), preview=self.evidence_origin != 'LIVE')
        page = page.replace(b'W2.67-19', b'W2.68').replace(
            '只读订阅 · 来源 LIVE'.encode(), '等待遥测来源'.encode(), 1)
        if self.evidence_origin == 'MOCK':
            page = page.replace('离线验收样例 · 照片来自真实历史归档 · 不连接机器人'.encode(),
                                'MOCK 交互验证 · 不连接机器人 · 不包含真实任务照片'.encode())
        page = page.replace(b'</head>', b'<link rel="stylesheet" href="/static/convergence.css">\n'
                            b'<link rel="stylesheet" href="/static/autonomy.css">\n</head>', 1)
        page = page.replace(b'<button class="mode-tab" data-mode="AI"', b'<button hidden class="mode-tab" data-mode="AI"')
        page = page.replace('；AI：左键选点。'.encode(), '；障碍：先开启地图选点。'.encode())
        return re.sub(rb'(?m)^ *<button id="obstacle-(?:spawn|remove)"[^\n]*\n', b'', page)

    def do_GET(self):
        if not self.local():
            return self.write({'error': 'host rejected'}, status=403)
        url = urlsplit(self.path)
        if url.path == '/':
            return self.write(self.page(), 'text/html; charset=utf-8')
        if url.path.startswith('/static/') and (name := url.path.removeprefix('/static/')) in FILES:
            try:
                return self.write((ROOT.parents[1] / 'frontend/session/static' / name).read_bytes(), asset_type(name))
            except OSError:
                return self.write({'error': '候选资源暂不可用'}, status=503)
        if url.path == '/api/w2/status':
            return self.write(self.response_status())
        if url.path == ROUTE:
            if self.evidence_origin == 'ARCHIVE' or type(self).flow is None:
                return self.write({'ok': True, 'result': None})
            try:
                status = self.response_status()
                flow = self.get_flow()
                patrol = self.bench.patrol_status() if self.evidence_origin == 'LIVE' else status.get('patrol') or {}
                execution = flow.execution(status, patrol)
                body = {'ok': True, 'result': None}
                if execution is not None:
                    body['execution'] = execution
                    if execution['status'] == 'ACKNOWLEDGED':
                        snapshot = self.recheck_snapshot(status, self.bench.context_payload())
                        body['result'] = flow.result(status, snapshot)
                return self.write(body)
            except (OSError, ValueError):
                return self.write({'error': '补检证据暂不可用'}, status=503)
        return super().do_GET()

    def committed_snapshot(self, status, context):
        task = status.get('task_id')
        if not isinstance(task, str) or not re.fullmatch(r'[0-9a-f]{32}', task):
            raise ValueError('缺少有效的巡检任务')
        inventory = base.read_json(self.bench.run / 'tasks' / task / 'inventory.json', {})
        if (not isinstance(inventory, dict)
                or (inventory.get('run_id'), inventory.get('task_id'), inventory.get('source'))
                    != (status.get('run_id'), task, 'LIVE_ARUCO')
                or not isinstance(inventory.get('slots'), (dict, list)) or not inventory['slots']):
            raise ValueError('本次任务没有已提交的真实库存观测')
        return merge_reasons(self.observations.snapshot(status, context), inventory)

    def recheck_snapshot(self, status, context):
        snapshot = self.observations.snapshot(status, context)
        task = status.get('task_id')
        if not isinstance(task, str) or not re.fullmatch(r'[0-9a-f]{32}', task):
            return snapshot
        inventory = base.read_json(self.bench.run / 'tasks' / task / 'inventory.json', {})
        return merge_reasons(snapshot, inventory)

    def do_POST(self):
        url = urlsplit(self.path)
        if url.path == '/api/w2/llm-patrol':
            self.close_connection = True
            if not self.guard_origin():
                return
            try:
                payload = self.body(limit=2048)
                if (url.query or self.evidence_origin != 'LIVE'
                        or set(payload) != {'run_id','text'} or payload['run_id'] != self.bench.run.name):
                    raise ValueError('请求与本次实时运行不匹配')
                answer = preview_llm_patrol(self.bench, payload['text'])
                return self.write(answer, status=200 if answer.get('ok') else 409)
            except (OSError, RuntimeError, ValueError) as exc:
                return self.write({'ok':False,'error':str(exc)}, status=409)
        if url.path != ROUTE:
            return super().do_POST()
        self.close_connection = True
        if not self.guard_origin():
            return
        if url.query or self.evidence_origin == 'ARCHIVE':
            return self.write({'ok': False, 'error': '归档只读或请求无效'}, status=409)
        try:
            payload = self.body(limit=2048)
            if payload.get('run_id') != self.bench.run.name:
                raise ValueError('运行已变化，请刷新')
            answer = self.get_flow().request(payload)
            return self.write(answer, status=200 if answer.get('ok') else 409)
        except (OSError, RuntimeError, ValueError) as exc:
            return self.write({'ok': False, 'error': str(exc)}, status=409)

    def on_obstacle(self, payload):
        if self.evidence_origin == 'ARCHIVE':
            return {'ok': False, 'error': '历史归档不操作障碍；请使用 MOCK 交互验证。'}
        status = self.response_status()
        obstacle = status.get('obstacle') or {}
        if obstacle.get('source') != 'LIVE' or (status.get('system') or {}).get('stop_latched'):
            return {'ok': False, 'error': '障碍代理未就绪或 STOP 已锁存。'}
        if payload.get('op') == 'remove':
            if payload.get('entity') not in [row.get('entity') for row in obstacle.get('instances', [])]:
                return {'ok': False, 'error': '当前障碍已变化，请重新选择。'}
        result = super().on_obstacle(payload)
        return {**result, 'source': self.evidence_origin}


class Handler(Autonomy, previous.Handler):
    pass


def main(path, *, handler_class=Handler, workbench_factory=base.Workbench):
    previous.baseline.serve(path, handler_class=handler_class, workbench_factory=workbench_factory)


if __name__ == '__main__':
    main(sys.argv[1])
