"""REGION_PATROL adapter: P3 station resolution -> Nav2 path costs -> existing engine.

Preview and execution are separate. Ordering uses the real ComputePathToPose
length returned by the existing operator socket, never straight-line distance.
Execution reuses TaskPreviews, the patrol worker and MissionEngine unchanged.
"""
from threading import Lock
from time import monotonic
from urllib.parse import parse_qs, urlsplit

from support import ARTIFACTS, TASK_ID, load_module, number, read, task_path, write_new

MAX_STATIONS = 8
PREVIEW_TTL = 90.0
ARCHIVE_DIR = 'control/w26725_region'


def planner():
    vendor = ARTIFACTS / 'patrol_integration/integration/vendor/ai_task'
    import sys
    if str(vendor) not in sys.path:
        sys.path.insert(0, str(vendor))
    return load_module('w26725_task_planner', vendor / 'task_planner.py')


def station_goals(bench, result):
    """Only the STATION granularity this adapter supports; preserve P3 order."""
    if result.get('task', {}).get('goal_granularity') not in (None, 'STATION'):
        raise ValueError('仅支持观察站粒度的区域巡检')
    goals = result.get('goals') or []
    by_id = {row['id']: row for row in bench.catalog.stations}
    cleaned = []
    for goal in goals:
        row = by_id.get(goal.get('id'))
        if goal.get('kind') != 'station' or row is None:
            raise ValueError('区域编译结果包含当前路线不存在的观察站')
        if not str(goal['id']).startswith('view:'):
            raise ValueError('区域观察站标识不是 view:<viewpoint>')
        cleaned.append(row['internal_id'])
    if not cleaned or len(cleaned) > MAX_STATIONS:
        raise ValueError(f'区域观察站数量必须在 1–{MAX_STATIONS} 之间')
    return cleaned


class RegionFlow:
    def __init__(self, bench, clock=monotonic):
        self.bench, self.clock = bench, clock
        self.lock = Lock()
        self.previews = {}

    def effective_expiry(self, ticket, created=None):
        """The deadline users see and the deadline confirm enforces are the same.

        TaskPreviews.finish already caps the ticket at the first Phase A plan's
        expiry; this adapter never extends it. If a ticket has no numeric
        expiry, the documented 90 s bound applies.
        """
        created = self.clock() if created is None else created
        expires = ticket.get('expires')
        if not number(expires):
            expires = created + PREVIEW_TTL
        return min(float(expires), created + PREVIEW_TTL)

    def _state(self):
        return self.bench.operator_state()

    def _route(self, start, goal, map_version, prepare_first=False):
        body = {'op': 'route_only', 'run_id': self.bench.run.name, 'target': goal,
                'map_version': map_version, 'prepare_first': prepare_first}
        if start is not None:
            body['start'] = start
        answer = self.bench.operator.call(body, timeout=55)
        if not answer.get('ok'):
            raise ValueError(answer.get('error') or '路线无法计算')
        leg = answer['leg']
        if leg.get('map_version') != map_version:
            raise ValueError('地图已变化，请重新预览。')
        if not number(leg.get('length_m')) or leg.get('status') != 'CALCULATED':
            raise ValueError('路线结果缺少真实路径长度')
        return leg

    def _start(self):
        pose = self._state().get('pose')
        if not pose:
            raise ValueError('当前位姿不可用')
        return {'x': pose['x'], 'y': pose['y'], 'yaw': pose['yaw']}

    def order_by_nav2(self, names, map_version):
        """Greedy nearest by Nav2 path length; every candidate is a real plan."""
        stations = {row['internal_id']: row for row in self.bench.catalog.stations}
        remaining, start, order, trace, total = list(names), self._start(), [], [], 0.0
        guard = 0
        while remaining:
            guard += 1
            candidates = []
            for name in remaining:
                row = stations[name]
                target = {'kind': 'point', 'x': row['pose']['x_mm'] / 1000.0,
                          'y': row['pose']['y_mm'] / 1000.0,
                          'yaw': row['pose']['yaw_urad'] / 1e6}
                try:
                    leg = self._route(start, target, map_version)
                except (OSError, ValueError) as error:
                    trace.append({'station': name, 'status': 'UNREACHABLE', 'error': str(error)})
                    continue
                candidates.append((leg['length_m'], name, leg))
            if not candidates:
                raise ValueError('区域内没有可到达的观察站')
            length, name, leg = min(candidates, key=lambda row: (row[0], row[1]))
            order.append(name)
            trace.append({'station': name, 'nav2_path_m': length,
                          'planner': leg.get('planner'), 'chosen': True})
            total += length
            start = leg['goal_pose']
            remaining.remove(name)
            if guard > MAX_STATIONS + 1:
                raise ValueError('区域排序未收敛')
        return order, round(total, 3), trace

    def preview(self, payload):
        if payload.get('return_home') is not True:
            # The frozen MissionEngine always returns HOME. Refuse instead of
            # silently changing that policy or pretending the flag was honored.
            return {'ok': False, 'code': 'HOME_RETURN_REQUIRED',
                    'error': '当前任务引擎始终执行安全返航；本适配器不接受 return_home=false。'}
        state = self._state()
        context = self.bench.context_payload()
        if not state.get('map_version') or not context.get('map_digest'):
            return {'ok': False, 'error': '地图尚未就绪。'}
        result = planner().handle_request(
            'region', payload, context,
            inventory=read(self.bench.run / 'inventory.json'),
            cost_matrix=None, map_document=read(self.bench.run / 'map.json'),
            scene_path=str(ARTIFACTS / 'inventory_mapping/config/scene_resolved.json'))
        if not result.get('ok'):
            return {'ok': False, 'error': result.get('error_message') or result.get('error') or '区域编译失败',
                    'notes': result.get('notes') or []}
        names = station_goals(self.bench, result)
        map_version = state.get('map_version')
        order, order_cost, trace = self.order_by_nav2(names, map_version)
        goals = self.bench.patrol_goals(order)
        official = self.bench.task_preview('PATROL', goals, True, payload)
        if not official.get('ok'):
            return {'ok': False, 'error': official.get('error') or '路线预览失败'}
        ticket = official['preview']
        if ticket.get('map_version') != map_version or state.get('map_version') != map_version:
            return {'ok': False, 'error': '地图已变化，请重新预览。'}
        created = self.clock()
        expires = self.effective_expiry(ticket, created)
        archive = {
            'schema': 'w26725.path_plan.1', 'run_id': self.bench.run.name,
            'preview_id': ticket['preview_id'], 'task_id': ticket['task_id'],
            'map_version': map_version, 'nav2_invoked': True, 'execution': 'NOT_STARTED',
            'model': 'NAV2_COMPUTE_PATH_TO_POSE', 'order_method': 'GREEDY_NAV2_PATH_COST',
            'ordered_station_ids': ['view:' + name for name in order],
            'order_trace': trace, 'order_cost_m': order_cost,
            'total_cost_m': ticket.get('length_m'), 'legs': ticket.get('legs'),
            'p3': result.get('evidence'), 'return_home': True,
            'created_at': created, 'expires': expires,
            'expires_in_s': round(max(0.0, expires - created), 1),
        }
        receipt = self.bench.admission('REGION_PATROL')
        with self.lock:
            self.previews[ticket['preview_id']] = {'archive': archive, 'ticket': ticket}
            root = self.bench.run / ARCHIVE_DIR
            root.mkdir(parents=True, exist_ok=True)
            write_new(root / (ticket['preview_id'] + '.json'), archive)
        view = {key: archive[key] for key in ('schema', 'preview_id', 'task_id', 'map_version',
                                              'order_method', 'ordered_station_ids', 'order_cost_m',
                                              'total_cost_m', 'legs', 'p3', 'return_home',
                                              'created_at', 'expires', 'expires_in_s')}
        return {'ok': True, 'preview': ticket, 'archive': view, 'readiness': receipt,
                'expires': expires, 'expires_in_s': archive['expires_in_s']}

    def confirm(self, payload):
        state = self._state()
        with self.lock:
            entry = self.previews.get(payload.get('preview_id'))
            if not entry:
                return {'ok': False, 'error': '没有这个区域预览，或服务已重启，请重新预览。'}
            archive, ticket = entry['archive'], entry['ticket']
        if payload.get('task_id') != ticket['task_id'] or payload.get('preview_id') != ticket['preview_id']:
            return {'ok': False, 'error': '预览标识不一致，请重新预览。'}
        if self.clock() >= archive['expires']:
            return {'ok': False, 'code': 'PREVIEW_EXPIRED',
                    'error': '区域预览已过期，请重新预览。'}
        if state.get('map_version') != archive['map_version']:
            return {'ok': False, 'error': '地图已变化，请重新预览。'}
        admission = self.bench.admission('REGION_PATROL')
        blocked = self.bench.denial(admission)
        if blocked:
            return blocked
        stations = [row.split(':', 1)[1] for row in archive['ordered_station_ids']]
        answer = self.bench.task_patrol_start(stations, '区域巡检', payload=ticket)
        if not answer.get('ok'):
            return answer
        if answer.get('task_id') != ticket['task_id']:
            return {'ok': False, 'error': '任务执行器返回了不同的 task_id，无法建立回执关联。'}
        with self.lock:
            archive.update(execution='DISPATCHED_TO_MISSION_ENGINE',
                           dispatched_at=self.clock())
            root = self.bench.run / ARCHIVE_DIR
            root.mkdir(parents=True, exist_ok=True)
            write_new(root / (ticket['preview_id'] + '.executed.json'), archive)
        return {'ok': True, 'task_id': answer['task_id'], 'execution': 'DISPATCHED_TO_MISSION_ENGINE',
                'note': '已交给现有巡检执行链；终态以任务报告和 ExecutionReceipt 为准。'}

    def archive_link(self, task_id):
        """Tie one task to this adapter's preview, without guessing by order."""
        run = self.bench.run
        root = run / ARCHIVE_DIR
        plans, executed, any_region = [], [], False
        if root.is_dir():
            for path in sorted(root.glob('*.json')):
                if path.name.endswith('.executed.json'):
                    continue
                doc = read(path)
                if doc.get('run_id') != run.name:
                    continue
                any_region = True
                if doc.get('task_id') == task_id and doc.get('preview_id'):
                    plans.append((path, doc))
            for path in sorted(root.glob('*.executed.json')):
                doc = read(path)
                if doc.get('run_id') != run.name:
                    continue
                any_region = True
                if doc.get('task_id') == task_id and doc.get('preview_id'):
                    executed.append((path, doc))
        if len(executed) > 1:
            return {'status': 'AMBIGUOUS', 'preview_id': None,
                    'matches': [str(path.relative_to(run)) for path, _ in executed]}
        if executed:
            path, doc = executed[0]
            return {'status': 'LINKED', 'preview_id': doc['preview_id'],
                    'archive_path': path.relative_to(run).as_posix(),
                    'map_version': doc.get('map_version'),
                    'ordered_station_ids': doc.get('ordered_station_ids'),
                    'order_method': doc.get('order_method'),
                    'total_cost_m': doc.get('total_cost_m'),
                    'execution': doc.get('execution'),
                    'dispatched_at': doc.get('dispatched_at')}
        if plans:
            path, doc = plans[0]
            return {'status': 'ARCHIVE_ONLY', 'preview_id': doc['preview_id'],
                    'archive_path': path.relative_to(run).as_posix(),
                    'map_version': doc.get('map_version'),
                    'ordered_station_ids': doc.get('ordered_station_ids'),
                    'execution': doc.get('execution'),
                    'note': 'preview archive exists, but no executed receipt file was written.'}
        return {'status': 'MISSING' if any_region else 'NOT_REGION_TASK', 'preview_id': None}

    def receipt(self, task_id):
        if not isinstance(task_id, str) or not TASK_ID.fullmatch(task_id):
            raise ValueError('invalid task_id')
        root = task_path(self.bench.run, task_id)
        report = read(root / 'report.json')
        if report.get('run_id') != self.bench.run.name or report.get('task_id') != task_id:
            return {'schema': 'w26725.execution_receipt.1', 'run_id': self.bench.run.name,
                    'task_id': task_id, 'preview_id': None, 'state': 'NOT_FOUND',
                    'region': self.archive_link(task_id)}
        inventory = read(root / 'inventory.json')
        legs = [read(path) for path in sorted((root / 'patrol').glob('leg_*.json'))]
        stop = read(self.bench.run / 'control/cancel_result.json')
        state = report.get('state')
        terminal = state in {'COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME', 'STOPPED', 'FAILED'}
        unknown = [row.get('slot_id') for row in inventory.get('slots') or []
                   if row.get('state') not in ('OCCUPIED', 'EMPTY')]
        link = self.archive_link(task_id)
        return {'schema': 'w26725.execution_receipt.1', 'run_id': self.bench.run.name,
                'task_id': task_id, 'preview_id': link.get('preview_id'), 'state': state,
                'receipt_status': 'FINAL' if terminal else 'NOT_TERMINAL',
                'mode': report.get('mode'), 'return_home': report.get('return_home'),
                'navigation': {'recorded_legs': len(legs),
                               'succeeded': sum(1 for row in legs
                                                if (row.get('action') or {}).get('terminal_status') == 4),
                               'already_at_station': sum(1 for row in legs
                                                         if row.get('already_at_station')),
                               'legs': [{'to': row.get('to'), 'ok': row.get('ok'),
                                         'terminal_status': (row.get('action') or {}).get('terminal_status')}
                                        for row in legs]},
                'observation': {'attempted_windows': (report.get('observation') or {}).get('attempted_windows'),
                                'completed_windows': (report.get('observation') or {}).get('completed_windows'),
                                'frames': sum(row.get('frames') or 0 for row in
                                              (report.get('observation') or {}).get('windows') or [])},
                'inventory': {'source': inventory.get('source'),
                              'coverage': inventory.get('coverage'),
                              'unknown_slot_ids': unknown,
                              'confidence': None},
                'safety': {'stop_phase': stop.get('phase'), 'quiet': stop.get('quiet'),
                           'cmd_vel_publishers': stop.get('cmd_vel_publishers')},
                'region': link,
                'note': 'FINAL reflects the existing task report; UNKNOWN slots stay unknown. '
                        'The region link never infers identity from file order.'}


def flow(bench):
    instance = getattr(bench, '_w26725_region', None)
    if instance is None:
        instance = RegionFlow(bench)
        bench._w26725_region = instance
    return instance


class RegionRoute:
    PATH = '/api/w2/region-patrol'

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path != self.PATH:
            return super().do_GET()
        if not self.local():
            return self.write({'error': 'host rejected'}, status=403)
        try:
            query = parse_qs(url.query, strict_parsing=True, max_num_fields=2)
            task_id, = query['task_id']
            if 'run_id' in query and query['run_id'] != [self.bench.run.name]:
                raise ValueError
            return self.write(flow(self.bench).receipt(task_id))
        except (KeyError, ValueError):
            return self.write({'error': 'expected one valid task_id'}, status=400)
        except OSError as error:
            return self.write({'error': str(error)}, status=503)

    def do_POST(self):
        if urlsplit(self.path).path != self.PATH:
            return super().do_POST()
        self.close_connection = True
        if not self.guard_origin():
            return
        try:
            payload = self.body(limit=65536)
            if payload.get('run_id') != self.bench.run.name:
                return self.write({'ok': False, 'error': 'run mismatch'}, status=409)
            op = payload.get('op')
            answer = (flow(self.bench).preview(payload) if op == 'preview' else
                      flow(self.bench).confirm(payload) if op == 'confirm' else
                      {'ok': False, 'error': f'unknown region op {op}'})
            return self.write(answer, status=200 if answer.get('ok') else 409)
        except (OSError, ValueError, KeyError, TypeError) as error:
            return self.write({'ok': False, 'error': f'{type(error).__name__}: {error}'}, status=409)
