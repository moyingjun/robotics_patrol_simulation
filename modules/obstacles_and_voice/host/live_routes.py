"""Candidate additions to the existing loopback workbench HTTP gateway."""
import base64
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
from threading import Lock
from time import monotonic
from urllib.parse import urlsplit

try:
    from modules.obstacles_and_voice.host.observations import (
        Observations, PHOTO_ROUTE, public_status, selected_task,
    )
    from modules.obstacles_and_voice.host.voice_audio import WAV_ROUTE, write_voice
except ImportError:
    from observations import Observations, PHOTO_ROUTE, public_status, selected_task
    from voice_audio import WAV_ROUTE, write_voice

ROUND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROUND / 'workers/obstacle'))
from placement import validate_placement  # noqa: E402
PHASE_18 = ROUND.parent / 'gateway_adapters'
BASE_WEB = ROUND.parents[1] / 'frontend/workbench'
SLOTS_ROUTE = '/api/w2/slot-observations'
OBSTACLE_ROUTE = '/api/w2/demo/obstacle'
OBSTACLE_PENDING_S = 120
OBSTACLE_TERMINAL = {
    'spawn': {'obstacle_spawned', 'spawn_failed', 'spawn_unverified'},
    'remove': {'obstacle_removed', 'remove_failed', 'remove_unverified'},
}
CANDIDATE_ASSETS = {
    'app.js': ROUND / 'web/static/app.js',
    'mapview.js': ROUND / 'web/static/mapview.js',
    'patrol-summary.js': ROUND / 'web/static/patrol-summary.js',
    'sprint.css': ROUND / 'web/static/sprint.css',
    'readonly.css': PHASE_18 / 'web/static/readonly.css',
    'task-results.js': PHASE_18 / 'web/static/task-results.js',
    'workbench.css': PHASE_18 / 'web/static/workbench.css',
    **{name: ROUND / 'web/static' / name for name in (
        'voice-events.js', 'voice-panel.js', 'speech.mjs', 'obstacle.mjs', 'obstacle-controls.js')},

}


def sprint_page(source, *, preview=False):
    text = source.decode('utf-8')
    banner = ('离线验收样例 · 照片来自真实历史归档 · 不连接机器人' if preview
              else '实时巡检 · 只展示所选任务的本次观测')
    return (text.replace('仓储巡检工作台 · W2.67-17-B 候选', '仓储巡检工作台 · W2.67-19')
            .replace('</head>', '<link rel="stylesheet" href="/static/readonly.css">\n'
                     '<link rel="stylesheet" href="/static/sprint.css">\n</head>', 1)
            .replace('W2.67-16 · WASD 驾驶 + 右键点选导航 · Motion Arbiter 统一出口', banner, 1)
            .encode('utf-8'))


def asset_type(name):
    return ('text/css' if name.endswith('.css') else 'text/javascript') + '; charset=utf-8'


def finite(value):
    if type(value) is int:
        return abs(value) <= 2**53
    return type(value) is float and math.isfinite(value)


def pose_m(pose):
    x, y = pose['x_mm'], pose['y_mm']
    if not finite(x) or not finite(y):
        raise ValueError('坐标不可用')
    return [x / 1000, y / 1000]


def placement_inputs(context, status, live_grid):
    """Only use a bound occupancy grid and recent map->base_link robot pose."""
    rid = status.get('run_id')
    if not rid or context.get('run_id') != rid or live_grid.get('run_id') != rid:
        raise ValueError('地图不属于当前运行')
    if (status.get('source'), live_grid.get('source'), live_grid.get('frame_id')) != ('LIVE', 'LIVE', 'map'):
        raise ValueError('实况占据栅格不可用')
    if (status.get('system') or {}).get('stop_latched'):
        raise ValueError('安全停止已锁存，不能放置')
    width, height = live_grid['width'], live_grid['height']
    resolution = live_grid['resolution_m']
    origin = live_grid['origin']
    if (type(width) is not int or type(height) is not int or not 0 < width * height <= 2_000_000
            or min(width, height) < 1 or not finite(resolution) or resolution <= 0
            or len(origin) != 3 or not all(map(finite, origin)) or abs(origin[2]) > 1e-6):
        raise ValueError('地图尺寸或坐标系不可用')
    raw = base64.b64decode(live_grid['cells_b64'], validate=True)
    expected = 'sha256:' + sha256(raw).hexdigest()[:16]
    base_map = context['map']
    # The operator hashes geometry + cells; the collector hashes cells only.
    # Match each version to its own contract, then compare the actual bytes.
    occupancy = base_map['occupancy']
    if (len(raw) != width * height or live_grid.get('version') != expected
            or not context.get('map_digest')
            or (status.get('map') or {}).get('version') != context['map_digest']
            or base_map.get('frame_id') != 'map'
            or len(occupancy) != len(raw) or any(type(v) is not int or not -1 <= v <= 100 for v in occupancy)
            or bytes(v & 255 for v in occupancy) != raw
            or (base_map['width'], base_map['height']) != (width, height)
            or abs(base_map['resolution_mm'] - resolution * 1000) > 0.51
            or any(abs(base_map[f'origin_{axis}_mm'] - value * 1000) > 0.51
                   for axis, value in zip('xy', origin[:2]))):
        raise ValueError('当前地图版本或坐标不一致')
    telemetry = status.get('telemetry') or {}
    robot = telemetry.get('pose') or {}
    ages = (telemetry.get('produced_age_ms'), robot.get('age_ms'))
    if (telemetry.get('run_id') != rid or telemetry.get('source') != 'LIVE'
            or telemetry.get('available') is not True or robot.get('frame_id') != 'map'
            or not all(finite(age) and age >= 0 for age in ages) or sum(ages) > 1200):
        raise ValueError('机器人位姿不够新，暂不能放置')
    racks, stations = context['racks'], context['stations']
    if not racks or not stations:
        raise ValueError('货架或观察站保护区不可用')
    rects = [[r['footprint'][key] / 1000 for key in ('x_min_mm', 'y_min_mm', 'x_max_mm', 'y_max_mm')]
             for r in racks]
    motion = status.get('robot') or {}
    velocity = motion.get('velocity') or {}
    stationary = ((status.get('system') or {}).get('restful') is True
                  and motion.get('owner') is None
                  and finite(velocity.get('linear')) and finite(velocity.get('angular'))
                  and abs(velocity['linear']) < 0.01 and abs(velocity['angular']) < 0.02)
    circles = [[*pose_m(context['home']), 0.4], [*pose_m(robot), 0.38 if stationary else 0.95]]
    circles.extend([*pose_m(station['pose']), 0.4] for station in stations)
    grid = {'width': width, 'height': height, 'resolution_m': resolution, 'origin_xy': origin[:2],
            'cells': [value if value < 128 else value - 256 for value in raw]}
    return grid, {'rects': rects, 'circles': circles}


class ObstacleGate:
    """Serialize confirmation and acknowledgement for the existing single pallet."""
    def __init__(self, *, clock=monotonic, timeout_s=OBSTACLE_PENDING_S):
        self.lock = Lock()
        self.pending = None
        self.clock = clock
        self.timeout_s = timeout_s

    def refresh_pending(self, status, readback):
        if not self.pending:
            return
        run_id, command, sent_at, expires = self.pending
        if run_id != status.get('run_id') or self.clock() >= expires:
            self.pending = None
            return
        for row in readback.get('timeline') or []:
            if row.get('event') not in OBSTACLE_TERMINAL[command]:
                continue
            if readback.get('protocol') == 2 or 'requested_at' in row:
                matches = row.get('requested_at') == sent_at
            else:
                # Earlier candidates and the archived MOCK fixture used wall only.
                matches = finite(row.get('wall')) and row['wall'] >= sent_at
            if matches:
                self.pending = None
                return

    def perform(self, payload, status_fn, context_fn, grid_fn, send):
        op = payload.get('op')
        if op not in ('check', 'spawn', 'remove'):
            return {'ok': False, 'error': '不支持的障碍操作'}
        with self.lock:
            status = status_fn()
            if payload.get('run_id') != status.get('run_id'):
                return {'ok': False, 'error': '运行已变化，请重新选择'}
            readback = status.get('obstacle') or {}
            self.refresh_pending(status, readback)
            if readback.get('protocol') == 2:
                if not readback.get('agent_ready') or (status.get('system') or {}).get('stop_latched'):
                    return {'ok': False, 'error': '障碍代理未就绪或 STOP 已锁存'}
                if op != 'remove' and not readback.get('datum_valid'):
                    return {'ok': False, 'error': '代理 datum 与当前运行地图不一致'}
                if op == 'remove' and payload.get('entity') not in [row.get('entity') for row in readback.get('instances', [])]:
                    return {'ok': False, 'error': '当前障碍已变化，请重新选择'}
            if self.pending or readback.get('status') in ('SPAWNING', 'REMOVING'):
                return {'ok': False, 'error': '等待现有障碍操作完成'}
            if op == 'remove':
                entity = payload.get('entity')
                if entity not in [row.get('entity') for row in readback.get('instances', [])]:
                    return {'ok': False, 'error': '当前没有可移除的障碍'}
                answer = send({'run_id': status['run_id'], 'op': op, 'entity': entity})
            else:
                pose = payload.get('pose_map')
                if not isinstance(pose, list) or len(pose) != 2 or not all(map(finite, pose)):
                    return {'ok': False, 'error': '请在地图内选一个有效位置'}
                if payload.get('yaw', 0) != 0:
                    return {'ok': False, 'error': '仅支持轴对齐的障碍占地'}
                instances = readback.get('instances') or []
                names = ('c6_dynamic_obstacle', 'c6_dynamic_obstacle_2', 'c6_dynamic_obstacle_3')
                entity = next((name for name in names if name not in {row.get('entity') for row in instances}), None)
                if not entity or not readback.get('status'):
                    return {'ok': False, 'error': '障碍数量已满或服务尚未就绪'}
                pose = [round(value, 3) for value in pose]
                try:
                    grid, protected = placement_inputs(context_fn(), status, grid_fn())
                    for item in instances:
                        x, y = item['pose_map']
                        protected['rects'].append([x - 0.20, y - 0.20, x + 0.20, y + 0.20])
                    result = validate_placement(pose, grid, protected)
                except (ImportError, AttributeError, KeyError, OSError, TypeError, ValueError) as error:
                    return {'ok': False, 'error': f'无法验证放置区域：{error}'}
                if not result.get('ok'):
                    reason = str(result.get('reason') or '位置不可用')
                    return {'ok': False, 'reason': reason, 'error': reason}
                if op == 'check':
                    return {'ok': True, 'reason': None, 'pose_map': pose}
                answer = send({'run_id': status['run_id'], 'op': op, 'entity': entity, 'pose_map': pose, 'yaw': 0.0})
            requested_at = (answer.get('request') or {}).get('requested_at')
            if answer.get('ok') and finite(requested_at):
                self.pending = status['run_id'], op, requested_at, self.clock() + self.timeout_s
            return answer


class CandidateRoutes:
    """The base handler still owns motion routes, Host/Origin, and evidence."""
    def send_header(self, name, value):
        if name == 'Content-Security-Policy':
            value += "; media-src 'self' blob:"
        return super().send_header(name, value)

    def do_POST(self):
        if urlsplit(self.path).path != WAV_ROUTE:
            return super().do_POST()
        if not self.guard_origin():
            self.close_connection = True
            return
        try:
            payload = self.body(limit=2048)
        except (OSError, ValueError, TypeError):
            self.close_connection = True
            return self.write({'error': '无效的本地语音请求'}, status=400)
        return write_voice(self, payload)

    def do_GET(self):
        if not self.local():
            return self.write({'error': 'host rejected'}, status=403)
        url = urlsplit(self.path)
        path = url.path
        try:
            if path == '/':
                return self.write(sprint_page((BASE_WEB / 'index.html').read_bytes()), 'text/html; charset=utf-8')
            if path.startswith('/static/'):
                name = path[len('/static/'):]
                if name in CANDIDATE_ASSETS:
                    asset = CANDIDATE_ASSETS[name]
                    return self.write(asset.read_bytes(), asset_type(name))
            if path == '/api/w2/status':
                return self.write(public_status(self.status_today()))
            if path in (SLOTS_ROUTE, PHOTO_ROUTE):
                status = self.status_today()
                snapshot = self.observations.snapshot(status, self.bench.context_payload())
                path_photo = self.observations.photo(url.query, snapshot) if path == PHOTO_ROUTE else None
                # Refuse a response generated under a task selection that changed during IO.
                if selected_task(self.status_today()) != snapshot['task_id']:
                    raise ValueError('当前任务已切换，请刷新')
                if path == PHOTO_ROUTE:
                    if path_photo is None:
                        return self.write({'error': '未找到此任务照片'}, status=404)
                    return self.write(path_photo.read_bytes(), 'image/jpeg')
                return self.write(snapshot)
        except (TypeError, KeyError, ValueError, OSError) as error:
            return self.write({'error': str(error)}, status=404 if path == PHOTO_ROUTE else 503)
        return super().do_GET()

    def on_obstacle(self, payload):
        def grid():
            return json.loads((self.bench.run / 'telemetry/map.json').read_text(encoding='utf-8'))

        def status():
            result = self.status_today()
            receipt = json.loads((self.bench.run / 'telemetry/obstacle_demo.json').read_text(encoding='utf-8'))
            if receipt.get('run_id') == result.get('run_id'):
                result.setdefault('obstacle', {})['instances'] = receipt.get('instances') or []
            return result

        return self.obstacle_gate.perform(payload, status, self.bench.context_payload,
                                          grid, super().on_obstacle)


def install(candidate):
    candidate.observations = Observations(candidate.bench.run)
    candidate.obstacle_gate = ObstacleGate()
