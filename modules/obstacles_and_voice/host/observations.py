"""Bind the W2.67-18 evidence contract to a single selected LIVE task."""
from pathlib import Path
import re
import sys
from threading import Lock
from urllib.parse import parse_qs

ROUND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROUND.parent / 'gateway_adapters/host'))
from slot_observations import PHOTO_ROUTE, SCHEMA, build_snapshot, resolve_photo  # noqa: E402

TASK = re.compile(r'[0-9a-f]{32}')
TERMINALS = {'COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME', 'FAILED', 'ERROR', 'STOPPED'}
TRACKED = ('inventory.json', 'patrol/observations.json', 'patrol/raw/meta.jsonl')


def selected_task(status):
    """Return the current mode's task; retain a uniquely paused task in TELEOP."""
    candidates = {mode: status.get(mode.lower()) or {} for mode in ('PATROL', 'AI')}

    def identity(row):
        value = row.get('task_id')
        return value if isinstance(value, str) and TASK.fullmatch(value) else None

    mode = (status.get('mode') or {}).get('current')
    if mode in candidates:
        return identity(candidates[mode])
    paused = [identity(row) for row in candidates.values()
              if row.get('pause_ready') or row.get('home_paused') or row.get('phase') == 'PAUSED']
    paused = set(filter(None, paused))
    return next(iter(paused)) if len(paused) == 1 else None


def public_status(status):
    return {**status, 'task_id': selected_task(status), 'slot_source': 'LIVE_ARUCO'}


def empty_snapshot(run_id, task_id, slot_ids):
    return {'schema': SCHEMA, 'run_id': run_id, 'task_id': task_id, 'source': 'LIVE_ARUCO',
            'slots': [{'slot_id': name, 'status': 'UNOBSERVED', 'reason': 'NOT_OBSERVED',
                       'color': {'state': 'NOT_APPLICABLE', 'name': None, 'source': None},
                       'observation': None,
                       'recognition': {'object_id': None, 'marker_id': None, 'confidence': None},
                       'photo': None} for name in slot_ids]}


def catalog_slots(context, run_id):
    if context.get('run_id') != run_id:
        raise ValueError('目录不属于当前运行')
    rows = context.get('slots') or []
    ids = [item['slot_id'] for item in rows]
    if not ids or not all(isinstance(s, str) and s for s in ids) or len(ids) != len(set(ids)):
        raise ValueError('货位目录未就绪')
    return tuple(ids)


def file_stamps(root):
    result = []
    for name in TRACKED:
        try:
            value = (root / name).stat()
            result.append((value.st_mtime_ns, value.st_size))
        except FileNotFoundError:
            result.append(None)
    return tuple(result)


class Observations:
    def __init__(self, run):
        self.run = Path(run).resolve()
        self.cache = None
        self.lock = Lock()

    def snapshot(self, status, context):
        rid, task = status.get('run_id'), selected_task(status)
        if rid != self.run.name:
            raise ValueError('运行已变化')
        ids = catalog_slots(context, rid)
        if task is None:
            return empty_snapshot(rid, None, ids)
        base = self.run / 'tasks' / task
        with self.lock:
            for _ in range(2):
                stamps = file_stamps(base)
                key = (task, ids, stamps)
                if self.cache and self.cache[0] == key:
                    return self.cache[1]
                snap = build_snapshot(self.run, task, list(ids))
                if file_stamps(base) != stamps:
                    continue
                if (snap.get('schema'), snap.get('run_id')) != (SCHEMA, rid):
                    raise ValueError('观测数据归属不一致')
                if snap.get('task_id') is None and snap.get('source') == 'MOCK':
                    # The W2.67-18 builder returns its degraded shape before a
                    # valid task commit. Never forward that as real evidence.
                    snap = empty_snapshot(rid, task, ids)
                if (snap.get('task_id'), snap.get('source')) != (task, 'LIVE_ARUCO'):
                    raise ValueError('观测任务已变化')
                self.cache = key, snap
                return snap
        raise ValueError('观测正在提交，请稍候刷新')

    def photo(self, query, snapshot):
        keys = ('run_id', 'slot_id', 'capture_id')
        if len(query) > 512 or snapshot.get('run_id') != self.run.name:
            return None
        try:
            args = parse_qs(query, keep_blank_values=True, max_num_fields=len(keys), strict_parsing=True)
            if set(args) != set(keys) or any(len(args[key]) != 1 for key in keys):
                return None
            return resolve_photo(snapshot, self.run, *(args[key][0] for key in keys))
        except (ValueError, OSError):
            return None
