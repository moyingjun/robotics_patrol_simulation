"""Bind a rules-derived inspection to the existing single-use PATROL receipt."""
from copy import deepcopy
from hashlib import sha256
import json
from threading import Lock
from uuid import uuid4


RESULT_STATES = {'COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME', 'FAILED', 'ERROR', 'STOPPED'}


def identity(snapshot):
    return sha256(json.dumps(snapshot, sort_keys=True, separators=(',', ':'),
                             allow_nan=False).encode()).hexdigest()


class RecheckFlow:
    # Workbench STOP/mode/plan locks remain independent of the recheck API lock.
    def __init__(self, *, origin, status, context, snapshot, preview, start, persist=None):
        if origin not in ('LIVE', 'MOCK'):
            raise ValueError('此数据源不能创建补检任务')
        self.origin = origin
        self.status = status
        self.context = context
        self.snapshot = snapshot
        self.preview = preview
        self.start = start
        self.persist = persist
        self.lock = Lock()
        self.offer = None
        self.last = None

    def bind(self, run_id):
        status = self.status()
        mode = status.get('mode') or {}
        if (status.get('source') != self.origin or status.get('run_id') != run_id
                or mode.get('current') != 'PATROL' or (mode.get('switch') or {}).get('busy')
                or (status.get('system') or {}).get('stop_latched')):
            raise ValueError('自动巡检模式、运行来源或安全状态已变化')
        task_id = status.get('task_id')
        if not task_id or not any(row.get('run_id') == run_id and row.get('task_id') == task_id
                and row.get('state') in RESULT_STATES for row in status.get('reports', [])):
            raise ValueError('当前运行尚无已归档巡检任务可用于补检')
        context = self.context()
        snapshot = self.snapshot(status, context)
        version = (status.get('map') or {}).get('version')
        if (not isinstance(version, str) or not version or context.get('map_digest') != version
                or context.get('run_id') != run_id or snapshot.get('run_id') != run_id
                or snapshot.get('task_id') != task_id
                or snapshot.get('source') != ('LIVE_ARUCO' if self.origin == 'LIVE' else 'MOCK')):
            raise ValueError('地图或已归档观测归属不一致')
        return context, snapshot, (run_id, task_id, version, identity(snapshot))

    def request(self, payload):
        with self.lock:
            op = payload.get('op')
            run_id = payload.get('run_id')
            if op == 'preview' and set(payload) == {'op', 'run_id', 'text'}:
                self.offer = None
                text = payload['text']
                if not isinstance(text, str) or not 1 <= len(text.strip()) <= 200:
                    raise ValueError('请输入 1–200 字的补检要求')
                context, snapshot, binding = self.bind(run_id)
                try:
                    from modules.session_launch.host.recheck_intent import (
                        NoRecheckTargets, resolve_intent,
                    )
                except ImportError:
                    from recheck_intent import NoRecheckTargets, resolve_intent
                try:
                    intent = resolve_intent(text, context, snapshot)
                except NoRecheckTargets as exc:
                    return {'ok': False, 'status': 'NO_ACTION', 'origin': self.origin,
                            'error': str(exc), 'intent': exc.intent}
                stations = [row['internal_id'] for row in intent['stations']]
                draft = {'run_id': run_id, 'draft_id': uuid4().hex, 'revision': 0}
                answer = self.preview(stations, draft)
                if answer.get('ok') is not True:
                    return {'ok': False, 'error': answer.get('error') or '路径尚不可用'}
                receipt = answer['preview']
                if (receipt.get('run_id') != run_id or receipt.get('mode') != 'PATROL'
                        or receipt.get('draft_id') != draft['draft_id'] or receipt.get('revision') != draft['revision']
                        or receipt.get('map_version') != binding[2] or receipt.get('phase') != 'PREVIEW'
                        or receipt.get('return_home') is not True or not receipt.get('task_id')
                        or not receipt.get('preview_id')):
                    raise ValueError('路径预览与本次补检不一致')
                if self.bind(run_id)[2] != binding:
                    raise ValueError('规划时观测已变化，请重新预览')
                self.offer = (binding, intent, stations, {key: receipt[key] for key in (
                    'run_id', 'draft_id', 'revision', 'task_id', 'preview_id', 'generation')},
                    text.strip())
                public = {key: receipt[key] for key in ('run_id', 'preview_id', 'legs', 'length_m', 'return_home')}
                return {'ok': True, 'origin': self.origin, 'intent': intent, 'preview': public,
                        'planner': 'NAV2' if self.origin == 'LIVE' else 'MOCK'}
            if op == 'confirm' and set(payload) == {'op', 'run_id', 'preview_id'}:
                offer = self.offer
                if not offer or offer[0][0] != run_id or offer[3]['preview_id'] != payload['preview_id']:
                    raise ValueError('这份补检预览已失效，请重新预览')
                self.offer = None
                binding, intent, stations, receipt = offer[:4]
                original_text = offer[4] if len(offer) > 4 else None
                if self.bind(run_id)[2] != binding:
                    raise ValueError('观测或地图已变化，请重新预览')
                answer = self.start(stations, receipt)
                if answer.get('ok') is not True:
                    return {'ok': False, 'status': 'REJECTED',
                            'error': answer.get('error') or '既有巡检引擎未接收任务'}
                if answer.get('task_id') != receipt['task_id']:
                    raise RuntimeError('巡检引擎返回了不同任务；请通过工作台查看任务状态，不要重复提交')
                detail = {'run_id': run_id, 'task_id': receipt['task_id'], 'origin': self.origin,
                          'source_task_id': binding[1], 'text': original_text,
                          'intent': deepcopy(intent),
                          'route_preview_id': receipt['preview_id'], 'command_seq': answer.get('command_seq')}
                self.last = detail
                warning = None
                if self.persist:
                    try:
                        self.persist(detail)
                    except OSError:
                        warning = '巡检已接收，但补检关联记录未写入磁盘。'
                return {'ok': True, 'status': 'QUEUED', 'task_id': detail['task_id'],
                        'origin': self.origin, 'warning': warning}
            raise ValueError('无效的补检操作')

    def execution(self, status, patrol):
        last = self.last
        if not last or (status.get('run_id'), status.get('source')) != (last['run_id'], self.origin):
            return None
        execution = {key: last[key] for key in ('run_id', 'task_id', 'origin')}
        seq, seen = last['command_seq'], patrol.get('seq_seen')
        # The worker may reject before assigning the new task ID. Match its
        # command sequence so a prior task's rejection can't be misattributed.
        if seq is not None and seen == seq and patrol.get('state') == 'REJECTED':
            return {**execution, 'status': 'REJECTED',
                    'error': patrol.get('error') or '巡检执行器拒绝了补检任务'}
        if patrol.get('task_id') == last['task_id']:
            return {**execution, 'status': 'ACKNOWLEDGED'}
        if isinstance(seq, int) and isinstance(seen, int) and seen > seq:
            return {**execution, 'status': 'UNCONFIRMED',
                    'error': '未能确认巡检执行器是否接收，请查看巡检状态'}
        return {**execution, 'status': 'QUEUED'}

    def result(self, status, snapshot):
        """Use only this run/task's normalized evidence and terminal report."""
        last = self.last
        if not last or (status.get('run_id'), status.get('task_id')) != (last['run_id'], last['task_id']):
            return None
        if (snapshot.get('run_id'), snapshot.get('task_id')) != (last['run_id'], last['task_id']):
            return None
        report = next((row for row in status.get('reports', []) if row.get('run_id') == last['run_id']
                       and row.get('task_id') == last['task_id'] and row.get('state') in RESULT_STATES), None)
        observed = {row['slot_id']: row for row in snapshot.get('slots', [])}
        rows, target_results = [], []
        for target in last['intent']['target_results']:
            if target['disposition'] == 'SKIPPED':
                target_results.append(target)
                continue
            row = observed.get(target['slot_id'])
            if row is None:
                outcome = 'NO_OBSERVATION' if report else 'AWAITING_OBSERVATION'
                target_results.append({'slot_id': target['slot_id'], 'disposition': outcome})
                continue
            rows.append(row)
            target_results.append({**row, 'disposition': 'RESULT'})
        return {'run_id': last['run_id'], 'task_id': last['task_id'], 'origin': self.origin,
                'terminal': report.get('state') if report else None, 'targets': rows,
                'requested_count': last['intent']['requested_count'], 'target_results': target_results}
