"""Adapters for existing W2.17-B endpoints. Commit still belongs to the workbench."""
from time import monotonic
import logging
import os
from threading import local
from urllib.parse import parse_qs, urlsplit

from readiness import MODES, collect
from support import read


class Admission:
    # Per-request receipt: no lock is held while sampling or waiting on sockets.
    _gate_local = local()

    def _checked_admission(self, mode, *, resume=False):
        self._gate_local.receipt = None
        try:
            if not self._run_identity()[0]:
                return {'ok': False, 'error': '运行身份不一致或缺失'}
            gate = self.admission(mode, resume=resume)
            denied = self.denial(gate)
        except Exception:
            logging.exception('Readiness check failed for %s', mode)
            return {'ok': False, 'error': '无法检查系统就绪状态，请重试'}
        if denied:
            return denied
        if gate.get('run_id') != self.run.name or gate.get('mode') != mode:
            return {'ok': False, 'error': '运行身份不匹配'}
        self._gate_local.receipt = (self, gate)
        if not self._receipt_current(mode):
            self._gate_local.receipt = None
            return {'ok': False, 'error': '准入快照过期或控制状态已变化，请重试'}
        return None

    def _receipt_current(self, mode):
        pair = getattr(self._gate_local, 'receipt', None)
        if not pair or pair[0] is not self:
            return False
        gate = pair[1]
        sample = gate.get('sampled_monotonic')
        return (gate.get('mode') == mode and gate.get('run_id') == self.run.name == os.environ.get('W260_RUN_ID')
                and type(sample) in (int, float) and 0 <= monotonic() - sample <= .25
                and gate.get('mode_generation') == self.generation
                and self.mode == ('TELEOP' if mode == 'MAP_NAV' else 'PATROL')
                and not self.switch.get('busy') and not self.stop_latched() and not self.sessions)

    def patrol_command(self, op, *args, **kwargs):
        if op in ('start', 'resume', 'resume_home') and not self._receipt_current('AUTO_PATROL'):
            raise RuntimeError('准入快照过期或控制状态已变化，请重试')
        return super().patrol_command(op, *args, **kwargs)

    def ai_start(self, *args, **kwargs):
        return {'ok': False, 'error': '旧 AI 任务入口已停用'}

    def map_navigation_admission(self):
        denied = self._checked_admission('MAP_NAV')
        if denied:
            return denied
        with self.lock:
            if not self._receipt_current('MAP_NAV'):
                return {'ok': False, 'error': '准入快照过期或控制状态已变化，请重试'}
        return None

    def _run_identity(self):
        expected = os.environ.get('W260_RUN_ID')
        meta = read(self.run / 'run_meta.json', 65536)
        preflight = read(self.run / 'c2-preflight.json', 256 * 1024)
        valid = bool(expected and self.run.name == expected == meta.get('run_id')
                     == preflight.get('run_id'))
        return valid, preflight

    def admission(self, mode, *, resume=False):
        valid, preflight = self._run_identity()
        gate = collect(self, mode, resume=resume)
        checks = gate['checks']
        checks.extend([
            {'check': 'run_identity', 'state': 'PASS' if valid else 'FAIL',
             'required': True, 'blocks': not valid,
             'reason': None if valid else '运行目录、启动预检或运行身份缺失或不一致'},
            {'check': 'c2_preflight', 'state': 'PASS' if preflight.get('ok') is True else 'FAIL',
             'required': True, 'blocks': preflight.get('ok') is not True,
             'reason': (None if preflight.get('ok') is True else
                        preflight.get('failed') or '未收到 C2 启动预检通过回执')},
        ])
        if any(row['blocks'] for row in checks):
            gate['status'] = 'BLOCKED'
        return gate

    @staticmethod
    def denial(gate):
        failures = [row for row in gate['checks'] if row['blocks']]
        if failures:
            return {'ok': False, 'error': '运行未就绪：' + '、'.join(row['check'] for row in failures),
                    'readiness': gate}
        return None

    def task_patrol_start(self, stations=None, label=None, *, payload=None):
        denied = self._checked_admission('AUTO_PATROL')
        return denied or super().task_patrol_start(stations, label, payload=payload)

    def patrol_action(self, op):
        if op == 'resume':
            denied = self._checked_admission('AUTO_PATROL', resume=True)
            if denied:
                return denied
        try:
            return super().patrol_action(op)
        except RuntimeError as exc:
            return {'ok': False, 'error': str(exc)}

    def teleop_claim(self, source, client):
        gate = self.admission('MANUAL')
        return self.denial(gate) or super().teleop_claim(source, client)


class ReadinessRoute:
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path != '/api/w2/readiness':
            return super().do_GET()
        if not self.local():
            return self.write({'error': 'host rejected'}, status=403)
        try:
            query = parse_qs(url.query, strict_parsing=True, max_num_fields=1)
            mode, = query['mode']
            if mode not in MODES:
                raise ValueError
        except (KeyError, ValueError):
            return self.write({'error': 'expected a single readiness mode'}, status=400)
        try:
            return self.write(self.bench.admission(mode))
        except Exception:
            logging.exception('Readiness snapshot failed for %s', mode)
            return self.write({'status': 'ERROR', 'error': '就绪检查异常，请重新检查'}, status=503)
