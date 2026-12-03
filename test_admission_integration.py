"""Exercise the isolated gateway's real methods with mocked I/O; no ROS."""
import os
from pathlib import Path
import sys
from threading import Lock, RLock
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'artifacts/w2_67_25/host'))
import gateway_candidate as gateway
import admission


class Base:
    def task_patrol_start(self, *args, payload=None, **kwargs):
        self.sent.append('patrol')
        return {'ok': True, 'task_id': (payload or {}).get('task_id')}
    def stop(self):
        self.sent.append('stop')
        return {'ok': True}


class Bench(admission.Admission, Base):
    def __init__(self):
        self.run = Path('run_a')
        self.mode = 'PATROL'
        self.generation = 1
        self.patrol_seq = 42
        self.switch = {}
        self.sessions = {}
        self.lock = RLock()
        self.sent = []
        self.context_payload = Mock()
    def stop_latched(self):
        return False


class ActualPaths(unittest.TestCase):
    def setUp(self):
        self.env = patch.dict(os.environ, {'W260_RUN_ID': 'run_a'})
        self.env.start()
        self.addCleanup(self.env.stop)
        self.identity = patch.object(admission, 'read', return_value={'run_id': 'run_a'})
        self.mock_read = self.identity.start()
        self.addCleanup(self.identity.stop)
        self.b = Bench()
        self.blocked = False
        self.calls = []
        self.b.admission = Mock(side_effect=self.gate)

    def gate(self, mode, **kwargs):
        self.calls.append(mode)
        return {'run_id': 'run_a', 'mode': mode,
                'checks': [{'check': 'costmap', 'blocks': self.blocked}],
                'mode_generation': 1, 'sampled_monotonic': monotonic()}

    def test_preflight_snapshot_blocks_failed_c2(self):
        self.mock_read.return_value = {'run_id': 'run_a', 'ok': False, 'failed': ['scan']}
        with patch.object(admission, 'collect', return_value={'status': 'READY', 'checks': []}):
            gate = admission.Admission.admission(self.b, 'AUTO_PATROL')
        checks = {row['check']: row for row in gate['checks']}
        self.assertEqual(gate['status'], 'BLOCKED')
        self.assertTrue(checks['c2_preflight']['blocks'])
        self.assertEqual(checks['c2_preflight']['reason'], ['scan'])
        self.assertFalse(checks['run_identity']['blocks'])

    def test_map_navigation_can_start_without_inspection_camera(self):
        from readiness import COMMON, NAV_ONLY, Fact, evaluate
        facts = {key: Fact(True, 'test', 10) for key in COMMON | NAV_ONLY}
        for key in ('camera', 'vision'):
            facts.pop(key)
        self.assertEqual(evaluate('MAP_NAV', 'run_a', facts, 10)['status'], 'DEGRADED')
        self.assertEqual(evaluate('AUTO_PATROL', 'run_a', facts, 10)['status'], 'BLOCKED')

    def test_auto_patrol_accepts_and_refuses(self):
        self.assertTrue(self.b.task_patrol_start()['ok'])
        self.blocked = True
        self.assertFalse(self.b.task_patrol_start()['ok'])
        self.assertEqual(self.b.sent, ['patrol'])
        self.assertEqual(self.calls, ['AUTO_PATROL', 'AUTO_PATROL'])

    def recheck_flow(self):
        handler = object.__new__(gateway.Handler)
        handler.bench = self.b
        flow = handler.make_flow()
        flow.bind = Mock(return_value=(None, None, ('run_a', 'old', 'map', 'identity')))
        flow.offer = (('run_a', 'old', 'map', 'identity'), {}, ['view:A'],
                      {'task_id': 'a' * 32, 'preview_id': 'p'})
        flow.persist = Mock()
        return flow

    def test_recheck_confirm_uses_same_gate(self):
        self.blocked = True
        flow = self.recheck_flow()
        answer = flow.request({'op': 'confirm', 'run_id': 'run_a', 'preview_id': 'p'})
        self.assertFalse(answer['ok'])
        self.assertEqual(self.calls, ['AUTO_PATROL'])
        self.assertEqual(self.b.sent, [])

    def test_recheck_confirm_dispatches_after_admission(self):
        flow = self.recheck_flow()
        answer = flow.request({'op': 'confirm', 'run_id': 'run_a', 'preview_id': 'p'})
        self.assertTrue(answer['ok'])
        self.assertEqual(answer['task_id'], 'a' * 32)
        self.assertEqual(self.calls, ['AUTO_PATROL'])
        self.assertEqual(self.b.sent, ['patrol'])
        flow.persist.assert_called_once()

    def map_confirm(self):
        self.b.mode = 'TELEOP'
        self.b.manual_lock, self.b.manual_op_lock = RLock(), Lock()
        plan = {'plan_id': 'p', 'plan_hash': 'h', 'map_version': 'm', 'revision': 1,
                'start_pose': {}, 'goal_pose': {}}
        self.b.manual_nav = {'phase': 'PREVIEW', 'plan': plan}
        self.b._manual_gate = lambda: None
        self.b._manual_wait_restful = lambda *_: ({'phase': 'preview'}, None)
        self.b.operator = SimpleNamespace(call=Mock(return_value={'ok': True}))
        self.b._event = Mock()
        return gateway.patched_backend.Workbench.manual_confirm(
            self.b, {k: plan[k] for k in ('plan_id', 'plan_hash', 'map_version', 'revision')})

    def test_map_confirm_checks_before_operator(self):
        self.blocked = True
        self.assertFalse(self.map_confirm()['ok'])
        self.assertEqual(self.calls, ['MAP_NAV'])
        self.b.operator.call.assert_not_called()

    def test_map_confirm_dispatches_after_admission(self):
        self.assertEqual(self.map_confirm(), {'ok': True, 'phase': 'NAVIGATING'})
        self.assertEqual(self.calls, ['MAP_NAV'])
        self.b.operator.call.assert_called_once()
        payload = self.b.operator.call.call_args.args[0]
        self.assertEqual((payload['op'], payload['run_id'], payload['plan_id']),
                         ('confirm', 'run_a', 'p'))

    def test_identity_mismatch_refuses_and_stop_is_independent(self):
        for rows in (({'run_id': 'bad'}, {'run_id': 'run_a'}),
                     ({'run_id': 'run_a'}, {'run_id': 'bad'}), ({}, {})):
            self.mock_read.side_effect = rows
            self.assertFalse(self.b.task_patrol_start()['ok'])
        self.b.admission.assert_not_called()
        self.mock_read.side_effect = None
        self.mock_read.return_value = {'run_id': 'run_a'}
        self.b.admission.side_effect = TimeoutError('gate unavailable')
        with self.assertLogs(level='ERROR'):
            self.assertFalse(self.b.task_patrol_start()['ok'])
        self.assertTrue(self.b.stop()['ok'])
        self.assertEqual(self.b.sent, ['stop'])

    def test_gate_result_from_other_run_is_refused(self):
        self.b.admission = Mock(return_value={'run_id': 'other', 'mode': 'AUTO_PATROL', 'checks': []})
        self.assertFalse(self.b.task_patrol_start()['ok'])
        self.assertEqual(self.b.sent, [])

    def test_stale_receipt_blocks_patrol_recheck_and_map(self):
        def stale(mode, **kwargs):
            row = self.gate(mode, **kwargs)
            row['sampled_monotonic'] -= 1
            return row

        self.b.admission = Mock(side_effect=stale)
        self.assertFalse(self.b.task_patrol_start()['ok'])
        flow = self.recheck_flow()
        self.assertFalse(flow.request({'op': 'confirm', 'run_id': 'run_a', 'preview_id': 'p'})['ok'])
        self.assertFalse(self.map_confirm()['ok'])
        self.b.operator.call.assert_not_called()
        self.assertTrue(self.b.stop()['ok'])
        self.assertEqual(self.b.sent, ['stop'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
