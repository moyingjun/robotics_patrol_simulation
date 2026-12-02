"""Two-round session test driving the REAL _run_session/_mission/_reconcile chain.

The existing two-round orchestration test patches _execute_one, so it proves
seed/sequence bookkeeping only. This file patches the Gazebo RPC boundary
(build_layout/apply_layout/apply_tasks) and the navigation boundary (a scripted
FakePatrol) instead, so the real work-order -> repair -> recheck -> closure
chain runs twice inside one session.

Provenance guard: observations carry source='real_robot_camera' exactly like
live captures; fixture truth never enters as a vision record.
"""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from business_cycle import BusinessCycle, ROOT
from cycle_domain import CELLS


class FakeRobot:
    def __init__(self):
        self.manual = False
        self.active = []
        self.is_stopped = True
        self.ages = {name: .05 for name in ('camera', 'clock', 'scan', 'odom')}

    def stopped(self):
        return self.is_stopped

    def snapshot(self):
        return {'active_actions': list(self.active), 'ages': dict(self.ages),
                'manual': self.manual, 'velocity': [0., 0.]}


class ScriptedPatrol:
    """Fakes the navigation+camera boundary. Each queued script is the list of
    (cabinet, observed_map) captures for ONE mission stage, played back in order
    through a worker thread, exactly like the real patrol object's lifecycle."""

    def __init__(self, cycle_ref):
        self.lock = threading.RLock()
        self.manual_lock = None
        self.current = {'state': 'idle'}
        self.thread = None
        self.script = []
        self.missions = []
        self.cycle_ref = cycle_ref
        self.folder = Path(tempfile.mkdtemp(prefix='patrol_nav_'))

    def start(self, places, inspection_mode=None, cycle_token=None, **kwargs):
        assert not self.thread or not self.thread.is_alive(), 'patrol overlapped'
        self.missions.append(list(places))
        index = len(self.missions)
        captures = self.script.pop(0)
        stamp_base = 1000.0 * index
        round_id = f'round-{index}'
        # The real patrol registers the mission synchronously and returns its
        # identity; completion arrives later on the worker thread. The fake must
        # follow the same lifecycle or _mission sees a dict without mission_id.
        self.current = {'mission_id': f'synthetic-mission-{index}',
                        'state': 'navigating', 'observations': [], 'error': None,
                        'motion_confirmed_stopped': False,
                        'destination': places[-1] if places else None}

        def worker():
            try:
                time.sleep(.05)
                observations = []
                for order, (cabinet, observed_map) in enumerate(captures):
                    observations.append(self.cycle_ref['observation_builder'](
                        cabinet, observed_map, round_id=f'{round_id}-p{order}',
                        stamp=stamp_base + order))
                self.current.update({'state': 'completed',
                                     'motion_confirmed_stopped': True,
                                     'observations': observations, 'error': None})
            except Exception:
                # A silent worker death reads as "mission never reported" and
                # masks the real cause behind a KeyError('mission_id').
                import traceback
                traceback.print_exc()
                self.current.update({'state': 'worker_error',
                                     'error': 'worker traceback on stderr'})
        self.thread = threading.Thread(target=worker, daemon=True)
        self.thread.start()
        return self.current['mission_id']

    def owner(self, active, reason='mission'):
        pass

    def stop(self):
        pass

    def wait_stopped(self):
        return True


def plan_copy():
    return json.loads((ROOT / 'config' / 'cabinet_plan.json').read_text())


class TwoRoundSessionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        (self.root / 'config').mkdir()
        (self.root / 'logs').mkdir()
        for name in ('cabinet_plan.json', 'cabinet_calibration.json'):
            (self.root / 'config' / name).write_bytes((ROOT / 'config' / name).read_bytes())
        self.plan = plan_copy()
        self.robot = FakeRobot()
        self.patrol = ScriptedPatrol(cycle_ref=None)
        self.cabinet = SimpleNamespace(observing=False, round={'round_id': 'setup'},
                                       folder=self.root / 'cabinet_cam')
        (self.cabinet.folder / 'camera_round').mkdir(parents=True)
        (self.cabinet.folder / 'camera_round' / 'raw.png').write_bytes(b'placeholder')
        self.cycle = BusinessCycle(self.robot, self.patrol, self.cabinet, self.root)
        self.patrol.cycle_ref = {
            # built after start() froze plan_sha256; resolved lazily per capture
            'observation_builder': self._observation}
        self.layout_calls = []
        self.disk = patch('business_cycle.shutil.disk_usage',
                          return_value=SimpleNamespace(free=10 * 1024 ** 3)).start()
        self.layout_patch = patch('business_cycle.build_layout',
                                  side_effect=self._fake_build_layout).start()
        self.apply_patch = patch('business_cycle.apply_layout',
                                 side_effect=self._fake_apply_layout).start()
        self.tasks_patch = patch('business_cycle.apply_tasks',
                                 side_effect=self._fake_apply_tasks).start()

    def tearDown(self):
        if self.cycle.thread and self.cycle.thread.is_alive():
            self.cycle.stop()
            self.cycle.thread.join(timeout=3)
        patch.stopall()
        self.temporary.cleanup()

    # ---- boundary fakes -------------------------------------------------
    def _fake_build_layout(self, plan, scenario, seed, overrides=None, occluded=None):
        self.layout_calls.append((scenario, seed))
        return {'cabinets': deepcopy(plan['cabinets']), 'scenario': scenario,
                'seed': seed}

    def _fake_apply_layout(self, layout, root=None, guard=None, evidence_dir=None):
        return {'completed': True, 'layout': deepcopy(layout)}

    def _fake_apply_tasks(self, tasks, layout, root=None, guard=None, evidence_dir=None):
        # real apply_tasks returns the post-repair scene for _store_layout
        return {'completed': True, 'layout': deepcopy(layout),
                'actions': [{'task_id': t['task_id'], 'type': t['type'],
                             'success': True} for t in tasks]}

    # ---- observations ----------------------------------------------------
    def _observation(self, cabinet, observed_map, *, round_id, stamp):
        expected = self.plan['cabinets'][cabinet]['cells']
        return {'cabinet_id': cabinet, 'round_id': round_id,
                'raw_image': f'{cabinet}/{round_id}/raw.png',
                'annotated_image': f'{cabinet}/{round_id}/annotated.png',
                'sensor_stamp': float(stamp),
                'timestamp': f'2026-11-07T18:{int(stamp) % 60:02d}:00+08:00',
                'plan_sha256': self.cycle.current['plan_sha256'],
                'source': 'real_robot_camera',
                'vision': {'cells': {name: {'expected': expected[name],
                                            'observed': observed_map.get(
                                                name, expected[name])}
                                     for name in CELLS},
                           'decoded_qr': 'CAB:' + cabinet, 'complete': True,
                           'status': 'normal', 'label_count': 1},
                'model': {'source': 'unavailable', 'model_response': None,
                          'proposed_choice': None},
                'execution_choice': 'continue', 'image_sha256': {}}

    def _all_expected(self, cabinet):
        return {}

    def join(self):
        self.cycle.thread.join(timeout=5)
        self.assertFalse(self.cycle.thread.is_alive(), 'session did not terminate')

    # ---- tests -----------------------------------------------------------
    def test_two_full_rounds_through_real_chain_close_independently(self):
        """Round 1 finds one shortage and closes it after repair+recheck; round 2
        (seed+1, fresh cycle) is clean. The session must end completed, and no
        round-1 order may leak into round 2."""
        self.patrol.script = [
            # round 1 inspection: A/r1c1 missing (expected red, seen empty)
            [('A', {'r1c1': 'empty'}), ('B', {})],
            # round 1 recheck: repaired back to red -> closable
            [('A', {}), ('B', {})],
            # round 2 inspection (new seed): clean
            [('A', {}), ('B', {})],
            # round 2 recheck: clean
            [('A', {}), ('B', {})],
        ]
        self.cycle.start(scenario='mixed', seed=42, rounds=2, interval_seconds=0)
        self.join()

        cycles = sorted((self.root / 'logs' / 'business_cycles').glob('*/cycle.json'))
        self.assertEqual(len(cycles), 2, 'exactly two cycles in the session')
        # Do NOT order by filename: both cycles can be created within the same
        # minute, so the name sort degenerates to hex order. Use sequence_no.
        by_seq = {json.loads(c.read_text())['sequence_no']: json.loads(c.read_text())
                  for c in cycles}
        first, second = by_seq[1], by_seq[2]
        self.assertEqual(first['sequence_no'], 1)
        self.assertEqual(second['sequence_no'], 2)
        self.assertEqual(first['session_id'], second['session_id'])
        self.assertEqual(second['seed'], first['seed'] + 1)
        self.assertNotEqual(first['cycle_id'], second['cycle_id'])

        # layout rebuilt per round with the per-round seed: no scene residue.
        # calls = [start() pre-check seed42, round-1 placement seed42, round-2 seed43]
        self.assertEqual([seed for _, seed in self.layout_calls],
                         [first['seed'], first['seed'], second['seed']])

        # round 1 actually produced a work order and closed it via recheck
        self.assertTrue(first['work_orders'], 'round 1 should register the shortage')
        self.assertTrue(all(o['status'] == 'closed' for o in first['work_orders']),
                        'round-1 order must be closed by fresh recheck evidence')
        self.assertEqual(first['status'], 'completed')

        # round 2 starts with empty orders: nothing leaks across rounds
        self.assertEqual(second['work_orders'], [])
        self.assertEqual(second['repair_tasks'], [])
        self.assertEqual(second['status'], 'completed')
        self.assertFalse(second.get('next_blocked'))
        self.assertFalse(self.cycle.busy)
        self.assertFalse(self.cycle.reserved)

    def test_awaiting_manual_after_round1_still_blocks_round2(self):
        """Contract lock: an unclosed order after round 1 must halt the session
        before round 2 - the robot must not march on with open anomalies."""
        self.patrol.script = [
            [('A', {'r1c1': 'empty'}), ('B', {})],
            # recheck STILL sees the shortage -> not closable -> awaiting_manual
            [('A', {'r1c1': 'empty'}), ('B', {})],
            # round 2 script must never be consumed
            [('A', {}), ('B', {})],
            [('A', {}), ('B', {})],
        ]
        self.cycle.start(scenario='mixed', seed=42, rounds=2, interval_seconds=0)
        self.join()

        cycles = sorted((self.root / 'logs' / 'business_cycles').glob('*/cycle.json'))
        self.assertEqual(len(cycles), 1, 'round 2 must not start')
        saved = json.loads(cycles[0].read_text())
        self.assertEqual(saved['sequence_no'], 1)
        self.assertEqual(saved['status'], 'awaiting_manual')
        self.assertTrue(saved['next_blocked'])
        self.assertTrue(any(o['status'] != 'closed' for o in saved['work_orders']),
                        'the unresolved order must survive as pending_manual/open')
        # start() performs one placement pre-check, round 1 one placement; a
        # second round would add a third call, which must not happen here.
        self.assertEqual(len(self.layout_calls), 2, 'no second-round layout build')
        self.assertEqual(len(self.patrol.missions), 2,
                         'only inspection+recheck navigation may run')
        self.assertTrue(self.cycle.reserved, 'reservation preserved for manual work')


if __name__ == '__main__':
    unittest.main()
