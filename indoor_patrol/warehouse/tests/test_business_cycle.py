"""Synthetic business-session tests; no real camera, Gazebo RPC or Nav2 calls.

The actual execution method is patched. These tests prove orchestration and
ownership contracts only, not the live warehouse workflow or robot safety.
"""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from business_cycle import BusinessCycle, CycleCanceled, ROOT


class FakeRobot:
    def __init__(self):
        self.manual = False
        self.active = []
        self.is_stopped = True
        self.ages = {name:.05 for name in ('camera','clock','scan','odom')}

    def stopped(self):
        return self.is_stopped

    def snapshot(self):
        return {'active_actions':list(self.active), 'ages':dict(self.ages),
                'manual':self.manual, 'velocity':[0.,0.]}


class FakePatrol:
    def __init__(self):
        self.lock = threading.RLock()
        self.manual_lock = None
        self.current = {'state':'idle'}
        self.thread = None
        self.owner_events = []
        self.stop_calls = 0
        self.confirm_stopped = True

    def owner(self, active, reason='mission'):
        self.owner_events.append((active,reason))

    def stop(self):
        self.stop_calls += 1

    def wait_stopped(self):
        return self.confirm_stopped


class BusinessCycleOrchestrationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        (self.root/'config').mkdir()
        (self.root/'logs').mkdir()
        for name in ('cabinet_plan.json','cabinet_calibration.json'):
            (self.root/'config'/name).write_bytes((ROOT/'config'/name).read_bytes())
        self.robot = FakeRobot()
        self.patrol = FakePatrol()
        self.cabinet = SimpleNamespace(observing=False)
        self.cycle = BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
        self.disk = patch('business_cycle.shutil.disk_usage',return_value=SimpleNamespace(free=10*1024**3)).start()

    def tearDown(self):
        if self.cycle.thread and self.cycle.thread.is_alive():
            self.cycle.stop()
            self.cycle.thread.join(timeout=3)
        patch.stopall()
        self.temporary.cleanup()

    def join(self):
        self.cycle.thread.join(timeout=3)
        self.assertFalse(self.cycle.thread.is_alive(),'Synthetic worker did not terminate')

    def complete(self):
        self.cycle.current.update(status='completed',phase='completed',finished_at='synthetic-only')
        self.cycle._save()

    def new_pending(self, kind='unknown'):
        self.cycle._new_cycle('occluded',7,1,1,'synthetic-session')
        self.cycle.current.update(status='awaiting_manual',phase='awaiting_manual',next_blocked=True)
        self.cycle.current['work_orders'] = [{'id':'WO-synthetic','status':'pending_manual',
            'type':kind,'cabinet_id':'A','cell':'r1c1','expected':'red','observed':'unknown',
            'source_evidence':{'source':'real_robot_camera','round_id':'synthetic-camera-round',
                'raw_image':'synthetic/raw.png','sensor_stamp':100.,
                'plan_sha256':self.cycle.current['plan_sha256']}}]
        self.cycle._save()

    def test_invalid_start_values_never_create_session_or_worker(self):
        for kwargs in ({'scenario':'outside-scope'}, {'seed':True}, {'seed':-1},
                       {'rounds':True},{'rounds':0},{'rounds':6},
                       {'interval_seconds':True},{'interval_seconds':-1},
                       {'interval_seconds':61},{'interval_seconds':float('nan')}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):self.cycle.start(**kwargs)
        self.assertIsNone(self.cycle.current)
        self.assertIsNone(self.cycle.thread)
        self.assertEqual(self.patrol.owner_events,[])

    def test_start_requires_manual_navigation_observation_and_sensor_interlocks(self):
        mutations = [lambda:setattr(self.robot,'manual',True),
            lambda:setattr(self.patrol,'manual_lock',object()),
            lambda:self.patrol.current.update(state='navigating'),
            lambda:setattr(self.cabinet,'observing',True),
            lambda:setattr(self.robot,'active',['navigate_to_pose']),
            lambda:setattr(self.robot,'is_stopped',False),
            lambda:self.robot.ages.update(camera=3.),
            lambda:setattr(self.cycle,'_busy',True)]
        for mutate in mutations:
            with self.subTest(mutation=mutate):
                self.robot = FakeRobot();self.patrol = FakePatrol();self.cabinet = SimpleNamespace(observing=False)
                self.cycle = BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
                mutate()
                with self.assertRaises(ValueError):self.cycle.start()
                self.assertIsNone(self.cycle.thread)
                self.assertEqual(self.patrol.owner_events,[])

    def test_low_disk_space_refuses_before_creating_cycle(self):
        self.disk.return_value=SimpleNamespace(free=512*1024**2)
        with self.assertRaises(ValueError):self.cycle.start()
        self.assertIsNone(self.cycle.current)

    def test_two_rounds_increment_seed_and_keep_independent_frozen_snapshots(self):
        snapshots=[]
        def execute():
            snapshots.append(deepcopy(self.cycle.current))
            if len(snapshots)==1:
                changed=json.loads((self.root/'config/cabinet_plan.json').read_text())
                changed['plan_id']='synthetic-next-approved-plan'
                (self.root/'config/cabinet_plan.json').write_text(json.dumps(changed))
            self.complete()
        with patch.object(self.cycle,'_execute_one',side_effect=execute) as worker:
            first_identity=self.cycle.start(scenario='mixed',seed=41,rounds=2,interval_seconds=0)
            self.join()
        self.assertEqual(worker.call_count,2)
        self.assertEqual([item['seed'] for item in snapshots],[41,42])
        self.assertEqual([item['sequence_no'] for item in snapshots],[1,2])
        self.assertEqual(snapshots[0]['session_id'],snapshots[1]['session_id'])
        self.assertEqual(first_identity,snapshots[0]['cycle_id'])
        self.assertNotEqual(snapshots[0]['cycle_id'],snapshots[1]['cycle_id'])
        self.assertNotEqual(snapshots[0]['plan_sha256'],snapshots[1]['plan_sha256'])
        for snapshot in snapshots:
            folder=self.root/'logs/business_cycles'/snapshot['cycle_id']
            saved=json.loads((folder/'cycle.json').read_text())
            self.assertEqual(saved['status'],'completed')
            self.assertEqual(saved['phase'],'completed')
            self.assertEqual(json.loads((folder/'plan.json').read_text()),snapshot['plan'])
            self.assertTrue((folder/'calibration.json').is_file())
        self.assertFalse(self.cycle.busy)
        self.assertFalse(self.cycle.reserved)

    def test_pending_manual_halts_later_round_and_preserves_reservation(self):
        def pending():
            self.cycle.current.update(status='awaiting_manual',phase='awaiting_manual',next_blocked=True)
            self.cycle.current['work_orders']=[{'id':'WO-pending','status':'pending_manual'}]
            self.cycle._save()
        with patch.object(self.cycle,'_execute_one',side_effect=pending) as worker:
            self.cycle.start(seed=8,rounds=3)
            self.join()
        self.assertEqual(worker.call_count,1)
        self.assertFalse(self.cycle.busy)
        self.assertTrue(self.cycle.reserved)
        self.assertTrue(self.cycle.current['next_blocked'])
        self.assertEqual(len(list((self.root/'logs/business_cycles').glob('*/cycle.json'))),1)
        with self.assertRaises(ValueError):self.cycle.start(seed=9)

    def test_stop_pending_cycle_never_closes_unverified_work_order(self):
        self.new_pending()
        before=deepcopy(self.cycle.current['work_orders'])
        self.cycle.stop()
        self.assertTrue(self.cycle.cancel.is_set())
        self.assertEqual(self.cycle.current['status'],'canceled')
        self.assertEqual(self.cycle.current['work_orders'],before)
        self.assertTrue(self.cycle.current['motion_confirmed_stopped'])
        self.assertFalse(self.cycle.reserved)
        self.assertGreater(self.patrol.stop_calls,0)

    def test_stop_pending_without_confirmed_stop_is_explicit(self):
        self.new_pending()
        self.patrol.confirm_stopped=False
        self.cycle.stop()
        self.assertEqual(self.cycle.current['status'],'stop_unconfirmed')
        self.assertFalse(self.cycle.current['motion_confirmed_stopped'])
        self.assertNotEqual(self.cycle.current['work_orders'][0]['status'],'closed')

    def test_cancel_running_session_stops_later_rounds_without_inventing_closure(self):
        started=threading.Event()
        def executing():
            self.cycle.current['work_orders']=[{'id':'WO-open','status':'open'}]
            started.set()
            if not self.cycle.cancel.wait(2):
                raise AssertionError('Synthetic cancel never arrived')
            raise CycleCanceled('synthetic cancellation')
        with patch.object(self.cycle,'_execute_one',side_effect=executing) as worker:
            self.cycle.start(rounds=3)
            self.assertTrue(started.wait(1))
            self.cycle.stop();self.join()
        self.assertEqual(worker.call_count,1)
        self.assertEqual(self.cycle.current['status'],'canceled')
        self.assertEqual(self.cycle.current['work_orders'][0]['status'],'open')
        self.assertTrue(self.cycle.current['motion_confirmed_stopped'])

    def test_cancel_without_stop_confirmation_is_explicit(self):
        started=threading.Event()
        self.patrol.confirm_stopped=False
        def executing():
            started.set();self.cycle.cancel.wait(2);raise CycleCanceled('synthetic stop unconfirmed')
        with patch.object(self.cycle,'_execute_one',side_effect=executing):
            self.cycle.start();self.assertTrue(started.wait(1));self.cycle.stop();self.join()
        self.assertEqual(self.cycle.current['status'],'stop_unconfirmed')
        self.assertFalse(self.cycle.current['motion_confirmed_stopped'])

    def test_exception_ends_session_without_starting_next_round(self):
        with patch.object(self.cycle,'_execute_one',side_effect=RuntimeError('synthetic RPC failure')) as worker:
            self.cycle.start(rounds=3);self.join()
        self.assertEqual(worker.call_count,1)
        self.assertEqual(self.cycle.current['status'],'failed')
        self.assertIn('synthetic RPC failure',self.cycle.current['error'])
        self.assertTrue(self.cycle.current['next_blocked'])
        self.assertFalse(self.cycle.busy)
        self.assertGreater(self.patrol.stop_calls,0)

    def test_resume_requires_bounded_note_and_supported_manual_action(self):
        self.new_pending()
        for action,note in [('clear_occlusion_and_recheck',''),('clear_occlusion_and_recheck','   '),
                            ('clear_occlusion_and_recheck',None),('clear_occlusion_and_recheck','a'*301),
                            ('invented-action','approved')]:
            with self.subTest(action=action,note=note):
                with self.assertRaises(ValueError):self.cycle.resume(action,note)
        self.assertIsNone(self.cycle.thread)
        self.assertEqual(self.cycle.current['status'],'awaiting_manual')

    def test_known_anomaly_does_not_suppress_unknown_cell_retake(self):
        self.cycle._new_cycle('mixed',42,1,1,'synthetic-retake')
        self.cycle.current['phase']='inspection'
        attempts=[]
        parent=SimpleNamespace(current={'observations':[],'checkins':0,'anomalies':0},
                               emit=lambda *args,**kwargs:None)
        def capture(destination,index,attempt):
            attempts.append(attempt)
            record={'execution_choice':'hold_review','vision':{'complete':attempt==2},
                    'cabinet_id':'A','round_id':'synthetic-retake-round',
                    'raw_image':f'attempt_{attempt}/raw.png','model':{'proposed_choice':'continue'}}
            parent.current['observations'].append(record)
            return record
        parent.capture=capture
        result=self.cycle.inspect('inspection_a',1,parent)
        self.assertEqual(attempts,[1,2])
        self.assertEqual(result,'cycle_event_recorded_not_resolved')
        self.assertEqual(parent.current['anomalies'],1)
        self.assertEqual(parent.current['checkins'],1)
        self.assertEqual(len(self.cycle.current['inspection']['observations']),2)

    def test_resume_without_any_unknown_cell_is_rejected_before_worker(self):
        self.new_pending(kind='missing')
        with patch.object(self.cycle,'_resume_worker') as worker:
            with self.assertRaises(ValueError):self.cycle.resume('clear_occlusion_and_recheck','synthetic operator note')
        worker.assert_not_called()
        self.assertIsNone(self.cycle.thread)
        self.assertFalse(self.cycle.busy)

    def test_history_and_evidence_paths_are_contained(self):
        self.new_pending()
        identity=self.cycle.current['cycle_id']
        histories=self.cycle.history()
        self.assertEqual(histories[0]['cycle_id'],identity)
        self.assertEqual(histories[0]['open_orders'],1)
        valid=self.cycle.evidence_file(identity+'/cycle.json')
        self.assertTrue(valid.is_relative_to(self.root/'logs/business_cycles'))
        for relative in ('../../config/cabinet_plan.json','../../../outside.json'):
            with self.assertRaises(ValueError):self.cycle.evidence_file(relative)
        forbidden=self.cycle.folder/'secret.txt';forbidden.write_text('not an allowed evidence type')
        with self.assertRaises(ValueError):self.cycle.evidence_file(identity+'/secret.txt')
        for bad in ('../outside','',identity+'/child','not-a-hex-id'):
            with self.assertRaises(ValueError):self.cycle.archive_directory(bad)
        self.assertEqual(self.cycle.archive_directory(identity).resolve(),self.cycle.folder.resolve())

    def test_legal_looking_symlink_archive_cannot_escape_root(self):
        base=self.root/'logs/business_cycles';base.mkdir()
        outside=self.root/'outside';outside.mkdir();(outside/'private.json').write_text('{}')
        (base/'deadbeef').symlink_to(outside,target_is_directory=True)
        with self.assertRaises(ValueError):self.cycle.archive_directory('deadbeef')
        with self.assertRaises(ValueError):self.cycle.evidence_file('deadbeef/private.json')

    def test_restart_marks_running_cycle_interrupted_without_replaying(self):
        self.cycle._new_cycle('mixed',12,1,2,'synthetic-restart')
        self.cycle.current.update(status='running',phase='sorting')
        self.cycle._save()
        restored=BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
        self.assertEqual(restored.current['status'],'interrupted')
        self.assertTrue(restored.current['next_blocked'])
        self.assertIsNone(restored.thread)
        self.assertFalse(restored.busy)
        self.assertEqual(self.patrol.owner_events,[])

    def test_recurrence_reopens_stable_order_and_preserves_old_closure(self):
        self.cycle._new_cycle('mixed',12,1,1,'synthetic-recurrence')
        old={'id':'WO-same-slot','work_order_id':'WO-same-slot','status':'closed',
            'cabinet_id':'A','cell':'r1c1','type':'misplaced','expected':'red','observed':'green',
            'closed_at':'synthetic-old-time','closure_evidence':{'round_id':'old-correct-frame'},
            'source_evidence':{'round_id':'old-wrong-frame'},'related_action_ids':['old-action']}
        fresh={'id':'WO-same-slot','work_order_id':'WO-same-slot','status':'open',
            'cabinet_id':'A','cell':'r1c1','type':'misplaced','expected':'red','observed':'green',
            'source_evidence':{'round_id':'new-wrong-frame'},'closure_evidence':None}
        self.cycle.current['work_orders']=[deepcopy(old)]
        with patch('business_cycle.reconcile_work_orders',return_value=[deepcopy(old)]), \
                patch('business_cycle.propose_work_orders',return_value=[deepcopy(fresh)]):
            self.cycle._reconcile([])
        saved=self.cycle.current['work_orders']
        self.assertEqual(len(saved),1)
        reopened=saved[0]
        self.assertEqual(reopened['status'],'open')
        self.assertTrue(reopened['reopened'])
        self.assertEqual(reopened['source_evidence']['round_id'],'new-wrong-frame')
        self.assertIsNone(reopened['closure_evidence'])
        self.assertEqual(reopened['closure_history'][0]['closure_evidence'],old['closure_evidence'])
        self.assertEqual(reopened['closure_history'][0]['source_evidence'],old['source_evidence'])
        self.assertEqual(self.cycle.current['status'],'awaiting_manual')
        self.assertTrue(self.cycle.current['next_blocked'])
        self.assertEqual(old['status'],'closed')

    def test_each_recheck_has_immutable_archive_and_previous_metadata_history(self):
        self.cycle._new_cycle('normal',12,1,1,'synthetic-stage-history')
        self.cabinet.folder=self.root/'synthetic-camera'
        self.cabinet.folder.mkdir()
        (self.cabinet.folder/'ledger.json').write_text('{"synthetic":1}')
        self.patrol.folder=self.root/'synthetic-nav'
        self.patrol.folder.mkdir()
        (self.patrol.folder/'navigation_01.log').write_text('synthetic navigation only')
        self.cabinet.round={'round_id':'first-synthetic-round'}
        self.patrol.current={'mission_id':'first-synthetic-mission','state':'completed',
                            'motion_confirmed_stopped':True,'observations':[]}
        self.patrol.start=lambda *args,**kwargs:self.patrol.current['mission_id']
        self.cycle._mission('recheck',True)
        original=deepcopy(self.cycle.current['recheck'])
        first=self.cycle.folder/original['archive_path']/'camera_round/ledger.json'
        self.assertEqual(first.read_text(),'{"synthetic":1}')
        self.cabinet.round={'round_id':'second-synthetic-round'}
        (self.cabinet.folder/'ledger.json').write_text('{"synthetic":2}')
        self.patrol.current={'mission_id':'second-synthetic-mission','state':'completed',
                            'motion_confirmed_stopped':True,'observations':[]}
        self.cycle._mission('recheck',True)
        self.assertEqual(self.cycle.current['recheck_history'],[original])
        second=self.cycle.folder/self.cycle.current['recheck']['archive_path']/'camera_round/ledger.json'
        self.assertNotEqual(first,second)
        self.assertEqual(first.read_text(),'{"synthetic":1}')
        self.assertEqual(second.read_text(),'{"synthetic":2}')


if __name__=='__main__':
    unittest.main()
