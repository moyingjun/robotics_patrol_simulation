"""Offline RPC/world fixtures; never call Gazebo or signal live processes.

The editor file lock is real on the test host. Windows-only root-adapter tests
stub POSIX task_runner flock; Linux regression must also run before acceptance.
"""
from copy import deepcopy
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import unittest
from uuid import uuid4

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import slot_scene as s
from slot_operations import SlotOperations,SceneRequestError


class FakeWorld:
    def __init__(self):
        self.models={s.FIXTURE:s.expected_model(s.fixture_xml())};self.models[s.FIXTURE]['entity_id']=1
        self.calls=[];self.reads=0;self.events=[];self.read_failure=False;self.write_mode='normal'
        self.entered=None;self.release=None
    def scene(self):
        self.reads+=1
        if self.read_failure:raise s.SceneUnavailable('OFFLINE injected query timeout')
        return deepcopy(self.models)
    def mutate(self,operation,name,xml=None,position=None):
        self.calls.append((operation,name))
        if self.entered:self.entered.set();self.release.wait(timeout=2)
        if self.write_mode=='unknown_unapplied':raise s.SceneResultUnknown('OFFLINE unknown write outcome')
        if operation=='create':
            self.models[name]=s.expected_model(xml);self.models[name]['entity_id']=20+len(self.calls)
        elif operation=='set_pose':self.models[name]['position']=list(position)
        else:del self.models[name]
        if self.write_mode=='lost_ack_after_apply':raise s.SceneResultUnknown('OFFLINE response lost after actual fixture edit')
        proof={'confirmed':True,'confirmed_scene':s.owned_scene(self.models),'test_source':'OFFLINE_FAKE_WORLD'}
        if self.write_mode=='next_read_fails':self.read_failure=True
        return proof


class Reliability(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
        self.here=patch('slot_scene.HERE',self.root);self.here.start()
        self.world=FakeWorld();self.editor=s.SlotScene(self.world);self.ops=SlotOperations(self.editor,self.root)
    def tearDown(self):self.here.stop();self.tmp.cleanup()
    def run_op(self,op='add',box='BOX001',slot='A-01',identity=None):
        return self.ops.execute(op,box,slot,identity or str(uuid4()))

    def test_01_normal_create_has_actual_scene_confirmation(self):
        result=self.run_op();self.assertEqual(result['operation_state'],'OPERATION_CONFIRMED')
        self.assertIn(s.PREFIX+'BOX001',result['confirmed_scene']);self.assertEqual(len(self.world.calls),1)
    def test_02_move_uses_same_entity_identity(self):
        self.run_op();before=deepcopy(self.world.models[s.PREFIX+'BOX001'])
        self.run_op('move',slot='A-02')
        self.assertEqual(self.world.models[s.PREFIX+'BOX001']['entity_id'],before['entity_id'])
        self.assertEqual(self.editor.state()['slots'],{'A-01':None,'A-02':'BOX001'})
    def test_03_delete_removes_box_not_fixed_LOC(self):
        self.run_op();self.run_op('remove')
        self.assertNotIn(s.PREFIX+'BOX001',self.world.models);self.assertIn(s.FIXTURE,self.world.models)
    def test_04_applied_but_response_lost_is_reconciled_without_second_write(self):
        identity=str(uuid4());self.world.write_mode='lost_ack_after_apply'
        with self.assertRaises(SceneRequestError) as caught:self.run_op(identity=identity)
        self.assertEqual(caught.exception.operation_state,'RESULT_UNKNOWN')
        self.world.write_mode='normal';result=self.run_op(identity=identity)
        self.assertTrue(result['replayed']);self.assertFalse(result['write_dispatched_this_request'])
        self.assertEqual(len(self.world.calls),1)
    def test_05_same_ID_duplicate_is_not_executed_twice(self):
        identity=str(uuid4());self.run_op(identity=identity);self.run_op(identity=identity)
        self.assertEqual(len(self.world.calls),1)
    def test_06_two_entities_sequentially_remain_distinct(self):
        self.run_op();self.run_op(box='BOX002',slot='A-02')
        self.assertEqual(self.editor.state()['slots'],{'A-01':'BOX001','A-02':'BOX002'})
        self.assertEqual(len(self.world.calls),2)
    def test_07_concurrent_mutation_conflicts_before_second_write(self):
        self.world.entered=threading.Event();self.world.release=threading.Event();errors=[]
        def worker():
            try:self.run_op()
            except Exception as exc:errors.append(repr(exc))
        thread=threading.Thread(target=worker);thread.start()
        self.assertTrue(self.world.entered.wait(timeout=2))
        try:
            with self.assertRaises(RuntimeError):self.run_op(box='BOX002',slot='A-02')
            self.assertEqual(len(self.world.calls),1)
        finally:self.world.release.set();thread.join(timeout=3)
        self.assertFalse(thread.is_alive());self.assertEqual(errors,[])
    def test_08_unchanged_after_uncertain_write_is_UNKNOWN_not_retry(self):
        identity=str(uuid4());self.world.write_mode='unknown_unapplied'
        with self.assertRaises(SceneRequestError):self.run_op(identity=identity)
        self.world.write_mode='normal'
        with self.assertRaises(SceneRequestError) as caught:self.run_op(identity=identity)
        self.assertEqual(caught.exception.operation_state,'RESULT_UNKNOWN');self.assertEqual(len(self.world.calls),1)
    def test_09_query_timeout_before_dispatch_can_retry_same_ID_safely(self):
        identity=str(uuid4());self.world.read_failure=True
        with self.assertRaises(SceneRequestError) as caught:self.run_op(identity=identity)
        self.assertEqual(caught.exception.detail['dispatch'],'NOT_SENT');self.assertEqual(self.world.calls,[])
        self.world.read_failure=False;self.run_op(identity=identity)
        self.assertEqual(len(self.world.calls),1)
    def test_10_service_object_restart_restores_request_journal(self):
        identity=str(uuid4());self.run_op(identity=identity)
        restarted=SlotOperations(s.SlotScene(self.world),self.root)
        self.assertTrue(restarted.execute('add','BOX001','A-01',identity)['replayed'])
        self.assertEqual(len(self.world.calls),1)
    def test_unknown_prior_operation_blocks_different_entity_write(self):
        self.world.write_mode='unknown_unapplied'
        with self.assertRaises(SceneRequestError):self.run_op()
        self.world.write_mode='normal'
        with self.assertRaises(SceneRequestError):self.run_op(box='BOX002',slot='A-02')
        self.assertEqual(len(self.world.calls),1)
    def test_reusing_ID_for_different_payload_is_conflict(self):
        identity=str(uuid4());self.run_op(identity=identity)
        with self.assertRaises(SceneRequestError) as caught:self.run_op(box='BOX002',slot='A-02',identity=identity)
        self.assertEqual(caught.exception.http_status,409);self.assertEqual(len(self.world.calls),1)
    def test_later_scene_change_does_not_reexecute_old_confirmed_request(self):
        identity=str(uuid4());self.run_op(identity=identity);self.run_op('remove')
        before=len(self.world.calls)
        with self.assertRaises(SceneRequestError):self.run_op(identity=identity)
        self.assertEqual(len(self.world.calls),before)
    def test_unreadable_journal_is_preserved_and_blocks_write(self):
        self.ops.directory.mkdir(parents=True);path=self.ops.directory/(str(uuid4())+'.json')
        path.write_text('BROKEN_OFFLINE_FIXTURE')
        with self.assertRaises(SceneRequestError):self.run_op()
        self.assertEqual(self.world.calls,[]);self.assertEqual(path.read_text(),'BROKEN_OFFLINE_FIXTURE')
    def test_confirmation_journal_failure_does_not_repeat_confirmed_write(self):
        identity=str(uuid4());save=self.ops._save
        def fail_confirmation(path,record,state,**fields):
            if state=='OPERATION_CONFIRMED':raise OSError('OFFLINE injected disk error')
            return save(path,record,state,**fields)
        with patch.object(self.ops,'_save',side_effect=fail_confirmation):
            with self.assertRaises(SceneRequestError) as caught:self.run_op(identity=identity)
        self.assertEqual(caught.exception.operation_state,'OPERATION_CONFIRMED')
        self.assertEqual(len(self.world.calls),1)
        self.assertTrue(self.run_op(identity=identity)['replayed']);self.assertEqual(len(self.world.calls),1)
    def test_transport_never_retries_the_write_when_reply_times_out(self):
        rpc=s.Transport.__new__(s.Transport);rpc.guard=lambda:True;rpc.EntityFactory=NS;rpc.Boolean=NS
        rpc.scene=Mock(return_value={});rpc.request=Mock(return_value=(False,None,{'transport_ok':False}))
        rpc.wait_mutation_update=Mock(return_value={'confirmed':False})
        with self.assertRaises(s.SceneResultUnknown):rpc.mutate('create',s.PREFIX+'BOX001',xml=s.box_xml('BOX001','A-01'))
        self.assertEqual(rpc.request.call_count,1)
    def test_only_read_RPC_has_bounded_retry(self):
        rpc=s.Transport.__new__(s.Transport);rpc.Empty=NS;rpc.Scene=NS;rpc.pose_lock=threading.Lock();rpc.poses={}
        rpc.request=Mock(side_effect=[(False,None,{}),(True,NS(model=[NS(name='rack_a_north')]),{})])
        with patch('slot_scene.observed_model',return_value={'name':'rack_a_north'}):self.assertIn('rack_a_north',rpc.scene())
        self.assertEqual(rpc.request.call_count,2)
        self.assertTrue(all(x.args[0]=='scene/info' for x in rpc.request.call_args_list))


class RootAdapterRegression(unittest.TestCase):
    def test_confirmed_write_is_not_downgraded_by_a_redundant_read(self):
        if os.name!='posix' and 'fcntl' not in sys.modules:
            sys.modules['fcntl']=NS(LOCK_EX=1,LOCK_NB=4,LOCK_UN=8,flock=lambda *args:None)
        from slot_editor import WarehouseSlots
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'logs').mkdir()
            with patch('slot_scene.HERE',root):
                robot=Mock(manual=False);robot.stopped.return_value=True
                robot.snapshot.return_value={'active_actions':[],'ages':{k:.01 for k in ('clock','scan','odom')}}
                patrol=NS(lock=threading.RLock(),manual_lock=None,current={'state':'idle'},owner=Mock())
                obj=WarehouseSlots(robot,patrol,NS(observing=False),NS(reserved=False,slot_inventory=lambda:{}),root)
                obj.rpc=FakeWorld();obj.rpc.write_mode='next_read_fails';obj.editor=s.SlotScene(obj.rpc)
                obj.scene_actions=SlotOperations(obj.editor,root);obj.enabled=True
                obj.refresh=Mock(side_effect=AssertionError('Redundant post-confirm read'))
                result=obj.apply({'operation':'add','box':'BOX001','slot':'A-01','operation_id':str(uuid4())})
                self.assertEqual(result['operation_state'],'OPERATION_CONFIRMED');self.assertEqual(result['status'],'PASS')
                self.assertEqual(obj.rpc.reads,1);obj.refresh.assert_not_called()
                self.assertFalse(obj.busy);self.assertEqual(patrol.owner.call_args.args,(False,))
    def test_invalid_operation_ID_cannot_reserve_the_robot(self):
        if os.name!='posix' and 'fcntl' not in sys.modules:
            sys.modules['fcntl']=NS(LOCK_EX=1,LOCK_NB=4,LOCK_UN=8,flock=lambda *args:None)
        from slot_editor import WarehouseSlots
        owner=Mock();patrol=NS(owner=owner)
        obj=WarehouseSlots(None,patrol,None,None)
        with self.assertRaises(ValueError):obj.apply({'operation':'add','box':'BOX001','slot':'A-01','operation_id':'../unsafe'})
        self.assertFalse(obj.busy);owner.assert_not_called()


if __name__=='__main__':unittest.main(verbosity=2)
