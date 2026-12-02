"""Offline behavior tests. Fake transport results are not Gazebo evidence."""
from copy import deepcopy
from pathlib import Path
import hashlib
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import slot_scene as s


class FakeTransport:
    def __init__(self):
        self.models, self.calls = {}, []

    def scene(self):
        return deepcopy(self.models)

    def mutate(self, operation, name, xml=None, position=None):
        self.calls.append((operation,name))
        if operation == 'create':
            if name in self.models:
                raise ValueError('duplicate')
            self.models[name] = s.expected_model(xml)
            self.models[name]['entity_id'] = len(self.calls)+10
        elif operation == 'set_pose':
            self.models[name]['position'] = list(position)
        else:
            del self.models[name]
        return {'confirmed':True, 'test_transport':'FAKE_NOT_GAZEBO'}


class EditingTests(unittest.TestCase):
    def setUp(self):
        self.lock_directory=tempfile.TemporaryDirectory()
        self.lock_location=patch('slot_scene.HERE',Path(self.lock_directory.name));self.lock_location.start()
        self.rpc = FakeTransport(); self.editor = s.SlotScene(self.rpc)
        self.editor.apply('init')

    def tearDown(self):
        self.lock_location.stop();self.lock_directory.cleanup()

    def test_grid_derived_from_origin_and_pitch(self):
        cfg=dict(s.CONFIG,origin=[1.05,.18,.57],column_pitch=.36)
        self.assertEqual(s.slots(cfg), {'A-01':[1.05,.18,.57], 'A-02':[1.05,-.18,.57]})

    def test_add_and_move_changes_box_parent_pose_only(self):
        fixture = deepcopy(self.rpc.models[s.FIXTURE])
        self.editor.apply('add','BOX001','A-01')
        original = deepcopy(self.rpc.models[s.PREFIX+'BOX001'])
        self.editor.apply('move','BOX001','A-02')
        moved = self.rpc.models[s.PREFIX+'BOX001']
        self.assertEqual(moved['entity_id'],original['entity_id'])
        self.assertEqual(moved['visuals']['MAT_BOX001'],original['visuals']['MAT_BOX001'])
        self.assertEqual(moved['position'],s.slots()['A-02'])
        self.assertEqual(self.rpc.models[s.FIXTURE],fixture)
        self.assertEqual(self.editor.state()['slots'],{'A-01':None,'A-02':'BOX001'})

    def test_remove_preserves_fixed_loc_labels(self):
        self.editor.apply('add','BOX001','A-01')
        fixture = deepcopy(self.rpc.models[s.FIXTURE])
        self.editor.apply('remove','BOX001')
        self.assertNotIn(s.PREFIX+'BOX001',self.rpc.models)
        self.assertEqual(self.rpc.models[s.FIXTURE],fixture)

    def test_occupied_target_blocks_without_rpc(self):
        self.editor.apply('add','BOX001','A-01')
        self.editor.apply('add','BOX002','A-02')
        count = len(self.rpc.calls)
        with self.assertRaises(ValueError):self.editor.apply('move','BOX001','A-02')
        self.assertEqual(len(self.rpc.calls),count)

    def test_duplicate_box_is_not_overwritten(self):
        self.editor.apply('add','BOX001','A-01');count=len(self.rpc.calls)
        with self.assertRaises(ValueError):self.editor.apply('add','BOX001','A-02')
        self.assertEqual(len(self.rpc.calls),count)

    def test_unknown_box_or_slot_has_no_rpc(self):
        count=len(self.rpc.calls)
        for operation,box,slot in [('add','robot','A-01'),('add','BOX001','aisle'),('move','BOX001','A-01')]:
            with self.assertRaises(ValueError):self.editor.apply(operation,box,slot)
        self.assertEqual(len(self.rpc.calls),count)

    def test_tampered_loc_fixture_blocks(self):
        self.rpc.models[s.FIXTURE]['visuals']['LOC_A-01']['texture']='wrong.png'
        count=len(self.rpc.calls)
        with self.assertRaises(RuntimeError):self.editor.apply('add','BOX001','A-01')
        self.assertEqual(len(self.rpc.calls),count)

    def test_tampered_mat_identity_blocks(self):
        self.editor.apply('add','BOX001','A-01')
        self.rpc.models[s.PREFIX+'BOX001']['visuals']['MAT_BOX001']['texture']='MAT_BOX002.png'
        count=len(self.rpc.calls)
        with self.assertRaises(RuntimeError):self.editor.apply('move','BOX001','A-02')
        self.assertEqual(len(self.rpc.calls),count)

    def test_box_outside_grid_blocks(self):
        self.editor.apply('add','BOX001','A-01')
        self.rpc.models[s.PREFIX+'BOX001']['position'][1]=2
        with self.assertRaises(RuntimeError):self.editor.state()

    def test_overlapping_existing_boxes_block(self):
        self.editor.apply('add','BOX001','A-01');self.editor.apply('add','BOX002','A-02')
        self.rpc.models[s.PREFIX+'BOX002']['position']=s.slots()['A-01']
        with self.assertRaises(RuntimeError):self.editor.state()

    def test_plan_is_not_an_input_to_editor_or_changed(self):
        with tempfile.TemporaryDirectory() as directory:
            ledger=Path(directory)/'slot_plan.json'
            ledger.write_text('{"A-01":"SKU-001","A-02":"SKU-002"}')
            original=hashlib.sha256(ledger.read_bytes()).hexdigest()
            self.editor.apply('add','BOX002','A-01')
            self.assertEqual(hashlib.sha256(ledger.read_bytes()).hexdigest(),original)
            self.assertEqual(self.editor.state()['slots']['A-01'],'BOX002')

    def test_concurrent_editor_is_refused_before_mutation(self):
        count=len(self.rpc.calls)
        with s.edit_lock():
            with self.assertRaises(RuntimeError):self.editor.apply('add','BOX001','A-01')
        self.assertEqual(len(self.rpc.calls),count)

    def test_invalid_grid_envelopes_rejected(self):
        for update in [{'column_pitch':.1},{'origin':[float('nan'),0,0]},
                       {'rows':True},{'row_pitch':0},{'label_side_m':float('inf')}]:
            with self.assertRaises(ValueError):s.slots(dict(s.CONFIG,**update))

    def test_three_dimensional_bin_and_label_are_one_entity(self):
        doc=ET.fromstring(s.box_xml('BOX001','A-01'))
        model=doc.find('model');self.assertEqual(len(model.findall('link')),1)
        self.assertEqual(len(model.findall('link/collision')),5)
        front=model.find("link/visual[@name='front']/geometry/box/size").text
        self.assertAlmostEqual(float(front.split()[2]),.18)
        self.assertIsNotNone(model.find("link/visual[@name='MAT_BOX001']"))

    def test_labels_self_decode_and_have_quiet_zones(self):
        with tempfile.TemporaryDirectory() as folder:
            records=s.prepare(Path(folder))
            self.assertEqual(len(records),4)
            self.assertEqual({r['payload'] for r in records},
                             {'LOC:A-01','LOC:A-02','MAT:BOX001','MAT:BOX002'})
            plane=ET.fromstring(s.box_xml('BOX001','A-01')).find("model/link/visual[@name='MAT_BOX001']/geometry/plane/size")
            physical_side=float(plane.text.split()[0])
            self.assertEqual(physical_side,s.CONFIG['label_side_m'])
            self.assertTrue(all(r['quiet_zone_modules']==4 and r['physical_side_m']==physical_side for r in records))

    def test_native_pose_overrides_stale_structural_scene_position(self):
        rpc=s.Transport.__new__(s.Transport);rpc.Empty=NS;rpc.Scene=NS
        rpc.pose_lock=threading.Lock()
        name=s.PREFIX+'BOX001';obj=s.expected_model(s.box_xml('BOX001','A-01'));obj['entity_id']=27
        rpc.poses={27:{'name':name,'position':s.slots()['A-02'],'orientation':[0,0,0,1],
                      'sensor_stamp':10,'received_steady_s':time.monotonic()}}
        rpc.request=Mock(return_value=(True,NS(model=[NS(name='rack_a_north'),NS(name=name)]),{}))
        with patch('slot_scene.observed_model',return_value=deepcopy(obj)):
            observed=rpc.scene()[name]
        self.assertEqual(observed['position'],s.slots()['A-02'])
        self.assertEqual(observed['scene_info_position'],s.slots()['A-01'])

    def test_stale_or_mismatched_pose_is_not_replaced_with_expected_value(self):
        rpc=s.Transport.__new__(s.Transport);rpc.Empty=NS;rpc.Scene=NS
        rpc.pose_lock=threading.Lock();name=s.PREFIX+'BOX001'
        obj=s.expected_model(s.box_xml('BOX001','A-01'));obj['entity_id']=27
        rpc.request=Mock(return_value=(True,NS(model=[NS(name='rack_a_north'),NS(name=name)]),{}))
        for pose in [{},{27:{'name':name,'received_steady_s':time.monotonic()-2}},
                     {27:{'name':'foreign','received_steady_s':time.monotonic()}}]:
            rpc.poses=pose
            with patch('slot_scene.observed_model',return_value=deepcopy(obj)):
                with self.assertRaises(RuntimeError):rpc.scene()

    def test_update_confirmation_requires_an_actual_post_dispatch_event(self):
        rpc=s.Transport.__new__(s.Transport);rpc.pose_lock=threading.Lock()
        rpc.pose_changed=threading.Condition(rpc.pose_lock);rpc.poses={};rpc.last_pose_received=-1
        name=s.PREFIX+'BOX001';expected=s.expected_model(s.box_xml('BOX001','A-02'))
        dispatched=time.monotonic()
        def deliver():
            time.sleep(.02)
            with rpc.pose_changed:
                rpc.poses={27:{'name':name,'position':s.slots()['A-02'],'orientation':[0,0,0,1]}}
                rpc.last_pose_received=time.monotonic();rpc.pose_changed.notify_all()
        thread=threading.Thread(target=deliver);thread.start()
        result=rpc.wait_mutation_update(name,expected,dispatched);thread.join(timeout=1)
        self.assertTrue(result['confirmed']);self.assertGreater(result['received_steady_s'],dispatched)
        self.assertFalse(thread.is_alive())

    def test_old_matching_pose_cannot_confirm_a_new_mutation(self):
        rpc=s.Transport.__new__(s.Transport);rpc.pose_lock=threading.Lock()
        rpc.pose_changed=threading.Condition(rpc.pose_lock)
        name=s.PREFIX+'BOX001';expected=s.expected_model(s.box_xml('BOX001','A-02'))
        rpc.poses={27:{'name':name,'position':s.slots()['A-02'],'orientation':[0,0,0,1]}}
        rpc.last_pose_received=time.monotonic()-1
        self.assertFalse(rpc.wait_mutation_update(name,expected,time.monotonic())['confirmed'])


if __name__ == '__main__':unittest.main(verbosity=2)
