"""Offline editor integration guards; not camera or Nav2 acceptance."""
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from unittest.mock import patch
import xml.etree.ElementTree as ET
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from slot_editor import WarehouseSlots, decode_slot_frame
from slot_scene import CONFIG, box_xml, fixture_xml, slots
from slot_scene import SlotScene,SceneUnavailable
from slot_operations import SlotOperations


class EditorGuards(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);(self.root/'logs').mkdir()
        self.snapshot={'ages':{'clock':.01,'scan':.01,'odom':.01},'active_actions':[]}
        self.robot=Mock();self.robot.manual=False;self.robot.stopped.return_value=True
        self.robot.snapshot.side_effect=lambda:self.snapshot.copy()
        self.patrol=NS(lock=threading.RLock(),current={'state':'idle'},manual_lock=None,owner=Mock())
        self.cycle=NS(reserved=False,slot_inventory=Mock(return_value={'version':'W2.21','inspection_id':None}));self.cabinet=NS(observing=False)
        self.editor=WarehouseSlots(self.robot,self.patrol,self.cabinet,self.cycle,self.root)

    def tearDown(self):self.tmp.cleanup()

    def test_idle_stopped_context_is_allowed(self):self.assertTrue(self.editor.guard())

    def test_active_navigation_is_refused(self):
        self.snapshot['active_actions']=['navigate_to_pose']
        with self.assertRaises(ValueError):self.editor.guard()

    def test_cancel_blocks_subsequent_mutations_during_an_edit(self):
        self.editor.busy=True;self.editor.cancel_current()
        with self.assertRaises(ValueError):self.editor.guard()
        self.editor.busy=False;self.assertTrue(self.editor.guard())

    def test_nonstopped_or_stale_odometry_is_refused(self):
        self.robot.stopped.return_value=False
        with self.assertRaises(ValueError):self.editor.guard()
        self.robot.stopped.return_value=True;self.snapshot['ages']['odom']=2
        with self.assertRaises(ValueError):self.editor.guard()

    def test_manual_and_patrol_and_cycle_ownership_are_refused(self):
        self.robot.manual=True
        with self.assertRaises(ValueError):self.editor.guard()
        self.robot.manual=False;self.patrol.current['state']='navigating'
        with self.assertRaises(ValueError):self.editor.guard()
        self.patrol.current['state']='idle';self.cycle.reserved=True
        with self.assertRaises(ValueError):self.editor.guard()

    def test_unknown_input_cannot_specify_arbitrary_pose_or_entity(self):
        for body in [{'operation':'set_pose','box':'robot'},{'operation':'move','pose':[0,0,0]}]:
            with self.assertRaises(ValueError):self.editor.apply(body)
        self.assertFalse(self.editor.busy)

    def test_failed_scene_query_releases_owner_and_task_lock(self):
        rpc=NS(scene=Mock(side_effect=SceneUnavailable('OFFLINE scene unavailable')),events=[])
        self.editor.rpc=rpc;self.editor.editor=SlotScene(rpc);self.editor.enabled=True
        self.editor.scene_actions=SlotOperations(self.editor.editor,self.root)
        with patch('slot_scene.HERE',self.root):
            with self.assertRaises(RuntimeError):self.editor.apply({'operation':'add','box':'BOX001','slot':'A-01'})
        rpc.scene.assert_called_once()
        self.assertFalse(self.editor.busy)
        self.assertEqual(self.patrol.owner.call_args.args,(False,))
        import fcntl
        with (self.root/'logs/task_runner.lock').open('a') as f:
            fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)

    def test_fresh_camera_capture_does_not_query_scene_truth(self):
        self.editor.enabled=True
        self.editor.refresh=Mock(side_effect=RuntimeError('Scene timeout'))
        self.editor.capture=Mock(return_value={'source':'native_Gazebo_robot_RGB','sensor_stamp':42})
        value=self.editor.apply({'operation':'capture'})
        self.assertEqual(value['status'],'PASS');self.editor.refresh.assert_not_called()
        self.assertFalse(self.editor.busy)

    def test_scene_error_blocks_edits_but_not_safe_camera_capture(self):
        self.editor.enabled=True;self.editor.last_error='Scene timeout';self.editor.read_at=10**20
        state=self.editor.snapshot()
        self.assertFalse(state['can_edit']);self.assertTrue(state['can_capture'])
        self.snapshot['active_actions']=['navigate_to_pose']
        self.assertFalse(self.editor.snapshot()['can_capture'])

    def test_new_collision_envelopes_stay_inside_existing_A_guard(self):
        world=Path(__file__).resolve().parents[1]/'worlds/warehouse.sdf.xacro'
        guard=ET.parse(world).find("world/model[@name='rack_a_north_guard']")
        center=list(map(float,guard.findtext('pose').split()))
        size=list(map(float,guard.findtext('link/collision/geometry/box/size').split()))
        for xml in [fixture_xml()]+[box_xml('BOX001',slot) for slot in slots()]:
            model=ET.fromstring(xml).find('model');origin=list(map(float,model.findtext('pose').split()))
            for hit in model.findall('link/collision'):
                pose=list(map(float,hit.findtext('pose').split()));dims=list(map(float,hit.findtext('geometry/box/size').split()))
                for axis in (0,1):
                    lo=origin[axis]+pose[axis]-dims[axis]/2;hi=origin[axis]+pose[axis]+dims[axis]/2
                    self.assertGreaterEqual(lo,center[axis]-size[axis]/2)
                    self.assertLessEqual(hi,center[axis]+size[axis]/2)


class CandidateDecoding(unittest.TestCase):
    def test_saved_real_robot_A_frame_decodes_four_actual_identities(self):
        image=cv2.imread(str(Path(__file__).parent/'fixtures/slots_A_4tags.png'))
        self.assertIsNotNone(image)
        decoded,audit=decode_slot_frame(image)
        self.assertEqual({x['text'] for x in decoded},{'LOC:A-01','LOC:A-02','MAT:BOX001','MAT:BOX002'})
        self.assertEqual(len(decoded),4)
        self.assertIn('initial_decoded',audit)

    def test_neighbor_code_outside_candidate_is_not_borrowed(self):
        points=np.array([[10,10],[50,10],[50,50],[10,50]],np.float32)
        neighbor=np.array([[[55,55],[70,55],[70,70],[55,70]]],np.float32)
        detector=Mock();detector.detectAndDecode.return_value=('MAT:BOX002',neighbor,None)
        with patch('slot_editor.decode_full_frame',return_value=([('',points)],{})),patch('slot_editor.cv2.QRCodeDetector',return_value=detector):
            decoded,audit=decode_slot_frame(np.zeros((100,100,3),np.uint8))
        self.assertEqual(decoded,[]);self.assertEqual(audit['candidate_redecode'],[])

    def test_blank_image_does_not_gain_ledger_or_simulator_identities(self):
        decoded,_=decode_slot_frame(np.full((540,960,3),127,np.uint8))
        self.assertEqual(decoded,[])


if __name__=='__main__':unittest.main(verbosity=2)
