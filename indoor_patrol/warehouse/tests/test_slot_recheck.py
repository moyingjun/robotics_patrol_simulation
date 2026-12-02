"""W2.22 OFFLINE fixtures. Valid protobuf/PNG containers, synthetic QR quads.

No ROS node, simulator or live service is started or altered by these tests.
"""
from copy import deepcopy
from datetime import datetime, timedelta
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from business_cycle import BusinessCycle
from slot_editor import WarehouseSlots, NativeCamera
from test_slot_identity import codes

ROOT=Path(__file__).resolve().parents[1]


def native(frame,stamp):
    msg=Image();msg.width=frame.shape[1];msg.height=frame.shape[0];msg.step=msg.width*3
    msg.pixel_format_type=msg.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_name['RGB_INT8'].number
    msg.data=cv2.cvtColor(frame,cv2.COLOR_BGR2RGB).tobytes()
    msg.header.stamp.sec=int(stamp);msg.header.stamp.nsec=round((stamp-int(stamp))*1e9)
    return msg


class RecheckRules(unittest.TestCase):
    def setUp(self):
        # Legacy timestamp/identity fixtures have flat synthetic pixels, not
        # bins. Isolate their assumed occupancy; W2.29 pixel tests are separate.
        from unittest.mock import patch
        occupancy=patch('slot_occupancy.classify_occupancy',return_value={'results':{
            'LOC:'+s:{'state':'PRESENT','source':'OFFLINE_ASSUMED_OCCUPANCY','reason':'freshness-only fixture'}
            for s in ('A-01','A-02')}})
        occupancy.start();self.addCleanup(occupancy.stop)
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
        (self.root/'config').mkdir();(self.root/'logs/slot_edits').mkdir(parents=True)
        for name in ('sku_ledger.json','cabinet_plan.json'):shutil.copy2(ROOT/'config'/name,self.root/'config'/name)
        self.robot=Mock(manual=False);self.robot.stopped.return_value=True
        self.robot.snapshot.return_value={'active_actions':[],'ages':{x:.01 for x in ('clock','scan','odom','camera')}}
        self.robot.pose.return_value={'x':2.1,'y':5.8,'yaw':0,'fresh':True}
        self.robot.get_clock.return_value.now.return_value.nanoseconds=100_000_000_000
        self.patrol=NS(lock=threading.RLock(),manual_lock=None,current={'state':'idle'},owner=Mock(),stop=Mock())
        self.cabinet=NS(observing=False)
        self.cycle=BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
        self.cycle.begin_slot_inspection();self.serial=0;self.sim=100.;self.session='OFFLINE-camera-session'
        self.original,self.original_folder=self.capture(codes(True))
        self.cycle.submit_slot_capture(self.original,self.original_folder)
        self.ids=[x['id'] for x in self.cycle.current['work_orders']]

    def tearDown(self):self.tmp.cleanup()

    def request(self,identity=None):
        self.sim+=1
        boundary={'sensor_floor':self.sim,'requested_steady_s':time.monotonic(),'camera_session_id':self.session,
                  'source':'OFFLINE_SYNTHETIC_BOUNDARY'}
        return self.cycle.request_slot_recheck(identity or self.ids[0],boundary,
            {'transport':'OFFLINE_TEST_FIXTURE','authenticated':False},'OFFLINE synthetic request')

    def request_both(self):
        return [self.request(identity)['request'] for identity in self.ids]

    def capture(self,decoded,purpose='inspection',tasks=None,pixel=7,stamp=None):
        self.serial+=1;self.sim+=1;stamp=self.sim if stamp is None else stamp
        folder=self.root/'logs/slot_edits'/('OFFLINE_'+str(self.serial));folder.mkdir()
        frame=np.full((540,960,3),pixel,np.uint8)
        cv2.imwrite(str(folder/'raw.png'),frame);(folder/'image.pb').write_bytes(native(frame,stamp).SerializeToString())
        started=time.monotonic()
        capture={'source':'native_Gazebo_robot_RGB','topic':'/inspection/camera/image',
            'inspection_id':self.cycle.current['cycle_id'],'observation_id':folder.name,
            'timestamp':(datetime.now().astimezone()+timedelta(seconds=1)).isoformat(),
            'sensor_stamp':stamp,'resolution':[960,540],'decoded':deepcopy(decoded),
            'robot_pose':self.robot.pose(),'at_inspection_a':True,
            'raw_image':'/slot-evidence/'+folder.name+'/raw.png',
            'png_sha256':hashlib.sha256((folder/'raw.png').read_bytes()).hexdigest(),
            'raw_message_sha256':hashlib.sha256((folder/'image.pb').read_bytes()).hexdigest(),
            'purpose':purpose,'camera_session_id':self.session,
            'acquisition_started_steady_s':started,'received_steady_s':started+.001,
            'recheck_request_ids':[x['id'] for x in tasks or []]}
        (folder/'camera.json').write_text(json.dumps(capture))
        return capture,folder

    def submit_review(self,decoded,tasks=None,**kwargs):
        return self.cycle.submit_slot_capture(*self.capture(decoded,'recheck',tasks or self.cycle.pending_slot_rechecks(),**kwargs))

    def statuses(self):return [x['status'] for x in self.cycle.current['work_orders']]

    def test_A_correct_new_observation_closes_only_after_request(self):
        self.request_both();self.assertEqual(self.statuses(),['awaiting_recheck']*2)
        result=self.submit_review(codes())
        self.assertEqual(self.statuses(),['closed']*2)
        self.assertEqual(len(result['observation']['recheck_decisions']),2)
        for order in self.cycle.current['work_orders']:
            proof=order['closure_evidence']
            for name in ('work_order_id','original_observation_id','request_id','recheck_observation_id',
                         'location_code','expected_material','expected_sku','actual_material','actual_sku',
                         'raw_image','png_sha256','raw_message_sha256','rechecked_at','closed_at'):
                self.assertTrue(proof[name],name)
            self.assertEqual(proof['result'],'MATCH')

    def test_B_still_wrong_remains_open_with_failed_recheck(self):
        self.request_both();self.submit_review(codes(True))
        self.assertEqual(self.statuses(),['recheck_failed']*2)
        self.assertTrue(all(x['closure_evidence'] is None for x in self.cycle.current['work_orders']))

    def test_C_no_material_identity_is_unknown_not_match_or_missing(self):
        self.request_both();self.submit_review([x for x in codes() if x['text'].startswith('LOC:')])
        self.assertEqual(self.statuses(),['recheck_unknown']*2)
        self.assertTrue(all(x['closure_evidence'] is None for x in self.cycle.current['work_orders']))

    def test_D_pre_request_MATCH_cannot_be_relabelled_as_recheck(self):
        old,folder=self.capture(codes());self.cycle.submit_slot_capture(old,folder)
        tasks=self.request_both()
        old.update(purpose='recheck',recheck_request_ids=[x['id'] for x in tasks])
        (folder/'camera.json').write_text(json.dumps(old))
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(old,folder)
        self.assertEqual(self.statuses(),['awaiting_recheck']*2)

    def test_E_duplicate_new_frame_does_not_duplicate_closure_event(self):
        tasks=self.request_both();capture,folder=self.capture(codes(),'recheck',tasks)
        self.cycle.submit_slot_capture(capture,folder)
        before=deepcopy(self.cycle.current)
        duplicate=self.cycle.submit_slot_capture(capture,folder)
        self.assertTrue(duplicate['duplicate']);self.assertEqual(before,self.cycle.current)
        self.assertEqual(sum(x['event']=='identity_recheck_evaluated' for x in before['events']),1)

    def test_F_partial_repair_only_one_ticket_closes(self):
        self.request_both();self.submit_review([x for x in codes() if x['text']!='MAT:BOX002'])
        self.assertEqual(self.statuses(),['closed','recheck_unknown'])
        self.assertIsNone(self.cycle.current['work_orders'][1]['closure_evidence'])

    def test_G_original_observation_image_and_order_identity_unchanged(self):
        originals=deepcopy(self.cycle.current['work_orders'])
        original_record=deepcopy(self.cycle.current['inspection']['observations'][0])
        original_dir=self.cycle.folder/'inspection/camera_rounds'/self.original_folder.name
        hashes={x.name:hashlib.sha256(x.read_bytes()).hexdigest() for x in original_dir.iterdir()}
        self.request_both();self.submit_review(codes())
        self.assertEqual(self.cycle.current['inspection']['observations'][0],original_record)
        self.assertEqual(hashes,{x.name:hashlib.sha256(x.read_bytes()).hexdigest() for x in original_dir.iterdir()})
        for old,new in zip(originals,self.cycle.current['work_orders']):
            for key in ('id','source_evidence','actual_material','expected_sku','baseline_sensor_stamp'):
                self.assertEqual(old[key],new[key])
            self.assertNotEqual(new['closure_evidence']['raw_image'],old['source_evidence']['raw_image'])

    def test_requests_are_idempotent_and_not_authenticated_person_claims(self):
        one=self.request();two=self.request()
        self.assertEqual(one['request']['id'],two['request']['id']);self.assertTrue(two['duplicate'])
        self.assertEqual(len(self.cycle.pending_slot_rechecks()),1)
        source=one['request']['operation_source']
        self.assertIsNone(source['actor_identity']);self.assertFalse(source['authenticated'])
        self.assertEqual(sum(x['event']=='identity_recheck_requested' for x in self.cycle.current['events']),1)

    def test_ordinary_new_MATCH_even_after_request_does_not_close(self):
        self.request_both();self.cycle.submit_slot_capture(*self.capture(codes()))
        self.assertEqual(self.statuses(),['awaiting_recheck']*2)

    def test_old_sensor_stamp_with_new_filename_is_rejected(self):
        tasks=self.request_both()
        with self.assertRaises(ValueError):self.submit_review(codes(),tasks,stamp=100.)
        self.assertEqual(self.statuses(),['awaiting_recheck']*2)

    def test_copying_an_old_PNG_into_different_native_message_is_rejected(self):
        tasks=self.request_both();capture,folder=self.capture(codes(),'recheck',tasks,pixel=80)
        shutil.copy2(self.original_folder/'raw.png',folder/'raw.png')
        capture['png_sha256']=hashlib.sha256((folder/'raw.png').read_bytes()).hexdigest()
        (folder/'camera.json').write_text(json.dumps(capture))
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)
        self.assertEqual(self.statuses(),['awaiting_recheck']*2)

    def test_fresh_sensor_message_can_have_identical_PNG_pixels(self):
        self.request_both();capture,folder=self.capture(codes(),'recheck',self.cycle.pending_slot_rechecks(),pixel=7)
        self.assertEqual(capture['png_sha256'],self.original['png_sha256'])
        self.assertNotEqual(capture['raw_message_sha256'],self.original['raw_message_sha256'])
        self.cycle.submit_slot_capture(capture,folder);self.assertEqual(self.statuses(),['closed']*2)

    def test_new_failure_after_closed_order_is_new_episode(self):
        self.request_both();self.submit_review(codes());closed=deepcopy(self.cycle.current['work_orders'])
        self.cycle.submit_slot_capture(*self.capture(codes(True)))
        self.assertEqual(self.cycle.current['work_orders'][:2],closed)
        new=self.cycle.current['work_orders'][2:]
        self.assertEqual([x['status'] for x in new],['open']*2)
        self.assertFalse(set(self.ids)&{x['id'] for x in new})
        self.cycle.submit_slot_capture(*self.capture(codes(True)))
        self.assertEqual(len(self.cycle.current['work_orders']),4)

    def test_explicit_retry_after_failed_recheck_creates_one_new_attempt(self):
        self.request_both();self.submit_review(codes(True))
        fresh=self.request();repeat=self.request()
        self.assertFalse(fresh['duplicate']);self.assertTrue(repeat['duplicate'])
        self.assertEqual(len(self.cycle.pending_slot_rechecks()),1)

    def test_reloaded_camera_session_requires_explicit_new_request(self):
        old=self.request()['request'];self.session='OFFLINE-new-session'
        capture,folder=self.capture(codes(),'recheck',[old])
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)
        new=self.request()['request'];self.assertNotEqual(new['id'],old['id'])
        self.assertEqual(len(self.cycle.pending_slot_rechecks()),1)
        self.assertEqual(self.cycle.current['recheck']['tasks'][0]['status'],'interrupted')

    def test_no_new_camera_frame_cannot_close_any_order(self):
        self.request_both();editor=WarehouseSlots(self.robot,self.patrol,self.cabinet,self.cycle,self.root)
        editor.camera_session_id=self.session;editor.enabled=True
        editor.camera=NS(fresh=Mock(side_effect=RuntimeError('OFFLINE no fresh camera message')))
        with self.assertRaises(RuntimeError):editor.apply({'operation':'capture_recheck'})
        self.assertEqual(self.statuses(),['awaiting_recheck']*2)

    def test_actual_capture_entry_reaches_request_and_closure_rules(self):
        tasks=self.request_both();editor=WarehouseSlots(self.robot,self.patrol,self.cabinet,self.cycle,self.root)
        editor.camera_session_id=self.session;editor.enabled=True
        image=cv2.imread(str(ROOT/'tests/fixtures/slots_A_4tags.png'));stamp=self.sim+1
        def sample(**kwargs):
            self.assertEqual(kwargs['after_sensor_stamp'],max(x['camera_boundary']['sensor_floor'] for x in tasks))
            return stamp,time.monotonic(),image,native(image,stamp).SerializeToString()
        editor.camera=NS(fresh=sample)
        folder=self.root/'logs/slot_edits/OFFLINE_historical_pixels_capture';folder.mkdir()
        result=editor.capture(folder,recheck_tasks=tasks)
        self.assertEqual(result['business_result'],'EVALUATED');self.assertEqual(self.statuses(),['closed']*2)
        self.patrol.stop.assert_not_called();self.patrol.owner.assert_not_called()


class NativeFreshness(unittest.TestCase):
    def test_native_collector_rejects_late_delivery_of_pre_request_sensor_frame(self):
        node=NS(subscribe=Mock(return_value=True));camera=NativeCamera(node)
        frame=np.zeros((540,960,3),np.uint8)
        def producer():
            time.sleep(.02);camera.receive(native(frame,19.))
            time.sleep(.05);camera.receive(native(frame,21.))
        thread=threading.Thread(target=producer);thread.start()
        try:self.assertEqual(camera.fresh(after_sensor_stamp=20.)[0],21.)
        finally:thread.join(timeout=1)


if __name__=='__main__':unittest.main(verbosity=2)
