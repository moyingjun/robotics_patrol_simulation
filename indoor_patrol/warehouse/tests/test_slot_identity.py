"""W2.21 offline business/geometry tests. No ROS, simulator or motion calls.

Synthetic quads explicitly test rules; saved real pixels test only historical
image replay. Neither is evidence of a NEW Gazebo run.
"""
from copy import deepcopy
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from slot_identity import evaluate_identity, validate_ledger
from slot_editor import WarehouseSlots, decode_slot_frame
from business_cycle import BusinessCycle

ROOT = Path(__file__).resolve().parents[1]
LEDGER = json.loads((ROOT/'config/sku_ledger.json').read_text(encoding='utf-8'))


def qr(text, x, y, side=80):
    return {'text':text, 'corners':[[x,y],[x+side,y],[x+side,y+side],[x,y+side]], 'method':'synthetic_test'}


def codes(swapped=False):
    return [qr('LOC:A-01',200,390),qr('MAT:BOX002' if swapped else 'MAT:BOX001',200,245),
            qr('LOC:A-02',520,390),qr('MAT:BOX001' if swapped else 'MAT:BOX002',520,245)]


class GeometryRules(unittest.TestCase):
    def evaluate(self, decoded):return evaluate_identity(decoded, LEDGER)['results']

    def test_A_normal_two_boxes(self):
        self.assertEqual([x['status'] for x in self.evaluate(codes())], ['MATCH','MATCH'])

    def test_B_same_color_swapped_boxes(self):
        result=self.evaluate(codes(True))
        self.assertEqual([x['status'] for x in result], ['WRONG_MATERIAL']*2)
        self.assertEqual([x['actual_sku'] for x in result], ['SKU-002','SKU-001'])

    def test_C_unreadable_mat_is_unknown_not_missing(self):
        result=self.evaluate([x for x in codes() if x['text']!='MAT:BOX001'])
        self.assertEqual([x['status'] for x in result], ['UNKNOWN','MATCH'])
        self.assertTrue(all(x['quantity'] is None for x in result))

    def test_array_order_is_irrelevant(self):
        self.assertEqual(self.evaluate(codes()),self.evaluate(list(reversed(codes()))))

    def test_material_in_between_columns_is_not_guessed(self):
        rows=self.evaluate(codes()[:1]+[qr('MAT:BOX001',360,245)]+codes()[2:])
        self.assertEqual(rows[0]['status'],'UNKNOWN')

    def test_multiple_materials_in_one_column_are_unknown(self):
        result=self.evaluate(codes()+[qr('MAT:OTHER',200,155)])
        self.assertEqual(result[0]['status'],'UNKNOWN')

    def test_duplicate_material_id_is_not_a_match(self):
        decoded=codes();decoded[3]['text']='MAT:BOX001'
        self.assertEqual([x['status'] for x in self.evaluate(decoded)],['UNKNOWN']*2)

    def test_duplicate_loc_is_not_reassigned(self):
        decoded=codes();decoded[2]['text']='LOC:A-01'
        self.assertEqual([x['status'] for x in self.evaluate(decoded)],['UNKNOWN']*2)

    def test_wrong_loc_does_not_relocate_observation(self):
        decoded=codes();decoded[0]['text']='LOC:B-01'
        self.assertEqual([x['status'] for x in self.evaluate(decoded)],['UNKNOWN','MATCH'])

    def test_unregistered_mat_is_unknown(self):
        decoded=codes();decoded[1]['text']='MAT:NOT_IN_LEDGER'
        self.assertEqual(self.evaluate(decoded)[0]['status'],'UNKNOWN')

    def test_cab_code_cannot_become_material(self):
        decoded=codes();decoded[1]['text']='CAB:A'
        self.assertEqual(self.evaluate(decoded)[0]['status'],'UNKNOWN')

    def test_bad_or_off_image_quads_are_rejected(self):
        for points in ([[0,0]]*4, [[-10,5],[10,5],[10,25],[-10,25]], [[float('nan'),0]]*4):
            decoded=codes();decoded[0]['corners']=points
            self.assertEqual(self.evaluate(decoded)[0]['status'],'UNKNOWN')

    def test_no_scene_or_plan_identity_is_injected_into_blank_frame(self):
        self.assertEqual([x['actual_material'] for x in self.evaluate([])],[None,None])

    def test_bad_ledger_mapping_is_rejected(self):
        ledger=deepcopy(LEDGER);ledger['slots'][0]['expected_sku']='SKU-002'
        with self.assertRaises(ValueError):validate_ledger(ledger)

    def test_saved_real_pixels_replay_four_codes_and_geometry(self):
        image=cv2.imread(str(ROOT/'tests/fixtures/slots_A_4tags.png'))
        decoded,_=decode_slot_frame(image)
        result=self.evaluate(decoded)
        self.assertEqual([x['status'] for x in result],['MATCH','MATCH'])
        self.assertEqual([x['actual_material'] for x in result],['MAT:BOX001','MAT:BOX002'])


class ExistingCycleIntegration(unittest.TestCase):
    def setUp(self):
        # These legacy domain tests use non-image sentinel bytes. Occupancy is
        # an explicitly assumed input here; real-pixel W2.29 tests do not mock it.
        from unittest.mock import patch
        occupancy=patch('slot_occupancy.classify_occupancy',return_value={'results':{
            'LOC:'+s:{'state':'PRESENT','source':'OFFLINE_ASSUMED_OCCUPANCY','reason':'identity-only fixture'}
            for s in ('A-01','A-02')}})
        occupancy.start();self.addCleanup(occupancy.stop)
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
        (self.root/'config').mkdir();(self.root/'logs/slot_edits').mkdir(parents=True)
        for name in ('sku_ledger.json','cabinet_plan.json'):
            shutil.copy2(ROOT/'config'/name,self.root/'config'/name)
        self.state={'active_actions':[], 'ages':{x:.01 for x in ('clock','scan','odom','camera')}}
        self.robot=Mock(manual=False);self.robot.snapshot.side_effect=lambda:deepcopy(self.state)
        self.robot.stopped.return_value=True
        self.robot.pose.return_value={'x':2.1,'y':5.8,'yaw':0,'fresh':True}
        self.patrol=NS(lock=threading.RLock(),manual_lock=None,current={'state':'idle'},owner=Mock(),stop=Mock())
        self.cabinet=NS(observing=False)
        self.cycle=BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
        self.cycle.begin_slot_inspection();self.serial=0

    def tearDown(self):self.tmp.cleanup()

    def capture(self, decoded=None):
        self.serial+=1;name='synthetic_capture_'+str(self.serial)
        folder=self.root/'logs/slot_edits'/name;folder.mkdir()
        (folder/'raw.png').write_bytes(b'OFFLINE_FIXTURE_NOT_CAMERA_PNG')
        (folder/'image.pb').write_bytes(b'OFFLINE_FIXTURE_NOT_NATIVE_MESSAGE')
        capture={'source':'native_Gazebo_robot_RGB','inspection_id':self.cycle.current['cycle_id'],
            'observation_id':name,'timestamp':datetime.now().astimezone().isoformat(),
            'sensor_stamp':100.+self.serial,'resolution':[960,540],'decoded':codes() if decoded is None else decoded,
            'topic':'/inspection/camera/image','at_inspection_a':True,'robot_pose':self.robot.pose(),
            'raw_image':'/slot-evidence/'+name+'/raw.png',
            'png_sha256':hashlib.sha256((folder/'raw.png').read_bytes()).hexdigest(),
            'raw_message_sha256':hashlib.sha256((folder/'image.pb').read_bytes()).hexdigest()}
        (folder/'camera.json').write_text(json.dumps(capture))
        return capture,folder

    def submit(self, decoded=None):return self.cycle.submit_slot_capture(*self.capture(decoded))

    def test_A_normal_zero_orders(self):
        self.submit();self.assertEqual(self.cycle.current['work_orders'],[])
        self.assertEqual([x['status'] for x in self.cycle.slot_inventory()['results']],['MATCH']*2)

    def test_B_swapped_two_existing_schema_orders(self):
        result=self.submit(codes(True));orders=self.cycle.current['work_orders']
        self.assertEqual(len(orders),2)
        self.assertEqual({x['type'] for x in orders},{'wrong_material'})
        for order in orders:
            self.assertEqual(order['status'],'open');self.assertIsNone(order['closure_evidence'])
            self.assertEqual(order['inspection_id'],self.cycle.current['cycle_id'])
            self.assertTrue(order['source_evidence']['raw_image'].startswith('/cycle-evidence/'))
            self.assertTrue(order['actual_material'].startswith('MAT:'))
        self.assertEqual(len(result['inventory']['work_orders']),2)

    def test_C_unknown_generates_no_wrong_or_missing_order(self):
        self.submit([x for x in codes() if not x['text'].startswith('MAT:')])
        self.assertEqual(self.cycle.current['work_orders'],[])
        self.assertEqual([x['status'] for x in self.cycle.slot_inventory()['results']],['UNKNOWN']*2)

    def test_D_exact_duplicate_and_new_frame_same_anomaly_are_deduped(self):
        capture,folder=self.capture(codes(True))
        self.cycle.submit_slot_capture(capture,folder)
        ids=[x['id'] for x in self.cycle.current['work_orders']]
        again=self.cycle.submit_slot_capture(capture,folder)
        self.assertTrue(again['duplicate']);self.assertEqual(len(self.cycle.current['inspection']['observations']),1)
        self.submit(codes(True))
        self.assertEqual([x['id'] for x in self.cycle.current['work_orders']],ids)
        self.assertEqual(len(self.cycle.current['inspection']['observations']),2)

    def test_E_restore_is_match_but_does_not_close_orders(self):
        self.submit(codes(True));self.submit()
        inventory=self.cycle.slot_inventory()
        self.assertEqual([x['status'] for x in inventory['results']],['MATCH']*2)
        self.assertEqual([x['status'] for x in inventory['work_orders']],['open']*2)
        self.assertTrue(all(x['work_order_ids'] for x in inventory['results']))
        self.assertFalse(self.cycle.reserved,'Passive open orders must not prevent manual box restoration')

    def test_plan_is_frozen_not_scene_editor_plan(self):
        changed=deepcopy(LEDGER);changed['slots'][0].update(expected_material='MAT:BOX002',expected_sku='SKU-002')
        (self.root/'config/sku_ledger.json').write_text(json.dumps(changed))
        self.submit();self.assertEqual(self.cycle.slot_inventory()['results'][0]['status'],'MATCH')

    def test_older_sensor_frame_is_refused(self):
        self.submit();capture,folder=self.capture();capture['sensor_stamp']=50
        (folder/'camera.json').write_text(json.dumps(capture))
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)

    def test_hash_tamper_and_client_supplied_decodes_are_refused(self):
        capture,folder=self.capture();(folder/'raw.png').write_bytes(b'tampered')
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)
        capture,folder=self.capture();capture['decoded']=codes(True)
        with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)

    def test_non_a_or_wrong_round_capture_is_refused(self):
        for changes in ({'at_inspection_a':False},{'inspection_id':'old_round'}):
            capture,folder=self.capture();capture.update(changes)
            (folder/'camera.json').write_text(json.dumps(capture))
            with self.assertRaises(ValueError):self.cycle.submit_slot_capture(capture,folder)

    def test_archive_reload_and_legacy_repair_are_safe(self):
        self.submit(codes(True));original=deepcopy(self.cycle.current['work_orders'])
        restored=BusinessCycle(self.robot,self.patrol,self.cabinet,self.root)
        self.assertEqual(restored.current['work_orders'],original)
        self.assertTrue(restored.archive_directory(restored.current['cycle_id']).is_dir())
        with self.assertRaises(ValueError):restored.resume('clear_occlusion_and_recheck','not allowed')

    def test_new_round_retains_old_open_ticket_archive(self):
        self.submit(codes(True));old=self.cycle.folder
        self.cycle.begin_slot_inspection();self.submit()
        self.assertEqual([x['status'] for x in json.loads((old/'cycle.json').read_text())['work_orders']],['open']*2)
        self.assertEqual(self.cycle.current['work_orders'],[])

    def test_real_capture_method_reaches_ledger_without_scene_readback(self):
        editor=WarehouseSlots(self.robot,self.patrol,self.cabinet,self.cycle,self.root)
        frame=cv2.imread(str(ROOT/'tests/fixtures/slots_A_4tags.png'))
        editor.camera=NS(fresh=Mock(return_value=(999.,1.,frame,b'OFFLINE_NATIVE_MESSAGE_STUB')))
        editor.enabled=True
        editor.refresh=Mock(side_effect=AssertionError('Scene truth must not be queried by capture'))
        folder=self.root/'logs/slot_edits/replayed_real_pixels';folder.mkdir()
        result=editor.capture(folder)
        self.assertEqual(result['business_result'],'EVALUATED')
        self.assertEqual([x['status'] for x in result['inventory']['results']],['MATCH']*2)
        editor.refresh.assert_not_called()
        self.patrol.owner.assert_not_called()


if __name__=='__main__':unittest.main(verbosity=2)
