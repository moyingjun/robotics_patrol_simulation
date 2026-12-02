"""Offline policy/ownership/snapshot contracts; not Gazebo acceptance evidence."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from cabinet_runtime import CabinetController, program_disposition
from cabinet_vision import CELL_IDS
from laya_client import build_request


def normal_vision():
    return {'status':'normal','complete':True,
        'cells':{name:{'observed':'empty','expected':'empty'} for name in CELL_IDS}}


class CabinetRuntimeTests(unittest.TestCase):
    def test_positively_observed_empty_can_pass_expected_empty(self):
        self.assertEqual(program_disposition(normal_vision())[0],'continue')

    def test_known_color_mismatch_is_held_even_with_other_unknown_cells(self):
        vision=normal_vision()
        vision['cells']['r1c1']={'observed':'yellow','expected':'red'}
        vision['cells']['r1c2']={'observed':'unknown','expected':'empty'}
        vision['complete']=False
        choice,reasons=program_disposition(vision)
        self.assertEqual(choice,'hold_review')
        self.assertTrue(any('r1c1' in reason for reason in reasons))

    def test_missing_goods_and_unexpected_goods_both_require_review(self):
        for observed,expected in [('empty','blue'),('green','empty')]:
            with self.subTest(observed=observed):
                vision=normal_vision()
                vision['cells']['r2c2']={'observed':observed,'expected':expected}
                self.assertEqual(program_disposition(vision)[0],'hold_review')

    def test_unknown_never_passes_even_if_top_level_claims_normal(self):
        vision=normal_vision()
        del vision['cells']['r2c4']
        self.assertEqual(program_disposition(vision)[0],'retry_observation')

    def test_wrong_cabinet_identity_is_held(self):
        vision=normal_vision();vision['status']='identity_mismatch'
        self.assertEqual(program_disposition(vision)[0],'hold_review')

    def test_multiple_qrs_request_another_observation(self):
        vision=normal_vision();vision['status']='ambiguous'
        self.assertEqual(program_disposition(vision)[0],'retry_observation')

    def test_grid_model_request_keeps_three_choices_and_actual_unknown(self):
        request=build_request({'cabinet_id':'A','image_quality':'unreadable','complete':False,
            'unknown_cells':['r1c1'],'counts':{'unknown':1},'expected_counts':{'red':1}})
        self.assertEqual(set(request['questions']['disposition']['criteria']),
                         {'continue','hold_review','retry_observation'})
        self.assertEqual(request['state']['画面'],'不可读')
        self.assertEqual(request['state']['未知货格'],['r1c1'])

    def make_controller(self, root):
        robot=Mock()
        robot.manual=False
        robot.snapshot.return_value={'active_actions':[]}
        robot.stopped.return_value=True
        robot.fresh_frame.return_value=object()
        patrol=Mock()
        patrol.lock=threading.RLock()
        patrol.current={'state':'idle'}
        patrol.manual_lock=None
        return CabinetController(robot,patrol,root),robot,patrol

    def test_observation_cannot_overlap_existing_navigation_or_manual(self):
        with tempfile.TemporaryDirectory() as temporary:
            controller,robot,patrol=self.make_controller(Path(temporary))
            patrol.current['state']='navigating'
            with self.assertRaises(ValueError):controller.observe('A')
            patrol.owner.assert_not_called()
            patrol.current['state']='idle';robot.manual=True
            with self.assertRaises(ValueError):controller.observe('A')
            self.assertFalse(controller.observing)

    def test_plan_snapshot_is_separate_from_later_live_config_changes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);(root/'config').mkdir();(root/'logs').mkdir()
            plan={'schema_version':1,'plan_id':'unit-test-only','cabinets':{
                name:{'destination':'inspection_'+name.lower(),'qr':'CAB:'+name,
                      'cells':{cell:'empty' for cell in CELL_IDS}} for name in ('A','B')}}
            original=json.dumps(plan).encode()
            (root/'config/cabinet_plan.json').write_bytes(original)
            (root/'config/cabinet_calibration.json').write_text('{}')
            controller,_,_=self.make_controller(root)
            controller.begin_round('offline_contract_test')
            (root/'config/cabinet_plan.json').write_text('{"changed":true}')
            self.assertEqual((controller.folder/'plan.json').read_bytes(),original)
            self.assertEqual(controller.round['plan_sha256'],hashlib.sha256(original).hexdigest())
            self.assertEqual(controller.round['plan']['plan_id'],'unit-test-only')

    def test_evidence_path_cannot_escape_round_root(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            controller,_,_=self.make_controller(root)
            (root/'outside.json').write_text('{}')
            with self.assertRaises(ValueError):controller.evidence_file('../../outside.json')


if __name__=='__main__':unittest.main()
