"""Synthetic transport-contract unit tests; these do not contact Gazebo.

Real transport and Scene evidence lives in logs/cycle_persistent_rpc_probe.
"""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cycle_gz_rpc as module

XML = '''<sdf><model name="patrol_cabinet_grid_v1_A"><pose>1 2 3 0 0 0</pose>
<link name="link"><visual name="cargo_r1c1"><pose>.1 .2 .008 0 0 0</pose>
<geometry><box><size>.08 .11 .012</size></box></geometry>
<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
</visual></link></model></sdf>'''


class Entity:
    MODEL = 2


class RPCContractTests(unittest.TestCase):
    def setUp(self):
        # Avoid importing/constructing the real transport in offline tests.
        self.rpc = module.GazeboSceneRPC.__new__(module.GazeboSceneRPC)
        self.rpc.Entity, self.rpc.EntityFactory = Entity, NS
        self.rpc.Boolean, self.rpc.Empty, self.rpc.Scene = NS, NS, NS
        self.rpc.lock = threading.Lock()
        self.rpc.readback_attempts = 3
        self.rpc._request = Mock()
        self.guard = Mock(return_value=True)
        self.name = module.OWNED_NAMES[0]
        self.sleep = patch('cycle_gz_rpc.time.sleep').start()

    def tearDown(self):
        patch.stopall()

    def response(self, ok, response):
        return ok, response, {'transport_result':ok,'elapsed_seconds':.001}

    def test_lost_ack_is_not_forged_when_absence_is_confirmed(self):
        self.rpc._request.side_effect = [self.response(False,NS(data=False)),
            self.response(True,NS(model=[]))]
        result = self.rpc.mutate('remove',self.name,guard=self.guard)
        self.assertFalse(result['acknowledged'])
        self.assertTrue(result['confirmed'])
        self.assertEqual(result['outcome'],'world_confirmed_without_positive_ack')
        self.assertEqual(result['confirmation_source'],'Gazebo_scene_info')

    def test_positive_ack_cannot_override_model_still_present(self):
        model = NS(name=self.name)
        self.rpc._request.side_effect = [self.response(True,NS(data=True))]+[
            self.response(True,NS(model=[model]))]*3
        with patch('cycle_gz_rpc.observed_model',return_value={'name':self.name}):
            result = self.rpc.mutate('remove',self.name,guard=self.guard)
        self.assertTrue(result['acknowledged'])
        self.assertFalse(result['confirmed'])
        self.assertEqual(len(result['readbacks']),3)
        self.assertEqual(self.rpc._request.call_count,4)

    def test_lost_create_ack_requires_full_visual_match(self):
        self.rpc._request.side_effect = [self.response(False,NS(data=False)),
            self.response(True,NS(model=[NS(name=self.name)]))]
        observed = module.expected_model(XML)
        observed['entity_id'] = 777
        with patch('cycle_gz_rpc.observed_model',return_value=observed):
            result = self.rpc.mutate('create',self.name,XML,self.guard)
        self.assertTrue(result['confirmed'])
        self.assertFalse(result['acknowledged'])
        self.assertEqual(result['readbacks'][0]['observed_model']['entity_id'],777)

    def test_wrong_color_cannot_pass_even_if_name_and_ack_match(self):
        self.rpc._request.side_effect = [self.response(True,NS(data=True))]+[
            self.response(True,NS(model=[NS(name=self.name)]))]*3
        observed = module.expected_model(XML)
        observed['visuals']['cargo_r1c1']['diffuse'] = [0,1,0,1]
        with patch('cycle_gz_rpc.observed_model',return_value=observed):
            result = self.rpc.mutate('create',self.name,XML,self.guard)
        self.assertFalse(result['confirmed'])
        self.assertIn('diffuse',str(result['readbacks'][0]['differences']))

    def test_extra_cargo_visual_cannot_pass(self):
        expected = module.expected_model(XML)
        observed = deepcopy(expected)
        observed['visuals']['cargo_r2c4_cover'] = {}
        self.assertIn('visual names differ',str(module.differences(expected,observed)))

    def test_protobuf_precision_and_quaternion_sign_are_tolerated(self):
        expected = module.expected_model(XML)
        observed = deepcopy(expected)
        observed['position'][0] += .0000001
        observed['orientation'] = [-value for value in expected['orientation']]
        self.assertEqual(module.differences(expected,observed),[])

    def test_stop_guard_prevents_any_mutation(self):
        for result in (False,):
            self.guard.return_value = result
            with self.assertRaises(RuntimeError):
                self.rpc.mutate('remove',self.name,guard=self.guard)
        self.rpc._request.assert_not_called()

    def test_guard_rechecked_immediately_before_dispatch(self):
        self.guard.side_effect = [True,False]
        with self.assertRaises(RuntimeError):
            self.rpc.mutate('remove',self.name,guard=self.guard)
        self.rpc._request.assert_not_called()

    def test_foreign_model_name_is_rejected(self):
        with self.assertRaises(ValueError):
            self.rpc.mutate('remove','turtlebot3',guard=self.guard)
        self.rpc._request.assert_not_called()

    def test_sdf_cannot_rename_an_owned_entity(self):
        with self.assertRaises(ValueError):
            self.rpc.mutate('create',self.name,XML.replace(self.name,module.OWNED_NAMES[1]),self.guard)
        self.rpc._request.assert_not_called()

    def test_readback_failure_never_claims_completed_mutation(self):
        self.rpc._request.side_effect = [self.response(False,None)]*4
        result = self.rpc.mutate('remove',self.name,guard=self.guard)
        self.assertFalse(result['confirmed'])
        self.assertFalse(result['acknowledged'])
        self.assertEqual(len(result['readbacks']),3)

    def test_persistent_node_is_constructed_once(self):
        with patch('cycle_gz_rpc._instance',None), patch('cycle_gz_rpc.GazeboSceneRPC') as factory:
            first = module.persistent_rpc()
            self.assertIs(first,module.persistent_rpc())
            factory.assert_called_once()


if __name__ == '__main__':
    unittest.main()
