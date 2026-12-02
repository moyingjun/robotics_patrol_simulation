"""Offline deterministic-generation/executor contracts, NOT Gazebo acceptance.

RPCs are mocked here. Only the parent integration's real camera evidence can
establish that a visible simulator scene actually changed.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import cycle_scene
from cycle_domain import propose_work_orders, build_repair_tasks


def plan():
    colors = {'A': ['red','yellow','red','yellow','red','empty','yellow','empty'],
              'B': ['blue','green','blue','green','green','blue','empty','empty']}
    return {'schema_version': 1, 'plan_id': 'offline-only', '_plan_sha256': 'plan-test-hash',
            'cabinets': {cabinet: {'qr': 'CAB:'+cabinet,
                'cells': dict(zip(cycle_scene.CELL_IDS, values))} for cabinet,values in colors.items()}}


def observations(layout, approved):
    records = []
    for cabinet in ('A','B'):
        actual = layout['cabinets'][cabinet]
        records.append({'cabinet_id':cabinet, 'source':'real_robot_camera',
            'round_id':'offline-mocked-camera-record', 'raw_image':cabinet+'/raw.png',
            'sensor_stamp':100.0, 'plan_sha256':'plan-test-hash',
            'timestamp':'2026-10-30T01:00:00+08:00',
            'vision': {'decoded_qr':'CAB:'+cabinet, 'label_count':1,
                'status':'unreadable' if actual['occluded_cells'] else 'color_mismatch',
                'complete':not actual['occluded_cells'],
                'cells': {cell: {'observed':'unknown' if cell in actual['occluded_cells'] else color,
                    'expected':approved['cabinets'][cabinet]['cells'][cell]}
                    for cell,color in actual['cells'].items()}}})
    return records


def assets(root):
    folder = root/'assets/cabinet_grids/materials/textures'
    folder.mkdir(parents=True)
    # Not rendered; these bytes exist solely for URI/hash generation tests.
    for cabinet in ('A','B'):
        data = ('offline-unit-texture-'+cabinet).encode()
        (folder/(cabinet+'.png')).write_bytes(data)
        digest = hashlib.sha256(data).hexdigest()[:12]
        (folder/(cabinet+'_'+digest+'.png')).write_bytes(data)


class CycleSceneTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        assets(self.root)
        self.rpc = Mock(return_value=(True,'data: true\n'))
        self.guard = Mock(return_value=True)
        self.sleep = patch('cycle_scene.time.sleep').start()

    def tearDown(self):
        patch.stopall()
        self.temporary.cleanup()

    def apply(self, layout):
        return cycle_scene.apply_layout(layout,root=self.root,guard=self.guard,service_call=self.rpc)

    def repair(self, tasks, layout):
        return cycle_scene.apply_tasks(tasks,layout,root=self.root,guard=self.guard,service_call=self.rpc)

    def test_seeded_generation_repeats_and_does_not_mutate_plan(self):
        approved = plan(); before = deepcopy(approved)
        first = cycle_scene.build_layout(approved,'mixed',43)
        self.assertEqual(first,cycle_scene.build_layout(approved,'mixed',43))
        self.assertEqual(approved,before)
        physical = {json.dumps(cycle_scene.build_layout(approved,'seeded',seed)['cabinets'],sort_keys=True)
                    for seed in range(20)}
        self.assertGreater(len(physical),2)

    def test_mixed_is_two_swapped_colors_plus_one_distinct_omission(self):
        approved = plan(); layout = cycle_scene.build_layout(approved,'mixed',7)
        differences = [(cabinet,cell) for cabinet in ('A','B') for cell in cycle_scene.CELL_IDS
                       if layout['cabinets'][cabinet]['cells'][cell] != approved['cabinets'][cabinet]['cells'][cell]]
        self.assertEqual(len(differences),3)
        self.assertEqual(sum(layout['cabinets'][cabinet]['cells'][cell]=='empty' for cabinet,cell in differences),1)
        self.assertTrue(all(not x['occluded_cells'] for x in layout['cabinets'].values()))

    def test_occlusion_preserves_underlying_color_and_is_explicit(self):
        approved = plan(); layout = cycle_scene.build_layout(approved,'occluded',2)
        self.assertEqual({c:layout['cabinets'][c]['cells'] for c in ('A','B')},
                         {c:approved['cabinets'][c]['cells'] for c in ('A','B')})
        self.assertEqual(sum(len(c['occluded_cells']) for c in layout['cabinets'].values()),1)
        self.assertTrue(all(not c['occluded_cells'] for seed in range(25)
            for c in cycle_scene.build_layout(approved,'seeded',seed)['cabinets'].values()))

    def test_manual_overrides_are_validated_and_repeatable(self):
        layout = cycle_scene.build_layout(plan(),'manual',3,overrides={'B':{'r2c4':'yellow'}},occluded={'A':['r1c1']})
        self.assertEqual(layout['cabinets']['B']['cells']['r2c4'],'yellow')
        self.assertEqual(layout['cabinets']['A']['occluded_cells'],['r1c1'])
        for bad in ({'C':{'r1c1':'red'}},{'A':{'r3c1':'red'}},{'A':{'r1c1':'unknown'}}):
            with self.assertRaises(ValueError):cycle_scene.build_layout(plan(),'manual',0,overrides=bad)

    def test_sdf_keeps_calibrated_geometry_and_only_owned_model_name(self):
        layout=cycle_scene.build_layout(plan(),'occluded',3)
        doc=ET.fromstring(cycle_scene.model_xml('A',layout['cabinets']['A'],self.root))
        model=doc.find('model')
        self.assertEqual(model.attrib['name'],'patrol_cabinet_grid_v1_A')
        self.assertEqual(model.find('./link/visual/geometry/plane/size').text,'0.65 0.325')
        self.assertFalse(model.findall('.//collision'))
        covers=[v for v in model.findall('./link/visual') if v.attrib['name'].endswith('_cover')]
        self.assertEqual(len(covers),1)

    def test_success_requires_real_mutation_calls_and_persists_sdf_hashes(self):
        result=self.apply(cycle_scene.build_layout(plan(),'normal',0))
        self.assertTrue(result['completed'])
        self.assertEqual([x.args[0] for x in self.rpc.call_args_list],['remove','create','remove','create'])
        folder=Path(result['evidence_dir'])
        self.assertTrue((folder/'A.sdf').is_file() and (folder/'B.sdf').is_file())
        for cabinet in ('A','B'):
            operation=next(x for x in result['operations'] if x['operation']=='create_owned_model' and x['name'].endswith(cabinet))
            xml=(folder/(cabinet+'.sdf')).read_text().rstrip('\n')
            self.assertEqual(operation['sdf_sha256'],hashlib.sha256(xml.encode()).hexdigest())

    def test_missing_guard_and_busy_guard_issue_no_rpc(self):
        layout=cycle_scene.build_layout(plan())
        with self.assertRaises(ValueError):cycle_scene.apply_layout(layout,root=self.root,service_call=self.rpc)
        with self.assertRaises(RuntimeError):cycle_scene.apply_layout(layout,root=self.root,guard=lambda:False,service_call=self.rpc)
        self.rpc.assert_not_called()

    def test_remove_negative_ack_is_failure_not_silent_absence(self):
        self.rpc.return_value=(False,'data: false\n')
        with self.assertRaises(RuntimeError):self.apply(cycle_scene.build_layout(plan()))
        self.assertEqual(self.rpc.call_count,1)
        attempt=next((self.root/'logs/cycle_scene_runs').glob('*/scene_attempt.json'))
        data=json.loads(attempt.read_text())
        self.assertFalse(data['completed'])
        self.assertIn('removal not acknowledged',data['error'])

    def test_create_timeout_preserves_failure_and_never_claims_changed_scene(self):
        self.rpc.side_effect=[(True,'data: true\n'),(False,'Service call timed out')]
        with self.assertRaises(RuntimeError):self.apply(cycle_scene.build_layout(plan()))
        self.assertEqual(self.rpc.call_count,2)
        data=json.loads(next((self.root/'logs/cycle_scene_runs').glob('*/scene_attempt.json')).read_text())
        self.assertFalse(data['completed'])
        self.assertTrue(data['partial_scene_possible'])

    def test_cancellation_after_remove_does_not_continue_rpc(self):
        self.guard.side_effect=[True,True,False]
        with self.assertRaises(RuntimeError):self.apply(cycle_scene.build_layout(plan()))
        self.assertEqual(self.rpc.call_count,1)

    def test_cross_cabinet_swap_batch_never_overwrites_other_source(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'wrong_cabinet',4)
        records=observations(layout,approved)
        orders=propose_work_orders(records,approved,'test-cycle')
        tasks=build_repair_tasks(orders,records,approved)
        self.assertEqual([t['type'] for t in tasks],['relocate','relocate'])
        result=self.repair(tasks,layout)
        self.assertTrue(result['completed'])
        for cabinet in ('A','B'):
            self.assertEqual(result['layout']['cabinets'][cabinet]['cells'],approved['cabinets'][cabinet]['cells'])
        self.assertTrue(all(a['status']=='simulated_action_applied_pending_visual_recheck' for a in result['actions']))
        self.assertTrue(all(a['success'] is True and a['execution_kind']=='software_simulation_in_Gazebo'
                            for a in result['actions']))

    def test_mixed_repairs_only_observed_orders_with_one_restock(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'mixed',8)
        records=observations(layout,approved)
        tasks=build_repair_tasks(propose_work_orders(records,approved,'test-cycle'),records,approved)
        self.assertEqual(sum(t['type']=='restock' for t in tasks),1)
        result=self.repair(tasks,layout)
        self.assertEqual({c:result['layout']['cabinets'][c]['cells'] for c in ('A','B')},
                         {c:approved['cabinets'][c]['cells'] for c in ('A','B')})

    def test_quarantine_tracks_goods_instead_of_silently_deleting(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'manual',1,overrides={'A':{'r1c1':'blue'}})
        records=observations(layout,approved)
        tasks=build_repair_tasks(propose_work_orders(records,approved,'test-cycle'),records,approved)
        self.assertEqual({t['type'] for t in tasks},{'quarantine','restock'})
        result=self.repair(tasks,layout)
        self.assertEqual(result['layout']['cabinets']['A']['cells']['r1c1'],'red')
        self.assertEqual(result['layout']['staging_area'][0]['color'],'blue')

    def test_scene_drift_rejects_task_before_any_rpc(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'wrong_cabinet',7)
        records=observations(layout,approved)
        tasks=build_repair_tasks(propose_work_orders(records,approved,'test-cycle'),records,approved)
        target=tasks[0]['source']; previous=layout['cabinets'][target['cabinet_id']]['cells'][target['cell']]
        layout['cabinets'][target['cabinet_id']]['cells'][target['cell']]='yellow' if previous!='yellow' else 'red'
        with self.assertRaises(ValueError):self.repair(tasks,layout)
        self.rpc.assert_not_called()

    def test_no_work_order_or_mocked_source_cannot_authorize_automatic_repair(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'missing',3)
        records=observations(layout,approved)
        tasks=build_repair_tasks(propose_work_orders(records,approved,'test-cycle'),records,approved)
        missing_ids=deepcopy(tasks);missing_ids[0]['work_order_ids']=[]
        with self.assertRaises(ValueError):self.repair(missing_ids,layout)
        fake=deepcopy(tasks);fake[0]['preconditions'][0]['source_evidence']['source']='simulator_truth'
        with self.assertRaises(ValueError):self.repair(fake,layout)
        self.rpc.assert_not_called()

    def test_unknown_is_manual_and_does_not_mutate_visible_models(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'occluded',3)
        records=observations(layout,approved)
        tasks=build_repair_tasks(propose_work_orders(records,approved,'test-cycle'),records,approved)
        self.assertEqual([t['type'] for t in tasks],['manual_review'])
        result=self.repair(tasks,layout)
        self.assertEqual(result['layout'],layout)
        self.assertFalse(result['scene_changed'])
        self.rpc.assert_not_called()

    def test_cover_clear_requires_explicit_human_note_and_camera_work_order(self):
        approved=plan(); layout=cycle_scene.build_layout(approved,'occluded',3)
        records=observations(layout,approved)
        order=propose_work_orders(records,approved,'test-cycle')[0]
        task={'task_id':'clear-one','type':'clear_occlusion','work_order_ids':[order['id']],
            'source':{'cabinet_id':order['cabinet_id'],'cell':order['cell']},
            'preconditions':[{'cabinet_id':order['cabinet_id'],'cell':order['cell'],
                'observed':'unknown','expected':order['expected'],'source_evidence':order['source_evidence']}]}
        with self.assertRaises(ValueError):self.repair([task],layout)
        task.update(manual_approved=True,note='Offline test approves removing cover only')
        result=self.repair([task],layout)
        self.assertTrue(all(not c['occluded_cells'] for c in result['layout']['cabinets'].values()))
        self.assertEqual(result['layout']['cabinets']['A']['cells'],layout['cabinets']['A']['cells'])


if __name__ == '__main__':
    unittest.main()
