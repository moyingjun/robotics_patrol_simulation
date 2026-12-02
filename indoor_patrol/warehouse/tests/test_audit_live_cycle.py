"""Synthetic negative/contract tests. These are NOT real Gazebo acceptance.

The auditor separately opens the saved real run RGB and navigation evidence.
Mocks below test that missing/old/edited evidence cannot become a success.
"""
from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

SPEC=importlib.util.spec_from_file_location('audit_live_cycle',Path(__file__).with_name('audit_live_cycle.py'))
audit=importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


def plan():
    return {'cabinets':{name:{'qr':'CAB:'+name,'cells':dict.fromkeys(audit.CELL_IDS,'red')}
                        for name in ('A','B')}}


def vision(cabinet, values=None):
    cells={name:{'expected':'red','observed':'red'} for name in audit.CELL_IDS}
    for name,value in (values or {}).items():cells[name]['observed']=value
    return {'cells':cells,'decoded_qr':'CAB:'+cabinet,'complete':True,'status':'normal',
            'count_differences':{},'label_count':1}


def record(cabinet='A', *, round_id='initial',stamp=1,values=None):
    return {'cabinet_id':cabinet,'round_id':round_id,'raw_image':cabinet+'/raw.png',
        'annotated_image':cabinet+'/annotated.png','sensor_stamp':stamp,
        'timestamp':'2026-10-30T01:00:00+08:00','plan_sha256':'plan',
        'source':'real_robot_camera','vision':vision(cabinet,values),
        'model':{'source':'unavailable','error':'test service unavailable',
                 'model_response':None,'proposed_choice':None},
        'execution_choice':'continue','model_motion_authority':False,'image_sha256':{}}


def audited(item, raw_hash='before'):
    return {'record':item,'passed':True,'replayed':deepcopy(item['vision']),
        'images':{'raw_image':{'sha256':raw_hash}},'model_source':'unavailable'}


class AuditContracts(unittest.TestCase):
    def test_paths_cannot_escape_saved_evidence(self):
        with tempfile.TemporaryDirectory() as base:
            with self.assertRaises(ValueError):audit.contained(base,'../private_secret.png')

    def test_changed_state_requires_distinct_actual_image_bytes(self):
        initial={'observations':[audited(record(name,values={'r1c1':'empty'})) for name in ('A','B')]}
        final={'observations':[audited(record(name,round_id='recheck',stamp=2)) for name in ('A','B')]}
        result=audit.compare_stages(initial,final)
        self.assertTrue(all(x['changed_cells'] for x in result))
        self.assertTrue(all(not x['verified'] for x in result))
        self.assertTrue(all(not x['checks']['changed_classification_has_distinct_raw_RGB'] for x in result))

    def test_unchanged_shelf_can_have_same_bytes_but_not_old_stamp(self):
        first={'observations':[audited(record(name)) for name in ('A','B')]}
        later={'observations':[audited(record(name,round_id='recheck',stamp=2)) for name in ('A','B')]}
        self.assertTrue(all(x['verified'] for x in audit.compare_stages(first,later)))
        later['observations'][0]['record']['sensor_stamp']=1
        self.assertFalse(audit.compare_stages(first,later)[0]['verified'])

    def test_new_stamp_with_reused_round_is_not_new_round(self):
        first={'observations':[audited(record(name)) for name in ('A','B')]}
        later={'observations':[audited(record(name,stamp=2),'after') for name in ('A','B')]}
        self.assertTrue(all(not x['verified'] for x in audit.compare_stages(first,later)))

    def test_missing_cabinet_or_failed_pixels_reject_comparison(self):
        first={'observations':[audited(record())]}
        later={'observations':[audited(record(round_id='later',stamp=2),'after')]}
        later['observations'][0]['passed']=False
        self.assertTrue(all(not x['verified'] for x in audit.compare_stages(first,later)))

    def test_real_pixel_hash_and_replay_are_required(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);directory=folder/'A';directory.mkdir()
            pixels=np.zeros((540,960,3),dtype=np.uint8)
            for name in ('raw.png','annotated.png'):cv2.imwrite(str(directory/name),pixels)
            item=record();item['calibration_sha256']='calibration'
            item['image_sha256']={name:audit.sha((directory/name).read_bytes()) for name in ('raw.png','annotated.png')}
            with patch.object(audit,'inspect_cabinet',return_value=(vision('A'),pixels)),patch.object(audit,'program_disposition',return_value=('continue',[])):
                self.assertTrue(audit.audit_record(item,folder,plan(),{},'plan','calibration')['passed'])
                item['vision']['cells']['r1c1']['observed']='green'
                self.assertFalse(audit.audit_record(item,folder,plan(),{},'plan','calibration')['passed'])
                item['vision']=vision('A');item['image_sha256']['raw.png']='forged'
                self.assertFalse(audit.audit_record(item,folder,plan(),{},'plan','calibration')['passed'])

    def test_false_model_advice_is_preserved_and_has_no_override(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);directory=folder/'A';directory.mkdir()
            pixels=np.zeros((540,960,3),dtype=np.uint8)
            for name in ('raw.png','annotated.png'):cv2.imwrite(str(directory/name),pixels)
            item=record(values={'r1c1':'empty'});item['execution_choice']='hold_review'
            item['image_sha256']={name:audit.sha((directory/name).read_bytes()) for name in ('raw.png','annotated.png')}
            item['model']={'source':'laya','proposed_choice':'continue',
                'probabilities':dict.fromkeys(('continue','retry_observation','hold_review'),1/3),
                'model_request':{'state':{'货柜':'A'},'questions':{'disposition':{'criteria':dict.fromkeys(('continue','retry_observation','hold_review'),'test')}}},
                'model_response':{'answers':{'disposition':{'choice':'continue','probabilities':dict.fromkeys(('continue','retry_observation','hold_review'),1/3)}}}}
            item['vision']['model_observation']={'cabinet_id':'A','qr':'CAB:A','expected_qr':'CAB:A'}
            item['model']['model_request']['state']=audit.comparison_facts(item['vision']['model_observation'])
            with patch.object(audit,'inspect_cabinet',return_value=(item['vision'],pixels)),patch.object(audit,'program_disposition',return_value=('hold_review',[])):
                result=audit.audit_record(item,folder,plan(),{},'plan')
                self.assertTrue(result['passed'])
                self.assertFalse(result['model_agrees_with_program'])
                self.assertEqual(result['model_choice'],'continue')
                self.assertEqual(result['program_choice'],'hold_review')

    def test_capture_bound_reader_snapshot_is_used_and_tamper_is_rejected(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);directory=folder/'A';directory.mkdir()
            pixels=np.zeros((540,960,3),dtype=np.uint8)
            for name in ('raw.png','annotated.png'):cv2.imwrite(str(directory/name),pixels)
            item=record();item['image_sha256']={name:audit.sha((directory/name).read_bytes()) for name in ('raw.png','annotated.png')}
            source='def inspect_cabinet(*args):\n    return '+repr(vision('A'))+', None\n'
            snapshot=folder/'vision_source.py';snapshot.write_text(source)
            item['vision_implementation_sha256']=audit.sha(snapshot.read_bytes())
            with patch.object(audit,'inspect_cabinet',side_effect=AssertionError('current reader must not replace bound historical reader')),patch.object(audit,'program_disposition',return_value=('continue',[])):
                result=audit.audit_record(item,folder,plan(),{},'plan')
            self.assertTrue(result['passed'])
            self.assertTrue(result['vision_reader']['capture_source_hash_was_persisted'])
            snapshot.write_text(source+'# modified after capture\n')
            with patch.object(audit,'inspect_cabinet',return_value=(vision('A'),pixels)),patch.object(audit,'program_disposition',return_value=('continue',[])):
                result=audit.audit_record(item,folder,plan(),{},'plan')
            self.assertFalse(result['passed'])
            self.assertFalse(result['checks']['capture_vision_source_snapshot_hash'])
            snapshot.unlink()
            with patch.object(audit,'inspect_cabinet',return_value=(vision('A'),pixels)),patch.object(audit,'program_disposition',return_value=('continue',[])):
                result=audit.audit_record(item,folder,plan(),{},'plan')
            self.assertFalse(result['passed'])
            self.assertFalse(result['checks']['capture_vision_source_snapshot_exists'])

    def test_ack_and_fake_completed_state_do_not_replace_camera_or_navigation(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base)
            frozen=plan();plan_bytes=json.dumps(frozen).encode();calibration_bytes=b'{}'
            (folder/'plan.json').write_bytes(plan_bytes);(folder/'calibration.json').write_bytes(calibration_bytes)
            cycle={'cycle_id':'synthetic-negative','status':'completed','plan':frozen,
                'plan_sha256':audit.sha(plan_bytes),'calibration_sha256':audit.sha(calibration_bytes),
                'repair_tasks':[],'work_orders':[],
                'repair_actions':[{'task_id':'invented','success':True}]}
            (folder/'cycle.json').write_text(json.dumps(cycle))
            with patch.object(audit,'_private_evaluation',side_effect=AssertionError('private truth must be opt-in')):
                report=audit.audit_cycle(folder)
            self.assertFalse(report['closed_loop_verified'])
            self.assertFalse(report['checks']['initial_real_navigation_and_camera'])
            self.assertFalse(report['checks']['final_real_navigation_and_camera'])
            self.assertFalse(report['checks']['executed_actions_reference_proposed_tasks'])
            self.assertFalse(report['private_truth_evaluation']['loaded_for_evaluation_only'])

    def test_stage_does_not_accept_camera_frames_without_nav2_mission(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);archive=folder/'inspection';camera=archive/'camera_round';camera.mkdir(parents=True)
            frozen=plan();plan_bytes=json.dumps(frozen).encode()
            (folder/'calibration.json').write_text('{}')
            (camera/'plan.json').write_bytes(plan_bytes);(camera/'calibration.json').write_text('{}')
            metadata={'finished_at':'2026-10-30T01:00:00+08:00','observations':[record(name) for name in ('A','B')]}
            with patch.object(audit,'audit_record',side_effect=lambda item,*args:audited(item)):
                result=audit.audit_stage('inspection',metadata,folder,frozen,{},audit.sha(plan_bytes))
            self.assertFalse(result['passed'])
            self.assertFalse(result['checks']['saved_mission_identity'])

    def test_saved_scene_flags_cannot_hide_wrong_actual_geometry_or_mock_backend(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);attempt=folder/'private_scene'/'placement'/'test';attempt.mkdir(parents=True)
            operations=[]
            for cabinet in ('A','B'):
                name='patrol_cabinet_grid_v1_'+cabinet
                xml='<sdf><model name="'+name+'"><pose>0 0 0 0 0 0</pose><link name="board"><visual name="cargo"><geometry><box><size>1 1 1</size></box></geometry></visual></link></model></sdf>'
                (attempt/(cabinet+'.sdf')).write_text(xml+'\n')
                desired=audit.expected_model(xml)
                common={'name':name,'acknowledged':True,'confirmed':True,'confirmation_source':'Gazebo_scene_info'}
                operations.append({**common,'operation':'remove_owned_model','readbacks':[
                    {'transport_result':True,'matches_requested_state':True,'model_count':0,'observed_model':None}]})
                operations.append({**common,'operation':'create_owned_model','expected_model':desired,
                    'sdf_sha256':audit.sha(xml.encode()),'readbacks':[
                    {'transport_result':True,'matches_requested_state':True,'model_count':1,'observed_model':deepcopy(desired)}]})
            item={'completed':True,'transport_backend':'persistent_gz_transport13_with_scene_readback','operations':operations}
            path=attempt/'scene_attempt.json';path.write_text(json.dumps(item))
            self.assertTrue(audit.audit_scene_execution(folder)['all_mutations_world_confirmed'])
            item['operations'][1]['readbacks'][-1]['observed_model']['position']=[9,9,9]
            path.write_text(json.dumps(item))
            report=audit.audit_scene_execution(folder)
            self.assertFalse(report['all_mutations_world_confirmed'])
            self.assertFalse(report['attempts'][0]['operations'][1]['checks']['actual_scene_geometry_and_material_match'])
            item['operations'][1]['readbacks'][-1]['observed_model']['position']=[0,0,0]
            item['transport_backend']='injected_rpc_no_actual_world_readback'
            path.write_text(json.dumps(item))
            self.assertFalse(audit.audit_scene_execution(folder)['all_mutations_world_confirmed'])

    def test_forged_closed_order_with_old_sensor_stamp_is_rejected(self):
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);frozen=plan();plan_bytes=json.dumps(frozen).encode();calibration_bytes=b'{}'
            (folder/'plan.json').write_bytes(plan_bytes);(folder/'calibration.json').write_bytes(calibration_bytes)
            digest=audit.sha(plan_bytes);domain_plan={**frozen,'_plan_sha256':digest}
            initial=[record('A',values={'r1c1':'empty'}),record('B')]
            final=[record('A',round_id='recheck',stamp=1),record('B',round_id='recheck',stamp=2)]
            for item in initial+final:item['plan_sha256']=digest
            orders=audit.propose_work_orders(initial,domain_plan,'synthetic-negative')
            tasks=audit.build_repair_tasks(orders,initial,domain_plan)
            for order in orders:
                order.update(status='closed',closure_evidence={key:final[0].get(key) for key in
                    ('round_id','raw_image','sensor_stamp','plan_sha256','source','timestamp')})
            cycle={'cycle_id':'synthetic-negative','status':'completed','plan':frozen,
                'plan_sha256':digest,'calibration_sha256':audit.sha(calibration_bytes),
                'repair_tasks':tasks,'work_orders':orders,'repair_actions':[
                    {'task_id':task['task_id'],'success':True,'work_order_ids':task['work_order_ids']} for task in tasks]}
            (folder/'cycle.json').write_text(json.dumps(cycle))
            def stage(name,*args):
                items=initial if name=='inspection' else final
                return {'name':name,'passed':True,'checks':{},'navigation':[],
                    'observations':[audited(item,'before' if name=='inspection' else 'after') for item in items]}
            with patch.object(audit,'audit_stage',side_effect=stage),patch.object(audit,'audit_scene_execution',return_value={'all_mutations_world_confirmed':True}):
                report=audit.audit_cycle(folder)
            self.assertFalse(report['closed_loop_verified'])
            self.assertFalse(report['checks']['closed_orders_have_fresh_visual_proof'])
            self.assertFalse(report['checks']['initial_and_final_are_distinct_fresh_real_camera_rounds'])

    def test_explicit_manual_clear_requires_real_unknown_source_and_operator_note(self):
        initial=[record('A',values={'r1c1':'unknown'}),record('B')]
        orders=audit.propose_work_orders(initial,plan(),'synthetic-manual')
        source=orders[0]['source_evidence']
        task={'task_id':'manual-'+orders[0]['id'],'type':'clear_occlusion','source':{'cabinet_id':'A','cell':'r1c1'},
            'work_order_ids':[orders[0]['id']],'approved':True,'manual_approved':True,
            'note':'操作员确认仅移开该格遮挡，随后重新拍摄','plan_sha256':'plan',
            'preconditions':[{'cabinet_id':'A','cell':'r1c1','observed':'unknown','expected':'red','source_evidence':source}]}
        by_ref={audit.ref(item):audited(item) for item in initial}
        self.assertTrue(audit.audit_manual_clear_task(task,orders,by_ref,'plan')['passed'])
        for key,value in (('approved',False),('note',' '),('plan_sha256','other'),('color','red')):
            candidate=deepcopy(task);candidate[key]=value
            self.assertFalse(audit.audit_manual_clear_task(candidate,orders,by_ref,'plan')['passed'])
        candidate=deepcopy(task);candidate['preconditions'][0]['source_evidence']=initial[1]
        self.assertFalse(audit.audit_manual_clear_task(candidate,orders,by_ref,'plan')['passed'])

    def test_initial_manual_review_then_operator_clear_then_new_recheck_is_accepted(self):
        """Orchestration contract only: stages are mocks, no live claim."""
        with tempfile.TemporaryDirectory() as base:
            folder=Path(base);frozen=plan();plan_bytes=json.dumps(frozen).encode();calibration_bytes=b'{}'
            (folder/'plan.json').write_bytes(plan_bytes);(folder/'calibration.json').write_bytes(calibration_bytes)
            digest=audit.sha(plan_bytes);domain_plan={**frozen,'_plan_sha256':digest}
            initial=[record('A',values={'r1c1':'unknown'}),record('B')]
            intermediate=[record('A',round_id='before_manual',stamp=2,values={'r1c1':'unknown'}),record('B',round_id='before_manual',stamp=2)]
            final=[record('A',round_id='after_manual',stamp=3),record('B',round_id='after_manual',stamp=3)]
            for item in initial+intermediate+final:item['plan_sha256']=digest
            orders=audit.propose_work_orders(initial,domain_plan,'synthetic-manual')
            tasks=audit.build_repair_tasks(orders,initial,domain_plan)
            self.assertEqual([x['type'] for x in tasks],['manual_review'])
            clear={'task_id':'manual-'+orders[0]['id'],'type':'clear_occlusion',
                'source':{'cabinet_id':'A','cell':'r1c1'},'work_order_ids':[orders[0]['id']],
                'approved':True,'manual_approved':True,'note':'明确移开遮挡后重新拍摄','plan_sha256':digest,
                'preconditions':[{'cabinet_id':'A','cell':'r1c1','observed':'unknown','expected':'red',
                                  'source_evidence':orders[0]['source_evidence']}]}
            action={key:deepcopy(clear[key]) for key in ('task_id','type','source','work_order_ids')}
            action['success']=True
            orders=audit.reconcile_work_orders(orders,final,domain_plan,[action])
            self.assertEqual(orders[0]['status'],'closed')
            cycle={'cycle_id':'synthetic-manual','status':'completed','plan':frozen,
                'plan_sha256':digest,'calibration_sha256':audit.sha(calibration_bytes),
                'repair_tasks':tasks+[clear],'work_orders':orders,'repair_actions':[action],
                'recheck_history':[{'round_id':'before_manual'}]}
            (folder/'cycle.json').write_text(json.dumps(cycle))
            def stage(name,*args):
                items=initial if name=='inspection' else (intermediate if name.startswith('recheck_history') else final)
                return {'name':name,'passed':True,'checks':{},'navigation':[],
                    'observations':[audited(item,'RGB-'+name) for item in items]}
            with patch.object(audit,'audit_stage',side_effect=stage),patch.object(audit,'audit_scene_execution',return_value={'all_mutations_world_confirmed':True}):
                report=audit.audit_cycle(folder)
            self.assertTrue(report['audit_passed'],report['not_passed'])
            self.assertTrue(report['closed_loop_verified'])
            self.assertEqual(len(report['manual_interventions']),1)
            self.assertTrue(report['manual_interventions'][0]['passed'])
            self.assertEqual(len(report['recheck_sequence_freshness']),2)
            intermediate[0]['sensor_stamp']=3
            with patch.object(audit,'audit_stage',side_effect=stage),patch.object(audit,'audit_scene_execution',return_value={'all_mutations_world_confirmed':True}):
                report=audit.audit_cycle(folder)
            self.assertFalse(report['checks']['every_recheck_uses_fresh_frames_after_previous_stage'])
            self.assertFalse(report['closed_loop_verified'])


if __name__=='__main__':unittest.main()
