#!/usr/bin/env python3
"""Read saved cycle evidence without moving a robot or changing scene/ledger.

An RPC ACK alone is never counted as visual success. Actual saved RGB images
are hashed, decoded and replayed through the file-free visual reader; repaired
orders additionally need later matching visual states and a new image record.
Optional private truth is loaded ONLY by this separate test evaluator.
"""
import argparse
from copy import deepcopy
from datetime import datetime
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys
from zoneinfo import ZoneInfo

import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from cabinet_vision import CELL_IDS, inspect_cabinet
from cabinet_runtime import program_disposition
from cycle_domain import propose_work_orders, build_repair_tasks, reconcile_work_orders
from cycle_gz_rpc import differences, expected_model
from laya_client import comparison_facts

READER_SOURCE=ROOT/'scripts/cabinet_vision.py'
READER_OVERRIDE=False
READERS={}


def load_vision_reader(path):
    path=Path(path).resolve();identity=(str(path),sha(path.read_bytes()))
    if identity not in READERS:
        spec=importlib.util.spec_from_file_location('saved_camera_reader_'+identity[1],path)
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        READERS[identity]=module.inspect_cabinet
    return READERS[identity]


def use_saved_vision_reader(path):
    """Explicitly replay an older trusted local reader after a bug fix.

    Existing captures did not store a source hash. We record the chosen source
    hash here without pretending that it was cryptographically bound then.
    """
    global inspect_cabinet,READER_SOURCE,READER_OVERRIDE
    path=Path(path).resolve()
    inspect_cabinet=load_vision_reader(path)
    READER_SOURCE=path;READER_OVERRIDE=True


def reader_version():
    return {'fallback_source_file':str(READER_SOURCE),'fallback_sha256':sha(READER_SOURCE.read_bytes()),
        'explicit_historical_override':READER_OVERRIDE,
        'unbound_capture_limitation':'Older captures without a persisted source hash use current or explicitly chosen trusted historical code; this does not pretend that a later snapshot was saved at capture.'}


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def sha(data):
    return hashlib.sha256(data).hexdigest()


def contained(base, relative):
    base=Path(base).resolve()
    result=(base/relative).resolve()
    if not result.is_relative_to(base):
        raise ValueError('Evidence path escapes its saved run: '+str(relative))
    return result


def ref(record):
    return tuple(record.get(key) for key in ('round_id','raw_image','sensor_stamp','plan_sha256'))


def iso(value):
    try:return datetime.fromisoformat(value).timestamp()
    except (TypeError,ValueError):return float('-inf')


def audit_record(record, camera_dir, plan, calibration, plan_hash, calibration_hash=None):
    """Independent pixel replay; recorded classification is not trusted alone."""
    checks={}
    cabinet=record.get('cabinet_id')
    checks['actual_camera_provenance']=record.get('source') in ('real_robot_camera','actual_ros_robot_camera')
    stamp=record.get('sensor_stamp')
    checks['sensor_stamp_saved']=isinstance(stamp,(int,float)) and not isinstance(stamp,bool) and math.isfinite(stamp) and stamp>=0
    checks['same_frozen_plan']=record.get('plan_sha256')==plan_hash
    if calibration_hash is not None:
        checks['same_frozen_calibration']=record.get('calibration_sha256')==calibration_hash
    reader=inspect_cabinet;reader_path=READER_SOURCE
    implementation_hash=record.get('vision_implementation_sha256')
    if implementation_hash:
        snapshot=Path(camera_dir)/'vision_source.py'
        checks['capture_vision_source_snapshot_exists']=snapshot.is_file()
        checks['capture_vision_source_snapshot_hash']=snapshot.is_file() and sha(snapshot.read_bytes())==implementation_hash
        checks['historical_override_matches_bound_capture']=not READER_OVERRIDE or sha(READER_SOURCE.read_bytes())==implementation_hash
        if checks['capture_vision_source_snapshot_hash']:
            reader=load_vision_reader(snapshot);reader_path=snapshot
    reader_metadata={'source_file':str(reader_path),'sha256':sha(reader_path.read_bytes()),
        'capture_source_hash_was_persisted':bool(implementation_hash),
        'explicit_historical_override':READER_OVERRIDE and not bool(implementation_hash)}
    if cabinet not in plan.get('cabinets',{}):
        return {'passed':False,'checks':checks,'error':'Unknown cabinet','record':record}
    images={}
    for kind in ('raw_image','annotated_image'):
        file=contained(camera_dir,record.get(kind,''))
        if not file.is_file():
            checks[kind+'_file']=False
            continue
        data=file.read_bytes()
        image=cv2.imread(str(file))
        checks[kind+'_file']=image is not None and image.shape[:2]==(540,960)
        checks[kind+'_sha256']=sha(data)==record.get('image_sha256',{}).get(file.name)
        images[kind]={'sha256':sha(data),'path':str(file),'pixels':image}
    raw=images.get('raw_image',{}).get('pixels')
    replay=None
    if raw is not None:
        replay,_=reader(raw,cabinet,plan['cabinets'][cabinet]['cells'],calibration)
        saved=record.get('vision',{})
        checks['pixels_reproduce_saved_eight_cells']=all(
            replay['cells'][name]['observed']==saved.get('cells',{}).get(name,{}).get('observed') and
            replay['cells'][name]['expected']==saved.get('cells',{}).get(name,{}).get('expected')
            for name in CELL_IDS)
        checks['pixels_reproduce_completeness_and_status']=all(
            replay.get(key)==saved.get(key) for key in ('decoded_qr','complete','status','count_differences'))
        choice,_=program_disposition(replay)
        checks['program_action_matches_pixel_facts']=choice==record.get('execution_choice')
    else:
        checks['pixels_reproduce_saved_eight_cells']=False
        choice=None
    model=record.get('model') or {}
    if model.get('source')=='laya':
        probabilities=model.get('probabilities') or {}
        answer=(model.get('model_response') or {}).get('answers',{}).get('disposition',{})
        request=model.get('model_request') or {}
        checks['actual_model_response_saved']=bool(model.get('model_request')) and bool(model.get('model_response'))
        checks['original_three_choices_retained']=set(probabilities)=={'continue','retry_observation','hold_review'}
        checks['model_input_comes_from_observation']=request.get('state',{}).get('货柜')==cabinet
        checks['model_input_matches_replayed_visual_state']=replay is not None and request.get('state')==comparison_facts(replay.get('model_observation') or {})
        checks['model_request_has_only_three_candidates']=set(request.get('questions',{}).get('disposition',{}).get('criteria',{}))=={'continue','retry_observation','hold_review'}
        checks['raw_model_choice_preserved']=answer.get('choice')==model.get('proposed_choice')
        checks['raw_model_scores_preserved']=answer.get('probabilities')==probabilities
    else:
        checks['model_failure_not_fabricated']=bool(model.get('error')) and model.get('model_response') is None and model.get('proposed_choice') is None
    checks['model_has_no_motion_authority']=record.get('model_motion_authority') is False
    return {'passed':all(checks.values()),'checks':checks,'record':record,'replayed':replay,
        'images':{kind:{k:v for k,v in info.items() if k!='pixels'} for kind,info in images.items()},
        'program_choice':choice,'model_source':model.get('source'),'model_choice':model.get('proposed_choice'),
        'vision_reader':reader_metadata,
        'model_agrees_with_program':model.get('proposed_choice')==choice if model.get('source')=='laya' else None}


def audit_stage(name, metadata, folder, plan, calibration, plan_hash):
    archive=contained(folder,metadata.get('archive_path',name))
    camera=archive/'camera_round'
    checks={'stage_finished':bool(metadata.get('finished_at')),'archive_exists':archive.is_dir()}
    calibration_path=folder/'calibration.json'
    calibration_hash=sha(calibration_path.read_bytes()) if calibration_path.is_file() else None
    for file,digest in [('plan.json',plan_hash),('calibration.json',calibration_hash)]:
        path=camera/file
        checks['camera_'+file.removesuffix('.json')+'_matches_cycle']=path.is_file() and sha(path.read_bytes())==digest
    observations=[]
    for record in metadata.get('observations',[]):
        try:observations.append(audit_record(record,camera,plan,calibration,plan_hash,calibration_hash))
        except Exception as exc:observations.append({'passed':False,'record':record,'error':type(exc).__name__+': '+str(exc)})
    checks['actual_camera_records_present']=len(observations)>=2
    checks['all_camera_records_replay']=bool(observations) and all(x['passed'] for x in observations)
    checks['both_cabinets_observed']={x.get('record',{}).get('cabinet_id') for x in observations}=={'A','B'}
    navigation=[]
    mission_path=archive/'mission_result.json'
    if mission_path.is_file():
        mission=load(mission_path)
        checks['saved_mission_identity']=mission.get('mission_id')==metadata.get('mission_id')
        checks['real_patrol_terminal_success']=mission.get('state') in ('completed','completed_with_anomalies') and mission.get('motion_confirmed_stopped') is True
        for step in mission.get('steps',[]):
            child=step.get('navigation') or {}
            parts=child.get('steps') or []
            data=parts[0].get('navigation',{}) if parts else {}
            navigation.append({'destination':step.get('destination'),'status':data.get('status'),
                'error_code':data.get('error_code'),'success':data.get('success'),
                'stopped_observed':data.get('stopped_observed'),'odom_distance_m':data.get('odom_distance_m'),
                'elapsed_wall_s':data.get('elapsed_wall_s')})
        checks['nav2_results_success']=len(navigation)>0 and all(
            x['status']==4 and x['error_code']==0 and x['success'] is True and x['stopped_observed'] is True for x in navigation)
        nav_logs=sorted(archive.glob('navigation_*.log'))
        checks['navigation_logs_preserved']=len(nav_logs)>=len(navigation)>0 and all(path.stat().st_size>0 for path in nav_logs)
        checks['mission_observations_match_stage']=[ref(x) for x in mission.get('observations',[])]==[
            ref(x.get('record',{})) for x in observations]
    else:
        checks['saved_mission_identity']=False
        checks['real_patrol_terminal_success']=False
    return {'name':name,'round_id':metadata.get('round_id'),'archive':str(archive),
            'passed':all(checks.values()),'checks':checks,'observations':observations,'navigation':navigation}


def compare_stages(initial, final):
    """Compare independently replayed real pixels, never the scene answers.

    Unchanged normal shelves may produce identical RGB bytes. A new strictly
    later sensor record is still required. A claimed changed slot must also
    have different saved raw image bytes, not only edited classification JSON.
    """
    def latest(stage):
        result={}
        for item in stage['observations']:
            record=item.get('record',{})
            cabinet=record.get('cabinet_id')
            stamp=record.get('sensor_stamp')
            if (cabinet in ('A','B') and isinstance(stamp,(int,float)) and not isinstance(stamp,bool)
                    and math.isfinite(stamp) and (cabinet not in result or stamp>result[cabinet]['record']['sensor_stamp'])):
                result[cabinet]=item
        return result
    before,after=latest(initial),latest(final)
    reports=[]
    for cabinet in ('A','B'):
        first,last=before.get(cabinet),after.get(cabinet)
        if first is None or last is None:
            reports.append({'cabinet_id':cabinet,'verified':False,'error':'Missing initial or final actual camera record'})
            continue
        a,b=first['record'],last['record']
        first_hash=first.get('images',{}).get('raw_image',{}).get('sha256')
        last_hash=last.get('images',{}).get('raw_image',{}).get('sha256')
        differences=[]
        for cell in CELL_IDS:
            initial_cell=(first.get('replayed') or {}).get('cells',{}).get(cell,{})
            final_cell=(last.get('replayed') or {}).get('cells',{}).get(cell,{})
            if initial_cell.get('observed')!=final_cell.get('observed'):
                differences.append({'cell':cell,'before_observed':initial_cell.get('observed'),
                    'after_observed':final_cell.get('observed')})
        checks={'both_records_pixel_verified':first.get('passed') is True and last.get('passed') is True,
            'strictly_later_sensor_stamp':b['sensor_stamp']>a['sensor_stamp'],
            'different_round':a.get('round_id')!=b.get('round_id'),
            'new_saved_frame_reference':(a.get('round_id'),a.get('raw_image'))!=(b.get('round_id'),b.get('raw_image')),
            'same_frozen_plan':a.get('plan_sha256')==b.get('plan_sha256'),
            'changed_classification_has_distinct_raw_RGB':not differences or bool(first_hash and last_hash and first_hash!=last_hash)}
        reports.append({'cabinet_id':cabinet,'verified':all(checks.values()),'checks':checks,
            'before_evidence':{key:a.get(key) for key in ('round_id','raw_image','sensor_stamp','plan_sha256')},
            'after_evidence':{key:b.get(key) for key in ('round_id','raw_image','sensor_stamp','plan_sha256')},
            'before_raw_sha256':first_hash,'after_raw_sha256':last_hash,
            'raw_RGB_changed':bool(first_hash and last_hash and first_hash!=last_hash),'changed_cells':differences})
    return reports


def _private_evaluation(folder, stage_results):
    """Test-only simulator comparison, never input to domain/work-order rules."""
    reports=[]
    for path in (folder/'private_scene').rglob('scene_attempt.json'):
        item=load(path)
        if item.get('completed') and item.get('layout'):
            reports.append(item)
    reports.sort(key=lambda x:iso(x.get('finished_at')))
    evaluated=[]
    for stage in stage_results:
        for observation in stage['observations']:
            record=observation.get('record',{})
            applicable=[item for item in reports if iso(item.get('finished_at'))<=iso(record.get('timestamp'))]
            if not applicable or not observation.get('replayed'):
                evaluated.append({'round_id':record.get('round_id'),'raw_image':record.get('raw_image'),'available':False})
                continue
            layout=applicable[-1]['layout']['cabinets'][record['cabinet_id']]
            expected=dict(layout['cells'])
            for cell in layout.get('occluded_cells',[]):expected[cell]='unknown'
            actual={name:data['observed'] for name,data in observation['replayed']['cells'].items()}
            evaluated.append({'round_id':record.get('round_id'),'raw_image':record.get('raw_image'),
                'available':True,'camera_cells_match_private_test_truth':actual==expected,
                'mismatched_test_cells':[{'cell':name,'private_visibility_expectation':expected[name],
                    'camera_observed':actual.get(name)} for name in CELL_IDS if actual.get(name)!=expected[name]],
                'private_truth_role':'test_evaluator_only'})
    return {'loaded_for_evaluation_only':True,'records':evaluated,
            'all_available_and_matching':bool(evaluated) and all(x.get('available') and x.get('camera_cells_match_private_test_truth') for x in evaluated)}


def audit_scene_execution(folder):
    """Test evaluator checks saved transport + Scene readback, not perception.

    Layout answers in these private reports never feed vision, work orders or
    closure. This checks actual world mutation evidence in addition to RGB.
    """
    reports=[]
    for path in sorted((folder/'private_scene').rglob('scene_attempt.json')):
        item=load(path);operations=[]
        for operation in item.get('operations',[]):
            reads=operation.get('readbacks') or []
            final=reads[-1] if reads else {}
            checks={'production_transport_backend':item.get('transport_backend')=='persistent_gz_transport13_with_scene_readback',
                'rpc_acknowledged':operation.get('acknowledged') is True,
                'world_confirmed':operation.get('confirmed') is True and operation.get('confirmation_source')=='Gazebo_scene_info',
                'actual_scene_request_succeeded':final.get('transport_result') is True,
                'readback_matches_requested_state':final.get('matches_requested_state') is True}
            if operation.get('operation')=='remove_owned_model':
                checks['owned_model_is_absent']=final.get('model_count')==0 and final.get('observed_model') is None
            elif operation.get('operation')=='create_owned_model':
                cabinet=operation.get('name','').rsplit('_',1)[-1]
                sdf=path.parent/(cabinet+'.sdf')
                # apply_layout saves xml+'\n' while sdf_sha256 hashes the exact
                # RPC xml string. Remove only that documented final newline.
                checks['saved_sdf_command_payload_hash']=sdf.is_file() and sha(sdf.read_bytes().removesuffix(b'\n'))==operation.get('sdf_sha256')
                desired=expected_model(sdf.read_text()) if sdf.is_file() else None
                checks['expected_geometry_is_saved_sdf']=desired is not None and not differences(desired,operation.get('expected_model'))
                checks['actual_scene_geometry_and_material_match']=desired is not None and final.get('model_count')==1 and not differences(desired,final.get('observed_model'))
            else:checks['recognized_owned_scene_operation']=False
            checks['only_project_owned_cabinets']=operation.get('name') in ('patrol_cabinet_grid_v1_A','patrol_cabinet_grid_v1_B')
            operations.append({'operation':operation.get('operation'),'name':operation.get('name'),
                'passed':all(checks.values()),'checks':checks})
        passed=item.get('completed') is True and len(operations)==4 and all(x['passed'] for x in operations)
        reports.append({'evidence_path':str(path),'passed':passed,
            'source':'test_evaluator_only_not_robot_perception','transport_backend':item.get('transport_backend'),
            'finished_at':item.get('finished_at'),'operations':operations})
    return {'private_execution_metadata_read_by_test_evaluator_only':True,'attempts':reports,
        'all_mutations_world_confirmed':bool(reports) and all(x['passed'] for x in reports)}


def audit_manual_clear_task(task, work_orders, by_ref, plan_hash):
    """Allow an explicit operator note to clear only an observed unknown slot.

    This action is supplemental to the original manual_review task, not an
    invented automatic model result. It still needs later camera closure.
    """
    source=task.get('source') or {}
    cabinet,cell=source.get('cabinet_id'),source.get('cell')
    order_ids=task.get('work_order_ids') or []
    related=[order for order in work_orders if order.get('id') in order_ids]
    conditions=task.get('preconditions') or []
    note=task.get('note')
    checks={'only_clear_occlusion_action':task.get('type')=='clear_occlusion',
        'operator_explicitly_approved':task.get('approved') is True and task.get('manual_approved') is True,
        'operator_note_saved':isinstance(note,str) and 1<=len(note.strip())<=300,
        'same_frozen_plan':task.get('plan_sha256')==plan_hash,
        'exactly_one_unknown_work_order':len(order_ids)==len(related)==1 and related[0].get('type')=='unknown'
            and related[0].get('cabinet_id')==cabinet and related[0].get('cell')==cell,
        'valid_source_slot':cabinet in ('A','B') and cell in CELL_IDS,
        'does_not_change_stock_color_or_destination':task.get('target') is None and task.get('color') is None,
        'one_matching_camera_precondition':len(conditions)==1}
    if len(conditions)==1:
        condition=conditions[0]
        evidence=condition.get('source_evidence') or {}
        observation=by_ref.get(ref(evidence))
        saved=(observation or {}).get('record',{})
        pixels=(observation or {}).get('replayed') or {}
        cell_result=pixels.get('cells',{}).get(cell,{})
        checks['one_matching_camera_precondition']=(condition.get('cabinet_id')==cabinet and condition.get('cell')==cell
            and condition.get('observed')=='unknown' and observation is not None and observation.get('passed') is True
            and saved.get('cabinet_id')==cabinet and saved.get('plan_sha256')==plan_hash
            and pixels.get('decoded_qr')=='CAB:'+cabinet and pixels.get('label_count',1)==1
            and pixels.get('status') not in ('identity_mismatch','ambiguous')
            and cell_result.get('observed')=='unknown' and condition.get('expected')==cell_result.get('expected'))
    return {'task_id':task.get('task_id',task.get('id')),'operator_note':note,'source':source,
        'passed':all(checks.values()),'checks':checks}


def audit_cycle(folder, *, evaluate_truth=False):
    folder=Path(folder).resolve()
    cycle=load(folder/'cycle.json')
    plan=load(folder/'plan.json');calibration=load(folder/'calibration.json')
    plan_hash=sha((folder/'plan.json').read_bytes())
    checks={'frozen_plan_hash':plan_hash==cycle.get('plan_sha256'),
        'frozen_plan_content':plan==cycle.get('plan'),
        'frozen_calibration_hash':sha((folder/'calibration.json').read_bytes())==cycle.get('calibration_sha256')}
    stages=[]
    for name in ('inspection','recheck'):
        for index,metadata in enumerate(cycle.get(name+'_history',[])):
            stages.append(audit_stage(name+'_history_'+str(index),metadata,folder,plan,calibration,plan_hash))
        stages.append(audit_stage(name,cycle.get(name) or {},folder,plan,calibration,plan_hash))
    current={name:next(x for x in stages if x['name']==name) for name in ('inspection','recheck')}
    checks['initial_real_navigation_and_camera']=current['inspection']['passed']
    checks['final_real_navigation_and_camera']=current['recheck']['passed']
    checks['earlier_rechecks_preserved']=all(x['passed'] for x in stages if '_history_' in x['name'])
    camera_before_after=compare_stages(current['inspection'],current['recheck'])
    checks['initial_and_final_are_distinct_fresh_real_camera_rounds']=all(x['verified'] for x in camera_before_after)
    recheck_sequence=[current['inspection']]+[stage for stage in stages if stage['name'].startswith('recheck_history_')]+[current['recheck']]
    historical_freshness=[{'from_stage':before['name'],'to_stage':after['name'],
        'comparisons':compare_stages(before,after)} for before,after in zip(recheck_sequence,recheck_sequence[1:])]
    checks['every_recheck_uses_fresh_frames_after_previous_stage']=all(
        comparison['verified'] for step in historical_freshness for comparison in step['comparisons'])
    all_records=[x for stage in stages for x in stage['observations']]
    by_ref={ref(item.get('record',{})):item for item in all_records}
    source_checks=[];closure_checks=[];visual_changes=[]
    domain_plan={**plan,'_plan_sha256':plan_hash}
    for order in cycle.get('work_orders',[]):
        evidence=order.get('source_evidence')
        initial=by_ref.get(ref(evidence or {}))
        source_ok=(initial is not None and initial['passed']) or (evidence is None and order.get('type')=='unobserved')
        if initial is not None and order.get('cell') in CELL_IDS and initial.get('replayed'):
            source_cell=initial['replayed']['cells'][order['cell']]
            source_ok=source_ok and source_cell['observed']==order.get('observed') and source_cell['expected']==order.get('expected')
        source_checks.append({'work_order_id':order.get('id'),'source_evidence_verified':source_ok})
        if order.get('status')=='closed':
            closure=by_ref.get(ref(order.get('closure_evidence') or {}))
            candidate=deepcopy(order);candidate['status']='open'
            valid=False
            if closure is not None and closure['passed']:
                try:
                    verified=reconcile_work_orders([candidate],[closure['record']],domain_plan,cycle.get('repair_actions',[]))[0]
                    valid=verified.get('status')=='closed'
                except Exception:pass
            closure_checks.append({'work_order_id':order.get('id'),'fresh_visual_closure_verified':valid})
            if initial is not None and closure is not None and order.get('cell') in CELL_IDS:
                cell=order['cell']
                before=initial.get('replayed',{}).get('cells',{}).get(cell,{}).get('observed')
                after=closure.get('replayed',{}).get('cells',{}).get(cell,{}).get('observed')
                hashes_differ=initial.get('images',{}).get('raw_image',{}).get('sha256') != closure.get('images',{}).get('raw_image',{}).get('sha256')
                visual_changes.append({'work_order_id':order.get('id'),'cabinet_id':order.get('cabinet_id'),'cell':cell,
                    'before_observed':before,'after_observed':after,'distinct_actual_RGB_files':hashes_differ,
                    'classified_visual_state_changed':before!=after,'verified':valid and hashes_differ and before!=after})
    checks['work_orders_come_from_actual_observations']=all(x['source_evidence_verified'] for x in source_checks)
    checks['closed_orders_have_fresh_visual_proof']=all(x['fresh_visual_closure_verified'] for x in closure_checks)
    checks['closed_cell_repairs_have_actual_visual_change']=all(x['verified'] for x in visual_changes)
    initial_records=[x['record'] for x in current['inspection']['observations']]
    actual_tasks=cycle.get('repair_tasks',[])
    task_provenance=False;expected_orders=[];manual_interventions=[]
    try:
        expected_orders=propose_work_orders(initial_records,domain_plan,cycle['cycle_id'])
        expected_tasks=build_repair_tasks(expected_orders,initial_records,domain_plan)
        expected_by_id={x['task_id']:x for x in expected_tasks}
        actual_by_id={x.get('task_id',x.get('id')):x for x in actual_tasks}
        task_provenance=all(identity in actual_by_id and all(actual_by_id[identity].get(key)==task.get(key)
            for key in ('type','source','target','color','work_order_ids','preconditions')) for identity,task in expected_by_id.items())
        for identity,task in actual_by_id.items():
            if identity not in expected_by_id:
                manual=audit_manual_clear_task(task,cycle.get('work_orders',[]),by_ref,plan_hash)
                manual_interventions.append(manual)
                task_provenance=task_provenance and manual['passed']
    except Exception:pass
    checks['repair_tasks_reproduced_from_camera_work_orders']=task_provenance
    order_ids={x.get('id') for x in cycle.get('work_orders',[])}
    checks['all_initial_observed_anomalies_registered']=all(x['id'] in order_ids for x in expected_orders)
    try:
        final_orders=propose_work_orders([x['record'] for x in current['recheck']['observations']],domain_plan,cycle['cycle_id'])
        pending_ids={x['id'] for x in cycle.get('work_orders',[]) if x.get('status')!='closed'}
        checks['all_final_observed_anomalies_still_open']=all(x['id'] in pending_ids for x in final_orders)
    except Exception:checks['all_final_observed_anomalies_still_open']=False
    tasks_by_id={x.get('task_id',x.get('id')):x for x in actual_tasks}
    checks['executed_actions_reference_proposed_tasks']=all(x.get('task_id') in tasks_by_id for x in cycle.get('repair_actions',[]))
    checks['executed_action_contents_match_approved_tasks']=all(
        action.get('task_id') in tasks_by_id and all(action.get(key)==tasks_by_id[action['task_id']].get(key)
            for key in ('type','source','target','color','work_order_ids')) for action in cycle.get('repair_actions',[]))
    pending=[x.get('id') for x in cycle.get('work_orders',[]) if x.get('status')!='closed']
    checks['business_status_matches_work_orders']=(cycle.get('status')=='completed' and not pending) or (
        cycle.get('status')=='awaiting_manual' and bool(pending) and cycle.get('next_blocked') is True) or cycle.get('status')=='canceled'
    checks['ack_alone_not_used_as_visual_success']=checks['closed_orders_have_fresh_visual_proof'] and checks['closed_cell_repairs_have_actual_visual_change']
    scene_execution=audit_scene_execution(folder)
    checks['scene_mutations_have_real_gazebo_readback']=scene_execution['all_mutations_world_confirmed']
    private={'loaded_for_evaluation_only':False}
    if evaluate_truth:
        private=_private_evaluation(folder,stages)
        checks['optional_camera_comparison_to_private_test_truth']=private['all_available_and_matching']
    models=[item for item in all_records if item.get('model_source')=='laya']
    failures=[item for item in all_records if item.get('model_source')!='laya']
    report={'scope':'read_only_saved_real_cycle_evidence_audit','cycle_id':cycle.get('cycle_id'),
        'cycle_status':cycle.get('status'),'scenario':cycle.get('scenario'),'seed':cycle.get('seed'),
        'audit_passed':all(checks.values()),'closed_loop_verified':all(checks.values()) and cycle.get('status')=='completed',
        'evidence_integrity_passed':all(value for name,value in checks.items() if name!='optional_camera_comparison_to_private_test_truth'),
        'camera_truth_accuracy_passed':private.get('all_available_and_matching') if evaluate_truth else None,
        'checks':checks,'not_passed':[name for name,ok in checks.items() if not ok],
        'simulation_boundary':{'placement':'software-generated layout applied to Gazebo visual entities',
            'sorting':'software commands apply only source-linked approved tasks; no manipulator or sorting robot',
            'inspection_and_recheck':'actual Nav2 navigation plus saved real robot RGB, independently replayed here'},
        'stages':[{key:value for key,value in stage.items() if key!='observations'} | {
            'observations':[{key:value for key,value in item.items() if key not in ('record','replayed')}
                | {'round_id':item.get('record',{}).get('round_id'),'cabinet_id':item.get('record',{}).get('cabinet_id'),
                   'raw_image':item.get('record',{}).get('raw_image'),'sensor_stamp':item.get('record',{}).get('sensor_stamp')}
                for item in stage['observations']]} for stage in stages],
        'order_sources':source_checks,'closures':closure_checks,'actual_visual_changes':visual_changes,
        'camera_before_after':camera_before_after,
        'recheck_sequence_freshness':historical_freshness,'manual_interventions':manual_interventions,
        'pending_order_ids':pending,'repair_tasks_count':len(actual_tasks),'repair_actions_count':len(cycle.get('repair_actions',[])),
        'terminal_stop_confirmation':{'cycle_level_explicit_confirmation':cycle.get('motion_confirmed_stopped'),
            'last_saved_nav_mission_confirmed_stopped':current['recheck']['checks'].get('real_patrol_terminal_success'),
            'limitation':'A missing cycle-level stop flag is unknown; an earlier stopped mission does not certify a later operator stop.'},
        'model_assessment':{'actual_calls':len(models),'failed_or_unavailable':len(failures),
            'raw_choices':[x.get('model_choice') for x in models],
            'all_raw_choices_continue':bool(models) and all(x.get('model_choice')=='continue' for x in models),
            'disagrees_with_program':sum(x.get('model_agrees_with_program') is False for x in models),
            'note':'Raw model advice and program disposition are assessed separately; always-continue is a limitation when anomalies need hold/retry.'},
        'scene_execution_audit':scene_execution,'private_truth_evaluation':private,'source_directory':str(folder),
        'pixel_reader_version':reader_version()}
    return report


def audit_legacy_round(folder):
    folder=Path(folder).resolve();saved=load(folder/'ledger.json')
    plan=load(folder/'plan.json');calibration=load(folder/'calibration.json')
    plan_hash=sha((folder/'plan.json').read_bytes())
    calibration_hash=sha((folder/'calibration.json').read_bytes())
    records=[audit_record(item,folder,plan,calibration,plan_hash,calibration_hash) for item in saved.get('observations',[])]
    return {'scope':'legacy_real_camera_round_integrity_only_NOT_business_cycle_acceptance',
        'round_id':saved.get('round',{}).get('round_id'),'camera_integrity_passed':bool(records) and all(x['passed'] for x in records),
        'closed_loop_verified':False,'records':[{key:value for key,value in item.items() if key not in ('record','replayed')} for item in records],
        'pixel_reader_version':reader_version()}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cycle_id',nargs='?',help='saved cycle ID; latest when omitted')
    parser.add_argument('--root',type=Path,default=ROOT)
    parser.add_argument('--with-truth',action='store_true',help='test-only private scene comparison')
    parser.add_argument('--legacy-round',help='only audit an existing camera round; never claim cycle completion')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--vision-source',type=Path,help='explicit trusted historical reader snapshot; recorded in audit output')
    args=parser.parse_args()
    if args.vision_source:use_saved_vision_reader(args.vision_source)
    if args.legacy_round:
        report=audit_legacy_round(contained(args.root/'logs/cabinet_rounds',args.legacy_round))
    else:
        base=args.root/'logs/business_cycles'
        if args.cycle_id:folder=contained(base,args.cycle_id)
        else:
            folders=sorted(base.glob('*/cycle.json'),reverse=True)
            if not folders:raise SystemExit('No saved business cycle; no live acceptance claim made')
            folder=folders[0].parent
        report=audit_cycle(folder,evaluate_truth=args.with_truth)
    report['audited_at']=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))
    raise SystemExit(0 if report.get('audit_passed',report.get('camera_integrity_passed',False)) else 2)


if __name__=='__main__':main()
