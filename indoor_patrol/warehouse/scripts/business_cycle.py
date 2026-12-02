#!/usr/bin/env python3
"""Bounded business rounds, using the existing camera and single Patrol owner."""
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import shutil
import threading
import time
from uuid import uuid4
from zoneinfo import ZoneInfo

from cycle_domain import (propose_work_orders, build_repair_tasks, reconcile_work_orders,
                          propose_identity_work_orders, reconcile_identity_rechecks)
from slot_identity import ASSOCIATION, evaluate_identity, validate_ledger
from slot_occupancy import evaluate_inventory, PROFILE as OCCUPANCY_PROFILE
from cycle_scene import build_layout, apply_layout, apply_tasks

ROOT = Path(__file__).resolve().parent.parent
PATROL_BUSY = {'starting','navigating','observing','retrying','review_required','canceling'}
SCENARIOS = ('normal','wrong_cabinet','missing','occluded','mixed','seeded','manual')


def now():
    return datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds')


def sha(data):
    return hashlib.sha256(data).hexdigest()


class CycleCanceled(Exception):
    pass


class BusinessCycle:
    def __init__(self, robot, patrol, cabinet, root=ROOT):
        self.root = Path(root)
        self.robot, self.patrol, self.cabinet = robot, patrol, cabinet
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.thread = None
        self._busy = False
        self.token = object()
        self.current = None
        self.folder = None
        self.plan_bytes = None
        self.calibration_bytes = None
        self._layout = None
        saved = sorted((self.root/'logs/business_cycles').glob('*/cycle.json'),reverse=True)
        if saved:
            self.current = json.loads(saved[0].read_text())
            self.folder = saved[0].parent
            self.plan_bytes = (self.folder/'plan.json').read_bytes()
            self.calibration_bytes = (self.folder/'calibration.json').read_bytes()
            private = self.folder/'private_scene/current_layout.json'
            if private.exists():
                self._layout = json.loads(private.read_text())
            if self.current.get('status') in ('starting','running'):
                self.current.update(status='interrupted',phase='interrupted',next_blocked=True,
                    error='上次服务在循环中结束；未自动重发导航或模拟整改。')
                self._save()

    @property
    def busy(self):
        return self._busy

    @property
    def reserved(self):
        # Passive identity tickets reserve no robot or scene. They remain open
        # while an operator restores boxes and takes a new observation.
        return self._busy or bool(self.current and self.current.get('scope') != 'slot_identity'
                                  and self.current.get('status')=='awaiting_manual')

    def begin_slot_inspection(self):
        """Freeze the small independent ledger, using existing cycle storage."""
        with self.lock:
            if self.reserved:
                raise ValueError('现有业务任务尚未释放；不能建立身份巡检轮次')
            plan_bytes = (self.root/'config/sku_ledger.json').read_bytes()
            plan = validate_ledger(json.loads(plan_bytes))
            identity = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
            folder = self.root/'logs/business_cycles'/identity
            folder.mkdir(parents=True, exist_ok=False)
            calibration = json.dumps(ASSOCIATION, ensure_ascii=False, sort_keys=True).encode('utf-8')
            (folder/'plan.json').write_bytes(plan_bytes)
            (folder/'calibration.json').write_bytes(calibration)
            self.folder, self.plan_bytes, self.calibration_bytes = folder, plan_bytes, calibration
            self._layout = None
            self.current = {'schema_version':1, 'scope':'slot_identity', 'cycle_id':identity,
                'session_id':identity, 'sequence_no':1, 'sequence_total':1, 'created_at':now(),
                'status':'awaiting_camera', 'phase':'identity_inspection', 'scenario':'sku_identity', 'seed':None,
                'plan':plan, 'plan_sha256':sha(plan_bytes), 'calibration_sha256':sha(calibration),
                'work_orders':[], 'repair_tasks':[], 'repair_actions':[], 'inspection':{'observations':[]},
                'recheck':{'observations':[]}, 'events':[], 'error':None, 'next_blocked':False,
                'simulation_boundary':'No scene truth input; native robot RGB; no automatic repair; closure requires an explicit request and verified new native RGB.'}
            self.event('identity_inspection_started','已冻结演示 SKU 台账；仅登记观测，不发送导航或整改命令。')
            return identity

    def slot_inventory(self):
        with self.lock:
            current = self.current if self.current and self.current.get('scope')=='slot_identity' else None
            plan = current['plan'] if current else validate_ledger(json.loads((self.root/'config/sku_ledger.json').read_text()))
            records = (current['inspection']['observations']+current['recheck']['observations']) if current else []
            latest = max(records, key=lambda x:x['sensor_stamp']) if records else None
            rows = deepcopy(latest['identity']['results']) if latest else [
                {**deepcopy(slot), 'actual_material':None, 'actual_sku':None, 'status':'UNKNOWN',
                 'reason':'尚无本轮实际相机观测', 'work_order_ids':[]} for slot in plan['slots']]
            orders = deepcopy(current['work_orders']) if current else []
            for row in rows:
                row['work_order_ids'] = [x['id'] for x in orders if x['cell']==row['slot_id'] and x['status']!='closed']
            return {'version':'W2.21', 'inspection_id':current['cycle_id'] if current else None,
                'plan_id':plan['plan_id'], 'demo_ledger':True, 'results':rows, 'work_orders':orders,
                'last_observation':deepcopy(latest), 'empty_detection':OCCUPANCY_PROFILE,
                'automatic_closure':False, 'new_round_archives_previous_orders':True,
                'recheck_version':'W2.22', 'requested_visual_closure':True,
                'recheck_tasks':deepcopy(current.get('recheck',{}).get('tasks',[])) if current else []}

    def request_slot_recheck(self, order_id, boundary, operation_source=None, note=''):
        """An anonymous, explicit operator request is NOT a successful repair."""
        with self.lock:
            if self.reserved or not self.current or self.current.get('scope')!='slot_identity':
                raise ValueError('当前没有可申请复查的身份巡检轮次')
            if not isinstance(note,str) or len(note)>300:
                raise ValueError('整改说明需为不超过300字的文字')
            order = next((x for x in self.current['work_orders'] if x['id']==order_id), None)
            if not order or order.get('scope')!='slot_identity':raise ValueError('工单不属于当前身份巡检轮次')
            tasks = self.current['recheck'].setdefault('tasks',[])
            if order['status']=='closed':
                return {'already_closed':True,'duplicate':True,'inventory':self.slot_inventory()}
            if (not boundary.get('camera_session_id') or any(isinstance(boundary.get(k),bool)
                    or not isinstance(boundary.get(k),(int,float)) or not math.isfinite(boundary[k])
                    for k in ('sensor_floor','requested_steady_s'))):
                raise ValueError('缺少申请时的真实仿真时钟与采集会话边界')
            for task in tasks:
                if task['work_order_id']==order_id and task['status']=='awaiting_camera':
                    if task['camera_boundary']['camera_session_id']==boundary['camera_session_id']:
                        return {'duplicate':True,'request':deepcopy(task),'inventory':self.slot_inventory()}
                    # A new backend may not compare old process monotonic marks.
                    # Only a NEW explicit click supersedes an interrupted request.
                    task.update(status='interrupted',reason='采集会话已变化；操作者重新申请，不沿用旧边界')
            source = operation_source or {}
            task_id = 'RC-'+uuid4().hex[:16]
            task = {'id':task_id,'task_id':task_id,'type':'visual_recheck','inspection_id':self.current['cycle_id'],
                'work_order_id':order_id,'work_order_ids':[order_id],'location_code':order['location_code'],
                'expected_material':order['expected_material'],'expected_sku':order['expected_sku'],
                'plan_sha256':self.current['plan_sha256'],'requested_at':now(),
                'camera_boundary':deepcopy(boundary),'note':note.strip(),'status':'awaiting_camera',
                'operation_source':{'transport':source.get('transport','internal_call'),
                    'client_address':source.get('client_address'),'authenticated':False,'actor_identity':None}}
            tasks.append(task)
            order.update(status='awaiting_recheck',active_recheck_task_id=task_id)
            self.current.update(status='awaiting_manual',phase='identity_recheck')
            self.event('identity_recheck_requested','已记录整改申请；未证明整改完成，等待新相机证据。',
                work_order_id=order_id,request_id=task_id,operation_source=task['operation_source'])
            return {'duplicate':False,'request':deepcopy(task),'inventory':self.slot_inventory()}

    def pending_slot_rechecks(self):
        with self.lock:
            if not self.current or self.current.get('scope')!='slot_identity':return []
            return deepcopy([x for x in self.current['recheck'].get('tasks',[]) if x['status']=='awaiting_camera'])

    @staticmethod
    def _verify_native_slot_pixels(capture, source_folder):
        """Bind the saved PNG to the new native sensor message before closure."""
        import cv2
        import numpy as np
        from gz.msgs10.image_pb2 import Image
        message = Image();message.ParseFromString((source_folder/'image.pb').read_bytes())
        encoding = message.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_number[message.pixel_format_type].name
        stamp = message.header.stamp.sec+message.header.stamp.nsec/1e9
        if encoding!='RGB_INT8' or [message.width,message.height]!=capture['resolution'] or stamp!=capture['sensor_stamp']:
            raise ValueError('复查原生 RGB 的编码、尺寸或传感器时间戳与记录不一致')
        pixels = np.frombuffer(message.data,np.uint8).reshape(message.height,message.step)[:,:message.width*3].reshape(message.height,message.width,3)
        actual = cv2.cvtColor(pixels,cv2.COLOR_RGB2BGR)
        if not np.array_equal(actual,cv2.imread(str(source_folder/'raw.png'))):
            raise ValueError('复查 PNG 与原生新消息像素不一致；不能换用历史图片')

    def submit_slot_capture(self, capture, source_folder):
        """Only called by the existing camera adapter, never accepts client QR JSON."""
        with self.lock:
            if (self.reserved or not self.current or self.current.get('scope')!='slot_identity'
                    or capture.get('inspection_id') != self.current['cycle_id']):
                raise ValueError('相机证据不属于当前身份巡检轮次')
            source_folder = Path(source_folder).resolve()
            base = (self.root/'logs/slot_edits').resolve()
            if not source_folder.is_relative_to(base):
                raise ValueError('相机证据必须来自现有货位取图目录')
            saved = json.loads((source_folder/'camera.json').read_text())
            if any(saved.get(key) != capture.get(key) for key in
                   ('source','inspection_id','sensor_stamp','decoded','png_sha256','raw_message_sha256',
                    'purpose','recheck_request_ids','camera_session_id','acquisition_started_steady_s','received_steady_s')):
                raise ValueError('内存观测与保存的相机记录不一致')
            if (capture.get('source')!='native_Gazebo_robot_RGB' or not capture.get('at_inspection_a')
                    or capture.get('resolution') != [960,540]
                    or capture.get('raw_image') != '/slot-evidence/'+source_folder.name+'/raw.png'
                    or sha((source_folder/'raw.png').read_bytes()) != capture.get('png_sha256')
                    or sha((source_folder/'image.pb').read_bytes()) != capture.get('raw_message_sha256')):
                raise ValueError('需 A 点真实新图、原生消息与匹配的 SHA256')
            purpose = capture.get('purpose','inspection')
            if purpose not in ('inspection','recheck'):raise ValueError('未知观测用途')
            all_records = self.current['inspection']['observations']+self.current['recheck']['observations']
            observation_id = source_folder.name
            previous = next((x for x in all_records if x['observation_id']==observation_id), None)
            if previous:
                if (previous.get('purpose','inspection')!=purpose
                        or previous.get('recheck_request_ids',[])!=capture.get('recheck_request_ids',[])):
                    raise ValueError('已有观测不能改作新申请的复查证据')
                return {'duplicate':True, 'observation':deepcopy(previous), 'inventory':self.slot_inventory()}
            if all_records and capture['sensor_stamp'] <= max(x['sensor_stamp'] for x in all_records):
                raise ValueError('相机时间戳未前进；未用旧图代替新观测')
            if purpose=='recheck':self._verify_native_slot_pixels(capture,source_folder)
            import cv2
            result = evaluate_inventory(cv2.imread(str(source_folder/'raw.png')),
                                        capture['decoded'],self.current['plan'],capture['resolution'])
            if any(row['status']=='MISSING' for row in result['results']):
                self._verify_native_slot_pixels(capture,source_folder)
            phase = 'recheck' if purpose=='recheck' else 'inspection'
            target = self.folder/phase/'camera_rounds'/observation_id
            record = {key:deepcopy(capture[key]) for key in
                ('source','topic','sensor_stamp','resolution','decoded','png_sha256','raw_message_sha256','robot_pose')}
            record.update(inspection_id=self.current['cycle_id'], round_id=observation_id,
                observation_id=observation_id, timestamp=capture['timestamp'],
                raw_image='/cycle-evidence/'+self.current['cycle_id']+'/'+phase+'/camera_rounds/'+observation_id+'/raw.png',
                plan_sha256=self.current['plan_sha256'], identity=result, purpose=purpose)
            orders = deepcopy(self.current['work_orders'])
            proposed = propose_identity_work_orders(record, self.current['cycle_id'], orders)
            existing = {x['id']:x for x in orders}
            for order in proposed:
                if order['id'] not in existing:
                    order['observation_ids'] = [observation_id]
                    orders.append(order)
                else:
                    existing[order['id']].setdefault('observation_ids', []).append(observation_id)
            tasks = deepcopy(self.current['recheck'].get('tasks',[]))
            decisions = []
            if purpose=='recheck':
                record.update({k:deepcopy(capture.get(k)) for k in ('recheck_request_ids','camera_session_id',
                              'acquisition_started_steady_s','received_steady_s')})
                record['evaluated_at'] = now()
                orders,tasks,decisions = reconcile_identity_rechecks(orders,tasks,record)
                record['recheck_decisions'] = decisions
            for row in result['results']:
                row['work_order_ids'] = [x['id'] for x in orders if x['cell']==row['slot_id'] and x['status']!='closed']
            target.mkdir(parents=True, exist_ok=False)
            for name in ('raw.png','image.pb','camera.json'):
                shutil.copy2(source_folder/name, target/name)
            (target/'observation.json').write_text(json.dumps(record, ensure_ascii=False, indent=2)+'\n')
            self.current[phase]['observations'].append(record)
            self.current['work_orders'] = orders
            if purpose=='recheck':self.current['recheck']['tasks'] = tasks
            self.current.update(status=('awaiting_manual' if any(x['status']!='closed' for x in orders)
                                       else 'completed' if orders else 'observed'),phase='identity_'+phase)
            self.event('identity_recheck_evaluated' if purpose=='recheck' else 'identity_observation_saved',
                '仅申请后有效新帧的逐工单核验可以销项。' if purpose=='recheck' else '普通观察不自动销项。',
                observation_id=observation_id, statuses={x['slot_id']:x['status'] for x in result['results']},
                closed_work_order_ids=[x['work_order_id'] for x in decisions if x['status']=='closed'], decisions=decisions)
            return {'duplicate':False, 'observation':deepcopy(record), 'inventory':self.slot_inventory()}

    def _save(self):
        if self.folder and self.current:
            temporary = self.folder/'cycle.tmp'
            temporary.write_text(json.dumps(self.current,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(self.folder/'cycle.json')

    def event(self, event, message='', **fields):
        with self.lock:
            entry = {'timestamp':now(),'event':event,'phase':self.current['phase'],'message':message,**fields}
            self.current['events'].append(entry)
            self.current['events'] = self.current['events'][-500:]
            with (self.folder/'events.jsonl').open('a') as output:
                output.write(json.dumps(entry,ensure_ascii=False)+'\n')
            self._save()

    def phase(self, phase, message):
        with self.lock:
            self.current['phase'] = phase
        self.event('phase_changed',message)

    def snapshot(self):
        with self.lock:
            result = {'cycle':deepcopy(self.current),'busy':self.busy,'reserved':self.reserved}
        result['robot'] = self.robot.snapshot()
        result['plan_template'] = json.loads((self.root/'config/cabinet_plan.json').read_text())
        return result

    def history(self):
        results = []
        for path in sorted((self.root/'logs/business_cycles').glob('*/cycle.json'),reverse=True)[:40]:
            cycle = json.loads(path.read_text())
            orders = cycle.get('work_orders',[])
            results.append({key:cycle.get(key) for key in ('cycle_id','status','created_at','scenario','seed')} |
                {'open_orders':sum(x['status']!='closed' for x in orders),
                 'closed_orders':sum(x['status']=='closed' for x in orders)})
        return results

    def _work_order_image(self, cycle_id, stage, raw):
        """Resolve recorded evidence to an existing archived image; never invent a link."""
        if not raw:
            return None
        relative = '/'.join(raw.split('/')[3:]) if raw.startswith('/cycle-evidence/') else f'{stage}/camera_round/{raw}'
        candidates = [relative]
        for source, target in (('inspection/','recheck/'),('recheck/','inspection/')):
            if relative.startswith(source):
                candidates.append(target + relative[len(source):])
        for candidate in candidates:
            if (self.root/'logs/business_cycles'/cycle_id/candidate).is_file():
                return f'/cycle-evidence/{cycle_id}/{candidate}'
        return None

    def open_work_orders(self):
        """Read-only global index of unclosed work orders across archived cycles."""
        results, scanned = [], 0
        for path in sorted((self.root/'logs/business_cycles').glob('*/cycle.json'),reverse=True)[:60]:
            try:
                cycle = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            scanned += 1
            cycle_id = cycle.get('cycle_id') or path.parent.name
            created = cycle.get('created_at')
            for order in cycle.get('work_orders',[]):
                if order.get('status') == 'closed':
                    continue
                source = order.get('source_evidence') or {}
                closure = order.get('closure_evidence') or {}
                source_image = self._work_order_image(cycle_id, 'inspection', source.get('raw_image'))
                recheck_image = self._work_order_image(cycle_id, 'recheck', closure.get('raw_image'))
                results.append({
                    'id': order.get('id') or order.get('work_order_id'),
                    'cycle_id': cycle_id, 'cycle_created_at': created,
                    'scenario': cycle.get('scenario'), 'sequence_no': cycle.get('sequence_no'),
                    'cabinet_id': order.get('cabinet_id'), 'cell': order.get('cell'),
                    'type': order.get('type'), 'status': order.get('status'),
                    'expected': order.get('expected'), 'observed': order.get('observed'),
                    'reason': order.get('reason'),
                    'source_image': source_image, 'source_timestamp': source.get('timestamp'),
                    'recheck_image': recheck_image, 'recheck_result': closure.get('result')})
        results.sort(key=lambda item: (item.get('cycle_created_at') or '', item.get('id') or ''), reverse=True)
        return {'open':results, 'count':len(results), 'scanned_cycles':scanned,
                'generated_at':now(), 'scope':'read_only_all_cycles'}

    def evidence_file(self, relative):
        base = (self.root/'logs/business_cycles').resolve()
        target = (base/relative).resolve()
        if (not target.is_relative_to(base) or not target.is_file()
                or target.suffix not in ('.json','.jsonl','.csv','.png','.webm','.log','.sdf')):
            raise ValueError('业务循环证据路径不可用')
        return target

    def archive_directory(self, identity):
        if not identity or any(c not in '0123456789abcdef_' for c in identity):
            raise ValueError('无效业务轮次编号')
        base = (self.root/'logs/business_cycles').resolve()
        directory = (base/identity).resolve()
        if not directory.is_relative_to(base) or not directory.is_dir():
            raise ValueError('业务轮次不存在')
        return directory

    def _idle(self):
        state = self.robot.snapshot()
        return (not self.robot.manual and not self.patrol.manual_lock and not state['active_actions']
            and self.robot.stopped() and all(state['ages'].get(k,999)<1.5 for k in ('camera','clock','scan','odom')))

    def guard(self):
        return not self.cancel.is_set() and self.reserved and self._idle()

    def _check_available(self):
        if self.reserved or self.cabinet.observing or self.patrol.current['state'] in PATROL_BUSY:
            raise ValueError('业务循环、巡检或观察尚未结束；待人工异常需先复查或明确停止')
        if not self._idle():
            raise ValueError('需要机器人停车、退出手动且传感器新鲜，未发送循环操作')
        if shutil.disk_usage(self.root).free < 1024*1024**2:
            raise ValueError('剩余存储不足 1GB，未开始业务循环')

    def _new_cycle(self, scenario, seed, sequence, total, session):
        self.plan_bytes = (self.root/'config/cabinet_plan.json').read_bytes()
        self.calibration_bytes = (self.root/'config/cabinet_calibration.json').read_bytes()
        plan = json.loads(self.plan_bytes)
        identity = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
        folder = self.root/'logs/business_cycles'/identity
        folder.mkdir(parents=True,exist_ok=False)
        (folder/'plan.json').write_bytes(self.plan_bytes)
        (folder/'calibration.json').write_bytes(self.calibration_bytes)
        with self.lock:
            self.folder = folder
            self._layout = None
            self.current = {'schema_version':1,'cycle_id':identity,'session_id':session,
                'sequence_no':sequence,'sequence_total':total,'created_at':now(),
                'status':'running','phase':'placement','scenario':scenario,'seed':seed,
                'plan':plan,'plan_sha256':sha(self.plan_bytes),'calibration_sha256':sha(self.calibration_bytes),
                'work_orders':[],'repair_tasks':[],'repair_actions':[],
                'inspection':{'observations':[]},'recheck':{'observations':[]},
                'events':[],'error':None,'next_blocked':False,
                'simulation_boundary':'Goods placement/sorting are software commands applied to real Gazebo visuals; all patrol evidence is robot RGB.'}
            self._save()
        self.event('cycle_started','已冻结独立计划与几何标定；场景真值不提供给识别。')
        return identity

    def start(self, scenario='mixed', seed=42, rounds=1, interval_seconds=0,overrides=None,occluded=None):
        if (scenario not in SCENARIOS or isinstance(seed,bool) or not isinstance(seed,int)
                or not 0<=seed<=2**31-1 or isinstance(rounds,bool) or not isinstance(rounds,int)
                or not 1<=rounds<=5 or seed+rounds-1>2**31-1 or isinstance(interval_seconds,bool)
                or not isinstance(interval_seconds,(int,float)) or not 0<=interval_seconds<=60):
            raise ValueError('情境、seed、轮次(1–5)或轮间等待(0–60秒)无效')
        with self.patrol.lock:
            self._check_available()
            plan = json.loads((self.root/'config/cabinet_plan.json').read_text())
            build_layout(plan,scenario,seed,overrides=overrides,occluded=occluded)
            self.cancel.clear()
            self._busy = True
            try:
                identity = self._new_cycle(scenario,seed,1,rounds,uuid4().hex)
                self.current['placement_request'] = {'overrides':deepcopy(overrides),'occluded':deepcopy(occluded)}
                self._save()
                self.patrol.owner(True,'business_cycle')
                self.thread = threading.Thread(target=self._run_session,
                    args=(scenario,seed,rounds,interval_seconds),daemon=True)
                self.thread.start()
                return identity
            except Exception:
                self._busy = False
                self.patrol.owner(False)
                raise

    def _domain_plan(self):
        return {**deepcopy(self.current['plan']),'_plan_sha256':self.current['plan_sha256']}

    def _store_layout(self, layout):
        self._layout = deepcopy(layout)
        path = self.folder/'private_scene/current_layout.json'
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(layout,ensure_ascii=False,indent=2)+'\n')

    def _assert_not_canceled(self):
        if self.cancel.is_set():
            raise CycleCanceled('业务循环已请求停止')

    def _mission(self, stage, return_home):
        self._assert_not_canceled()
        self.phase(stage,'使用原 Nav2 与实际 RGB 执行'+('首次巡检' if stage=='inspection' else '整改复查'))
        previous = self.current.get(stage)
        if previous and previous.get('finished_at'):
            self.current.setdefault(stage+'_history',[]).append(deepcopy(previous))
        self.current[stage] = {'observations':[]}
        places = ['inspection_a','inspection_b']+(['inspection_return'] if return_home else [])
        identity = self.patrol.start(places,inspection_mode='cabinet_cycle',cycle_token=self.token)
        with self.lock:
            self.current[stage]['mission_id'] = identity
            self.current[stage]['round_id'] = self.cabinet.round['round_id']
            self._save()
        deadline = time.monotonic()+420
        previous = None
        while self.patrol.thread and self.patrol.thread.is_alive():
            if self.cancel.is_set():
                self.patrol.stop()
            if time.monotonic()>deadline:
                self.cancel.set(); self.patrol.stop()
                raise RuntimeError('本阶段导航超过420秒，已请求取消')
            state = self.patrol.current
            progress = (state['state'],state.get('destination'))
            if progress != previous:
                previous = progress
                self.event('patrol_progress','导航/观察状态更新',state=progress[0],destination=progress[1])
            time.sleep(.2)
        self._assert_not_canceled()
        result = deepcopy(self.patrol.current)
        if result['mission_id']!=identity or result['state'] not in ('completed','completed_with_anomalies'):
            raise RuntimeError('巡检阶段未完成：'+str(result.get('error',result['state'])))
        if not result.get('motion_confirmed_stopped') or not self._idle():
            raise RuntimeError('巡检结束后停车或传感器状态未确认')
        with self.lock:
            self.current[stage].update(mission_id=identity,round_id=self.cabinet.round['round_id'],
                observations=deepcopy(result['observations']),result_state=result['state'],finished_at=now())
            self._save()
        # Keep every recheck attempt, including an inconclusive pre-manual run.
        # The latest compatibility copy below is convenient; it is not history.
        archive = self.folder/'stage_runs'/stage/self.cabinet.round['round_id']
        archive.mkdir(parents=True,exist_ok=False)
        shutil.copytree(self.cabinet.folder,archive/'camera_round')
        (archive/'mission_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        for file in self.patrol.folder.glob('navigation_*.log'):
            shutil.copy2(file,archive/file.name)
        self.current[stage]['archive_path'] = str(archive.relative_to(self.folder))
        self._save()
        directory = self.folder/stage
        directory.mkdir(exist_ok=True)
        shutil.copytree(self.cabinet.folder,directory/'camera_round',dirs_exist_ok=True)
        (directory/'mission_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        for file in self.patrol.folder.glob('navigation_*.log'):
            shutil.copy2(file,directory/file.name)
        self.event('patrol_finished','真实导航与新图像已保存',stage=stage,mission_id=identity)
        return self.current[stage]['observations']

    def inspect(self, destination, index, parent):
        """Register observations and continue planned route; never mark faults normal."""
        for attempt in (1,2):
            self._assert_not_canceled()
            evidence = parent.capture(destination,index,attempt)
            with self.lock:
                stage = self.current['phase']
                self.current[stage]['observations'] = deepcopy(parent.current['observations'])
                self._save()
            needs_retake = (evidence['execution_choice']=='retry_observation'
                            or not evidence['vision'].get('complete'))
            if not needs_retake or attempt==2:
                break
            parent.emit('automatic_retake',destination=destination,attempt=attempt,
                model_suggestion=evidence['model'].get('proposed_choice'))
            if self.cancel.wait(.5):
                raise CycleCanceled('业务观察已取消')
        self._assert_not_canceled()
        verified = evidence['execution_choice']=='continue'
        parent.current['checkins'] += 1
        if not verified:
            parent.current['anomalies'] += 1
        parent.emit('checkin_saved',destination=destination,evidence=evidence,
            result='normal' if verified else 'cycle_event_recorded_not_resolved')
        self.event('camera_observation','已保存真实观察；异常仅登记，未销项',cabinet_id=evidence['cabinet_id'],
            execution_choice=evidence['execution_choice'],round_id=evidence['round_id'],raw_image=evidence['raw_image'])
        return 'normal' if verified else 'cycle_event_recorded_not_resolved'

    def _execute_one(self):
        self.phase('placement','按计划和固定seed生成本轮可见摆放')
        request = self.current.get('placement_request') or {}
        layout = build_layout(deepcopy(self.current['plan']),self.current['scenario'],self.current['seed'],
                              overrides=request.get('overrides'),occluded=request.get('occluded'))
        layout['plan_sha256'] = self.current['plan_sha256']
        result = apply_layout(layout,root=self.root,guard=self.guard,evidence_dir=self.folder/'private_scene/placement')
        self._assert_not_canceled()
        if not result.get('completed'):
            raise RuntimeError('Gazebo摆货没有确认完成')
        self._store_layout(result['layout'])
        self.event('placement_applied','Gazebo可见模型已更新；未将真值传给视觉。')
        observations = self._mission('inspection',False)
        orders = propose_work_orders(observations,self._domain_plan(),self.current['cycle_id'])
        tasks = build_repair_tasks(orders,observations,self._domain_plan())
        with self.lock:
            self.current['work_orders'],self.current['repair_tasks'] = orders,tasks
            self._save()
        self.event('orders_registered','仅根据相机观察与计划生成工单和整理任务',orders=len(orders),tasks=len(tasks))
        self.phase('sorting','软件模拟执行已核验任务，不直接销项')
        if tasks:
            result = apply_tasks(tasks,self._layout,root=self.root,guard=self.guard,
                                 evidence_dir=self.folder/'private_scene/repair')
            self._assert_not_canceled()
            if not result.get('completed'):
                raise RuntimeError('Gazebo模拟整理没有确认完成')
            self._store_layout(result['layout'])
            self.current['repair_actions'] = result['actions']
            self.event('repair_applied','软件执行结果已记录；仍需新的视觉复查')
        recheck = self._mission('recheck',True)
        self._reconcile(recheck)

    def _reconcile(self, recheck):
        orders = reconcile_work_orders(self.current['work_orders'],recheck,self._domain_plan(),self.current['repair_actions'])
        # Newly seen problems are registered, never silently called repaired.
        fresh = propose_work_orders(recheck,self._domain_plan(),self.current['cycle_id'])
        positions = {order['id']:index for index,order in enumerate(orders)}
        for found in fresh:
            position = positions.get(found['id'])
            if position is None:
                positions[found['id']] = len(orders)
                orders.append(found)
            elif orders[position].get('status') == 'closed':
                # Stable per-slot IDs can recur after an earlier successful
                # correction. Preserve that closure, but reopen from THIS new
                # anomalous camera frame rather than discarding the recurrence.
                previous = orders[position]
                history = deepcopy(previous.get('closure_history',[]))
                history.append({key:deepcopy(previous.get(key)) for key in
                    ('closed_at','closure_evidence','related_action_ids','source_evidence',
                     'expected','observed','recheck_reason')})
                reopened = deepcopy(found)
                reopened.update(closure_history=history,reopened=True,
                    reopened_at=now(),reopen_count=previous.get('reopen_count',0)+1,
                    reopen_reason='新相机复查再次发现同位置异常；保留旧销项历史并重新开单。')
                orders[position] = reopened
        pending = [x['id'] for x in orders if x['status']!='closed']
        with self.lock:
            self.current.update(work_orders=orders,next_blocked=bool(pending),
                status='awaiting_manual' if pending else 'completed',
                phase='awaiting_manual' if pending else 'completed',finished_at=now())
            self._save()
        self.event('recheck_evaluated','新相机证据符合规则才销项',pending=pending,
                   closed=sum(x['status']=='closed' for x in orders))

    def _run_session(self, scenario, seed, rounds, interval):
        try:
            session = self.current['session_id']
            request = deepcopy(self.current.get('placement_request'))
            for index in range(rounds):
                if index:
                    self._new_cycle(scenario,seed+index,index+1,rounds,session)
                    self.current['placement_request'] = deepcopy(request)
                self._execute_one()
                if self.current['status']=='awaiting_manual':
                    return
                if index+1<rounds:
                    self.phase('waiting_next','本轮证据已归档，按间隔等待下一轮')
                    if self.cancel.wait(interval):
                        raise CycleCanceled()
                    self.phase('completed','轮间等待结束，本轮记录完成，进入下一轮')
            self.current['phase']='completed'
            self._save()
        except Exception as exc:
            self._failed(exc)
        finally:
            self._busy = False
            self.patrol.owner(False)

    def _failed(self, exc):
        self.patrol.stop()
        if self.patrol.thread and self.patrol.thread.is_alive():
            self.patrol.thread.join(timeout=25)
        stopped = self.patrol.wait_stopped() and not self.robot.snapshot()['active_actions']
        with self.lock:
            self.current.update(status=('canceled' if stopped else 'stop_unconfirmed') if self.cancel.is_set() else 'failed',
                phase='canceled' if self.cancel.is_set() else 'failed',error=str(exc),
                finished_at=now(),motion_confirmed_stopped=stopped,next_blocked=True)
            self._save()
        self.event('cycle_ended','停止或失败；未把未复查工单销项。',error=str(exc))

    def stop(self):
        self.cancel.set()
        self.patrol.stop()
        if not self.busy and self.current and self.current.get('scope')!='slot_identity' and self.current.get('status')=='awaiting_manual':
            stopped = self.patrol.wait_stopped() and not self.robot.snapshot()['active_actions']
            with self.lock:
                terminal = 'canceled' if stopped else 'stop_unconfirmed'
                self.current.update(status=terminal,phase=terminal,finished_at=now(),
                                    next_blocked=False,motion_confirmed_stopped=stopped)
                self._save()
            self.patrol.owner(False)

    def cancel_for_takeover(self):
        self.stop()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=25)
        if self.thread and self.thread.is_alive():
            raise ValueError('循环仍在取消/等待场景回执，尚不能人工移动')

    def resume(self, action, note):
        if self.current and self.current.get('scope')=='slot_identity':
            raise ValueError('身份工单请使用“申请复查 / 获取新图”入口；不能调用旧颜色自动整改或导航复查')
        if action!='clear_occlusion_and_recheck' or not isinstance(note,str) or not 1<=len(note.strip())<=300:
            raise ValueError('需要明确的解除遮挡说明（1–300字）')
        with self.patrol.lock:
            if self.busy or not self.current or self.current['status']!='awaiting_manual' or not self._idle():
                raise ValueError('只允许停车后继续待人工轮次')
            if not any(x['status']!='closed' and x.get('type')=='unknown' and x.get('cell')
                       for x in self.current['work_orders']):
                raise ValueError('没有可明确解除遮挡的格子工单，保留人工核查')
            self.cancel.clear(); self._busy=True
            self.current['status']='running'
            self.thread=threading.Thread(target=self._resume_worker,args=(note.strip(),),daemon=True)
            self.thread.start()
            return self.current['cycle_id']

    def _resume_worker(self, note):
        try:
            orders=[x for x in self.current['work_orders'] if x['status']!='closed']
            tasks=[{'id':'manual-'+order['id'],'task_id':'manual-'+order['id'],'type':'clear_occlusion',
                    'source':{'cabinet_id':order['cabinet_id'],'cell':order['cell']},
                    'preconditions':[{'cabinet_id':order['cabinet_id'],'cell':order['cell'],
                                     'observed':'unknown','expected':order['expected'],
                                     'source_evidence':deepcopy(order['source_evidence'])}],
                    'batch_id':'manual-'+self.current['cycle_id'],
                    'plan_sha256':self.current['plan_sha256'],
                    'work_order_ids':[order['id']],'approved':True,'manual_approved':True,'note':note}
                   for order in orders if order.get('type')=='unknown' and order.get('cell')]
            if not tasks:
                raise ValueError('待处理工单不属于可模拟解除遮挡的类型；保留人工核查')
            self.phase('sorting','操作员明确授权模拟解除遮挡；随后重新取图复查')
            result=apply_tasks(tasks,self._layout,root=self.root,guard=self.guard,
                               evidence_dir=self.folder/'private_scene/manual')
            if not result.get('completed'):
                raise RuntimeError('解除遮挡未收到场景确认')
            self._store_layout(result['layout'])
            self.current['repair_tasks'].extend(tasks)
            self.current['repair_actions'].extend(result['actions'])
            self.event('manual_scene_action','模拟人工动作已记录，尚未销项',note=note)
            self._reconcile(self._mission('recheck',True))
        except Exception as exc:
            self._failed(exc)
        finally:
            self._busy=False
            self.patrol.owner(False)
