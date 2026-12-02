#!/usr/bin/env python3
"""Real-camera cabinet checks against a frozen plan; no scene-truth access."""
from datetime import datetime
import csv
import fcntl
import hashlib
import json
from pathlib import Path
import shutil
import threading
import time
from uuid import uuid4

import cv2
import cabinet_vision

from cabinet_vision import CELL_IDS, inspect_cabinet
from laya_client import build_request, request_decision

ROOT = Path(__file__).resolve().parent.parent
BUSY = {'starting', 'navigating', 'observing', 'retrying', 'review_required', 'canceling'}


def now():
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def program_disposition(vision):
    """Model advice never authorizes a known mismatch or an unknown cell."""
    reasons = []
    if vision.get('status') == 'identity_mismatch':
        return 'hold_review', ['相机货柜码与本次计划货柜不一致，不确认货格身份。']
    if vision.get('status') == 'ambiguous':
        return 'retry_observation', ['画面中存在多个可读标识，不盲选货柜。']
    cells = vision.get('cells', {})
    for name, cell in cells.items():
        observed, expected = cell.get('observed', 'unknown'), cell.get('expected')
        if observed != 'unknown' and expected is not None and observed != expected:
            if observed == 'empty':
                reasons.append(f'{name}：已匹配空背景，但台账要求 {expected}，登记缺货格。')
            elif expected == 'empty':
                reasons.append(f'{name}：台账为空，实际观察到 {observed}，登记额外占用。')
            else:
                reasons.append(f'{name}：实际 {observed}，台账 {expected}，登记颜色错放。')
    if reasons:
        return 'hold_review', reasons + ['明确异常独立于模型建议处理；继续巡检不等于异常修复。']
    unknown = [name for name in CELL_IDS if cells.get(name, {}).get('observed', 'unknown') == 'unknown']
    if unknown or not vision.get('complete') or vision.get('status') != 'normal':
        return 'retry_observation', ['未确认货格：'+(', '.join(unknown) or '货柜定位/图像质量未通过'),
                                     '未知不当作空格；数量差异在完整观察前不作确定结论。']
    return 'continue', ['货柜身份已匹配，8 个货格均可读且与本轮独立台账一致。',
                        '期望空格已通过空背景检查；程序核验通过，模型仍只作建议。']


class CabinetController:
    def __init__(self, robot, patrol, root=ROOT):
        self.root = Path(root)
        self.robot, self.patrol = robot, patrol
        self.lock = threading.RLock()
        self.observing = False
        self.cancel_event = threading.Event()
        self.round = None
        self.observations = []
        self.error = None
        self.folder = None
        self.calibration = None
        # Cache at server construction, alongside the imported implementation.
        # Later source edits must not rewrite which reader produced these frames.
        self.vision_source = Path(cabinet_vision.__file__).read_bytes()
        self.vision_implementation_sha256 = digest(self.vision_source)
        previous = sorted((self.root/'logs/cabinet_rounds').glob('*/ledger.json'), reverse=True)
        if previous:
            saved = json.loads(previous[0].read_text())
            self.round = saved.get('round')
            self.observations = saved.get('observations', [])
            self.error = saved.get('error')
            self.folder = previous[0].parent
            if (self.folder/'calibration.json').exists():
                self.calibration = json.loads((self.folder/'calibration.json').read_text())

    def begin_round(self, source='nav2_patrol', parent=None,plan_bytes_override=None,calibration_bytes_override=None):
        """Freeze only independent business plan + public geometry calibration."""
        plan_bytes = plan_bytes_override if plan_bytes_override is not None else (self.root/'config/cabinet_plan.json').read_bytes()
        calibration_bytes = calibration_bytes_override if calibration_bytes_override is not None else (self.root/'config/cabinet_calibration.json').read_bytes()
        plan, calibration = json.loads(plan_bytes), json.loads(calibration_bytes)
        if plan.get('schema_version') != 1 or set(plan.get('cabinets', {})) != {'A', 'B'}:
            raise ValueError('货柜台账必须含 A/B 两柜，schema_version=1')
        for identity, cabinet in plan['cabinets'].items():
            if (cabinet.get('destination') != 'inspection_'+identity.lower()
                    or cabinet.get('qr') != 'CAB:'+identity or set(cabinet.get('cells', {})) != set(CELL_IDS)):
                raise ValueError('货柜台账身份、地点或 8 格定义不完整')
            if any(value not in ('red', 'yellow', 'blue', 'green', 'empty') for value in cabinet['cells'].values()):
                raise ValueError('台账货格类别无效')
        identity = datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
        folder = self.root/'logs/cabinet_rounds'/identity
        folder.mkdir(parents=True, exist_ok=False)
        (folder/'plan.json').write_bytes(plan_bytes)
        (folder/'calibration.json').write_bytes(calibration_bytes)
        (folder/'vision_source.py').write_bytes(self.vision_source)
        with self.lock:
            self.folder, self.calibration = folder, calibration
            self.round = {'round_id':identity, 'created_at':now(), 'phase':'ready',
                'source':source, 'plan':plan, 'plan_sha256':digest(plan_bytes),
                'calibration_sha256':digest(calibration_bytes),
                'vision_implementation_sha256':self.vision_implementation_sha256,
                'mission_id':parent.current.get('mission_id') if parent else None}
            self.observations, self.error = [], None
            self._save()
            if parent:
                shutil.copy2(folder/'plan.json', parent.folder/'cabinet_plan.json')
                shutil.copy2(folder/'calibration.json', parent.folder/'cabinet_calibration.json')
        return identity

    def _save(self):
        if self.folder:
            path = self.folder/'ledger.tmp'
            path.write_text(json.dumps({'schema_version':1, 'round':self.round,
                'observations':self.observations, 'error':self.error}, ensure_ascii=False, indent=2)+'\n')
            path.replace(self.folder/'ledger.json')

    def snapshot(self):
        # Lock ordering matches Patrol.start: patrol first, controller second.
        with self.patrol.lock:
            with self.lock:
                busy = self.observing or (self.patrol.current.get('inspection_mode') in ('cabinet','cabinet_cycle')
                                          and self.patrol.current.get('state') in BUSY)
                result = json.loads(json.dumps({'round':self.round, 'observations':self.observations,
                    'busy':busy, 'error':self.error}, ensure_ascii=False))
        result['robot'] = self.robot.snapshot()
        return result

    def capture(self, destination, step, attempt, parent=None):
        cabinet_id = destination.removeprefix('inspection_').upper()
        if cabinet_id not in ('A', 'B') or not self.round or not self.folder:
            raise ValueError('本次货柜或核验轮次无效')
        cancel = parent.stop_event if parent else self.cancel_event
        if cancel.is_set():
            raise InterruptedError('货柜核验已取消')
        with self.lock:
            if (digest((self.folder/'plan.json').read_bytes()) != self.round['plan_sha256']
                    or digest((self.folder/'calibration.json').read_bytes()) != self.round['calibration_sha256']):
                raise ValueError('本轮台账/标定快照被修改，拒绝核验')
            self.round['phase'] = 'observing_'+cabinet_id
            self._save()
        if parent:
            parent.current['state'] = 'observing' if attempt == 1 else 'retrying'
        deadline, sample = time.monotonic()+5, None
        after = self.robot.frame_seq
        while time.monotonic() < deadline and not cancel.is_set():
            sample = self.robot.fresh_frame(after)
            if sample:
                break
            time.sleep(.08)
        if cancel.is_set():
            raise InterruptedError('货柜核验已取消')
        if not sample:
            raise RuntimeError('5 秒内未获得新鲜机器人图像，未使用旧照片核验')
        if not self.robot.stopped():
            raise ValueError('取图时机器人没有稳定停车，拒绝货格核验')
        frame, sequence, stamp = sample
        expected = self.round['plan']['cabinets'][cabinet_id]['cells']
        vision, annotated = inspect_cabinet(frame, cabinet_id, expected, self.calibration)
        relative = f'step_{step:02}_attempt_{attempt:02}'
        directory = self.folder/relative
        directory.mkdir(exist_ok=False)
        for name, pixels in [('raw.png',frame), ('annotated.png',annotated)]:
            if not cv2.imwrite(str(directory/name),pixels):
                raise RuntimeError('货柜图像保存失败')
        observation = vision['model_observation']
        config = self.patrol.policy['laya']
        started = time.perf_counter()
        try:
            model = request_decision(observation, config)
        except Exception as exc:
            model = {'source':'unavailable', 'error':type(exc).__name__+': '+str(exc)[:240],
                'proposed_choice':None, 'model_request':build_request(observation, config.get('model','multilingual')),
                'model_response':None, 'http_wall_ms':round((time.perf_counter()-started)*1000,3)}
        choice, reasons = program_disposition(vision)
        if model.get('source') != 'laya':
            reasons.append('本次模型调用失败，真实失败已记录；最终处置依据图像与台账核验。')
        elif model.get('proposed_choice') != choice:
            reasons.append('模型原始建议与程序核验不同；保留原始建议，不授予模型运动权限。')
        evidence = {'round_id':self.round['round_id'], 'cabinet_id':cabinet_id,
            'step':step, 'attempt':attempt, 'timestamp':now(), 'sensor_stamp':stamp,
            'camera_sequence':sequence, 'pose':self.robot.pose(), 'observation':observation, 'vision':vision,
            'raw_image':relative+'/raw.png', 'annotated_image':relative+'/annotated.png',
            'image_sha256':{name:digest((directory/name).read_bytes()) for name in ('raw.png','annotated.png')},
            'plan_sha256':self.round['plan_sha256'], 'calibration_sha256':self.round['calibration_sha256'],
            'vision_implementation_sha256':self.round.get('vision_implementation_sha256'),
            'model':model, 'execution_choice':choice, 'validation_reasons':reasons,
            'execution_source':'deterministic_cabinet_policy', 'model_motion_authority':False,
            'source':'real_robot_camera', 'motion_requested':parent is not None}
        (directory/'observation.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+'\n')
        with self.lock:
            self.observations.append(evidence)
            self._write_csv(evidence)
            self._save()
        if parent:
            target = parent.folder/relative
            target.mkdir(exist_ok=False)
            for name in ('raw.png','annotated.png','observation.json'):
                shutil.copy2(directory/name,target/name)
            shutil.copy2(self.folder/'cells.csv',parent.folder/'cabinet_cells.csv')
            with parent.lock:
                parent.current['observations'].append(evidence)
            parent.emit('inspection_observed', evidence=evidence)
        return evidence

    def _write_csv(self, evidence):
        path = self.folder/'cells.csv'
        fresh = not path.exists()
        with path.open('a',encoding='utf-8-sig' if fresh else 'utf-8',newline='') as output:
            columns = ('round_id','timestamp','sensor_stamp','cabinet_id','step','attempt','cell',
                       'expected','observed','status','complete','model_choice','program_action','raw_image')
            writer = csv.DictWriter(output,fieldnames=columns)
            if fresh:
                writer.writeheader()
            for name in CELL_IDS:
                cell = evidence['vision']['cells'][name]
                writer.writerow({**{key:evidence[key] for key in ('round_id','timestamp','sensor_stamp','cabinet_id','step','attempt','raw_image')},
                    'cell':name, 'expected':cell['expected'], 'observed':cell['observed'], 'status':cell['status'],
                    'complete':evidence['vision']['complete'], 'model_choice':evidence['model'].get('proposed_choice'),
                    'program_action':evidence['execution_choice']})

    def observe(self, cabinet_id):
        if cabinet_id not in ('A','B'):
            raise ValueError('货柜必须为 A 或 B')
        handle = None
        with self.patrol.lock:
            cycle = getattr(self.patrol,'cycle_controller',None)
            if cycle and cycle.reserved:
                raise ValueError('业务循环占用相机/任务链，请先停止循环')
            if (self.observing or self.patrol.current.get('state') in BUSY
                    or self.robot.manual or self.patrol.manual_lock or self.robot.snapshot()['active_actions']):
                raise ValueError('导航、观察或手动控制尚未结束，不能并行观察')
            if not self.robot.stopped() or self.robot.fresh_frame() is None:
                raise ValueError('需要停车且有新鲜相机画面；本接口不会移动机器人')
            if shutil.disk_usage(self.root).free < 512*1024**2:
                raise ValueError('存储空间不足，未进行核验')
            handle = (self.root/'logs/task_runner.lock').open('a')
            try:
                fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
                self.observing = True
                self.cancel_event.clear()
                self.patrol.owner(True,'stationary_cabinet_observation')
                self.begin_round('stationary_observation')
            except Exception:
                self.observing = False
                self.patrol.owner(False)
                handle.close()
                raise
        try:
            result = self.capture('inspection_'+cabinet_id.lower(),1,1)
            with self.lock:
                self.round['phase'] = 'observed_'+cabinet_id
                self.round['finished_at'] = now()
                self._save()
            return result
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                if self.round:
                    self.round['phase'] = 'canceled' if self.cancel_event.is_set() else 'failed'
                self._save()
            raise
        finally:
            with self.patrol.lock:
                self.observing = False
                self.patrol.owner(False)
                if handle:
                    fcntl.flock(handle,fcntl.LOCK_UN)
                    handle.close()

    def run(self, cabinets, return_home=True):
        if (not isinstance(cabinets,list) or not cabinets or len(cabinets)>2
                or any(value not in ('A','B') for value in cabinets) or len(set(cabinets)) != len(cabinets)
                or not isinstance(return_home,bool)):
            raise ValueError('请选择不重复的 A/B 货柜及布尔返回选项')
        if shutil.disk_usage(self.root).free < 512*1024**2:
            raise ValueError('存储空间不足，未发送导航目标')
        places = ['inspection_'+value.lower() for value in cabinets]
        if return_home:
            places.append('inspection_return')
        return self.patrol.start(places,inspection_mode='cabinet')

    def finish(self, parent):
        with self.lock:
            if not self.round or self.round.get('mission_id') != parent.current.get('mission_id'):
                return
            self.round['phase'] = parent.current['state']
            self.round['finished_at'] = now()
            self.error = parent.current.get('error')
            for evidence in self.observations:
                relative = Path(evidence['raw_image']).parent
                (self.folder/relative/'observation.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+'\n')
                if (evidence.get('video') or {}).get('file'):
                    source = parent.folder/evidence['video']['file']
                    if source.is_file():
                        shutil.copy2(source,self.folder/evidence['video']['file'])
            self._save()
            shutil.copy2(self.folder/'ledger.json',parent.folder/'cabinet_ledger.json')

    def stop(self):
        self.cancel_event.set()

    def evidence_file(self, path):
        base = (self.root/'logs/cabinet_rounds').resolve()
        target = (base/path).resolve()
        if (not target.is_relative_to(base) or not target.is_file()
                or target.suffix not in ('.png','.json','.csv','.webm','.log')):
            raise ValueError('货柜证据路径不可用')
        return target
