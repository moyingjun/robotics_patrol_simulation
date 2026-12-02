#!/usr/bin/env python3
"""Known-place patrol orchestration, actual vision evidence and human review."""
from collections import deque
import csv
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from uuid import uuid4

import cv2
import numpy as np
from inspection_vision import inspect_image
from inspection_decision import rule_choice
from laya_client import request_decision

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT.parent / 'scripts'))
from task_plan import build_plan, load_registry, validate_plan

BUSY = {'starting', 'navigating', 'observing', 'retrying', 'review_required', 'canceling'}


def now():
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


class Patrol:
    def __init__(self, robot):
        self.robot = robot
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.review_event = threading.Event()
        self.thread = None
        self.process = None
        self.cancel_sent = False
        self.review_answer = None
        self.folder = None
        self.manual_lock = None
        self.manual_session = None
        self.manual_sequence = -1
        self.cabinet_controller = None
        self.cycle_controller = None
        self.events = deque(maxlen=100)
        self.current = {'state': 'idle', 'mission_id': None, 'steps': [], 'observations': [], 'step_index': 0}
        self.policy = json.loads((ROOT / 'config/inspection_policy.json').read_text())
        previous = sorted((ROOT / 'logs/missions').glob('*/result.json'), reverse=True)
        if previous:
            restored = json.loads(previous[0].read_text())
            if restored.get('state') not in BUSY:
                self.current = restored
                self.folder = previous[0].parent
                event_file = self.folder / 'events.jsonl'
                if event_file.exists():
                    for line in event_file.read_text().splitlines()[-100:]:
                        self.events.append(json.loads(line))

    def owner(self, active, reason='mission'):
        if not active and self.cycle_controller and self.cycle_controller.reserved:
            active, reason = True, 'business_cycle_reserved'
        path = ROOT / 'logs/panel_owner.json'
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps({'pid': os.getpid(), 'active': active, 'reason': reason}))
        temp.replace(path)

    def emit(self, event, **fields):
        with self.lock:
            entry = {'timestamp': now(), 'event': event, **fields}
            self.events.append(entry)
            if event.startswith('manual_'):
                with (ROOT / 'logs/console_events.jsonl').open('a') as output:
                    output.write(json.dumps(entry, ensure_ascii=False)+'\n')
                return entry
            if self.folder:
                with (self.folder / 'events.jsonl').open('a') as output:
                    output.write(json.dumps(entry, ensure_ascii=False)+'\n')
                self.save()
                if event == 'checkin_saved':
                    evidence = fields.get('evidence', {})
                    observation = evidence.get('observation', {})
                    row = {'timestamp': entry['timestamp'], 'station': fields.get('destination'),
                           'result': fields.get('result'), 'sensor_stamp': evidence.get('sensor_stamp'),
                           'qr': observation.get('qr'), 'observed_color': observation.get('observed_color'),
                           'expected_color': observation.get('expected_color'),
                           'model_suggestion': evidence.get('model', {}).get('proposed_choice'),
                           'program_action': evidence.get('execution_choice'),
                           'human_note': evidence.get('human_review', {}).get('note'),
                           'raw_image': evidence.get('raw_image')}
                    path = self.folder / 'checkins.csv'
                    fresh = not path.exists()
                    with path.open('a', encoding='utf-8-sig' if fresh else 'utf-8', newline='') as output:
                        writer = csv.DictWriter(output, fieldnames=list(row))
                        if fresh:
                            writer.writeheader()
                        writer.writerow(row)
            return entry

    def save(self):
        if self.folder:
            temporary = self.folder / 'result.tmp'
            temporary.write_text(json.dumps(self.current, ensure_ascii=False, indent=2)+'\n')
            temporary.replace(self.folder / 'result.json')

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps({'mission': self.current, 'events': list(self.events)}, ensure_ascii=False))

    def start(self, places, occlusion_demo=False, inspection_mode='legacy', cycle_token=None):
        if inspection_mode not in ('legacy', 'cabinet', 'cabinet_cycle'):
            raise ValueError('未知巡检模式')
        if inspection_mode in ('cabinet','cabinet_cycle') and (self.cabinet_controller is None or
                any(place not in ('inspection_a','inspection_b','inspection_return') for place in places or [])):
            raise ValueError('货柜核验只允许 A/B 和返回区')
        if not isinstance(places, list) or not places or len(places) > 8 or not all(isinstance(p, str) for p in places):
            raise ValueError('请选择 1–8 个已知地点')
        registry = load_registry(ROOT)
        plan = build_plan(places, registry)
        with self.lock:
            if self.cycle_controller and self.cycle_controller.reserved and cycle_token is not self.cycle_controller.token:
                raise ValueError('业务循环占用任务链；请先停止循环或处理待人工工单')
            if self.cabinet_controller and self.cabinet_controller.observing:
                raise ValueError('当前位置货柜观察尚未结束，不能并行启动任务')
            if self.current['state'] in BUSY or self.robot.manual or self.manual_lock:
                raise ValueError('任务或手动控制尚未结束')
            if self.robot.snapshot()['active_actions']:
                raise ValueError('已有其他导航目标正在执行')
            if self.robot.fresh_frame() is None:
                raise ValueError('机器人相机没有新鲜画面，未发送目标')
            mission_id = datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
            self.folder = ROOT / 'logs/missions' / mission_id
            self.folder.mkdir(parents=True, exist_ok=False)
            self.current = {'mission_id': mission_id, 'state': 'starting', 'started_at': now(),
                'scope': 'real_nav2_and_robot_rgb; laya_advisory_only', 'step_index': 0,
                'navigation_plan': plan, 'occlusion_demo': bool(occlusion_demo), 'steps': [],
                'observations': [], 'anomalies': 0, 'checkins': 0, 'motion_confirmed_stopped': False,
                'inspection_mode': inspection_mode}
            if inspection_mode in ('cabinet','cabinet_cycle'):
                try:
                    overrides = {}
                    if inspection_mode == 'cabinet_cycle':
                        if not self.cycle_controller or cycle_token is not self.cycle_controller.token:
                            raise ValueError('业务循环任务缺少内部授权')
                        self.current['cycle_id'] = self.cycle_controller.current['cycle_id']
                        overrides = {'plan_bytes_override':self.cycle_controller.plan_bytes,
                            'calibration_bytes_override':self.cycle_controller.calibration_bytes}
                    self.current['cabinet_round_id'] = self.cabinet_controller.begin_round(parent=self,**overrides)
                except Exception as exc:
                    self.current.update(state='failed', error=str(exc), finished_at=now())
                    self.save()
                    raise
            (self.folder / 'plan.json').write_text(json.dumps(self.current, ensure_ascii=False, indent=2))
            self.stop_event.clear(); self.review_event.clear(); self.review_answer = None
            self.owner(True)
            self.emit('mission_started', places=places, occlusion_demo=bool(occlusion_demo))
            self.thread = threading.Thread(target=self.run, args=(registry, plan), daemon=True)
            self.thread.start()
            return mission_id

    def wait_stopped(self, timeout=6):
        end, stable = time.monotonic()+timeout, None
        while time.monotonic() < end:
            if self.robot.stopped():
                stable = stable or time.monotonic()
                if time.monotonic()-stable >= .5:
                    return True
            else:
                stable = None
            time.sleep(.05)
        return False

    def navigate(self, destination, index):
        command = [sys.executable, str(ROOT.parent / 'scripts/task_console.py'), 'run',
                   '--places', destination, '--project-root', str(ROOT), '--timeout', '120']
        environment = dict(os.environ, PYTHONUNBUFFERED='1', PATROL_PANEL_OWNER_PID=str(os.getpid()))
        result = None
        with self.lock:
            if self.stop_event.is_set():
                return None
            self.current['state'] = 'navigating'
            self.cancel_sent = False
            self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', env=environment, start_new_session=True)
            process = self.process
        self.emit('navigation_started', destination=destination, child_pid=process.pid)
        with (self.folder / f'navigation_{index:02}.log').open('w') as output:
            for line in process.stdout:
                output.write(line); output.flush()
                if line.startswith('EVENT '):
                    try:
                        event = json.loads(line[6:])
                        if event['event'] in ('goal_accepted', 'navigation_feedback', 'cancel_result', 'task_finished'):
                            self.emit('nav_'+event['event'], destination=destination, detail=event)
                    except (ValueError, KeyError):
                        pass
                elif line.startswith('RESULT '):
                    result = json.loads(line[7:])
        process.wait(timeout=5)
        with self.lock:
            self.process = None
        if not result:
            raise RuntimeError('导航客户端没有返回结果；请查看本步日志')
        return result

    def capture(self, destination, step, attempt):
        if self.current.get('inspection_mode') in ('cabinet','cabinet_cycle'):
            return self.cabinet_controller.capture(destination, step, attempt, parent=self)
        self.current['state'] = 'observing' if attempt == 1 else 'retrying'
        end, sample = time.monotonic()+5, None
        after = self.robot.frame_seq
        while time.monotonic() < end and not self.stop_event.is_set():
            sample = self.robot.fresh_frame(after)
            if sample:
                break
            time.sleep(.08)
        if not sample:
            raise RuntimeError('5 秒内未获得新鲜相机图像')
        frame, sequence, stamp = sample
        observation, annotated = inspect_image(frame, destination)
        relative = f'step_{step:02}_attempt_{attempt:02}'
        directory = self.folder / relative
        directory.mkdir()
        for name, pixels in [('raw.png', frame), ('annotated.png', annotated)]:
            if not cv2.imwrite(str(directory / name), pixels):
                raise RuntimeError('图像保存失败')
        evidence = {'step': step, 'attempt': attempt, 'timestamp': now(), 'sensor_stamp': stamp,
            'camera_sequence': sequence, 'pose': self.robot.pose(), 'observation': observation,
            'raw_image': relative+'/raw.png', 'annotated_image': relative+'/annotated.png',
            'image_sha256': {name: hashlib.sha256((directory/name).read_bytes()).hexdigest()
                             for name in ('raw.png', 'annotated.png')}}
        try:
            evidence['model'] = request_decision(observation, self.policy['laya'])
        except Exception as exc:
            evidence['model'] = {'source': 'unavailable', 'error': type(exc).__name__, 'proposed_choice': None}
        evidence['execution_choice'] = rule_choice(observation)
        evidence['execution_source'] = 'deterministic_policy'
        evidence['model_motion_authority'] = False
        (directory / 'observation.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2)+'\n')
        with self.lock:
            self.current['observations'].append(evidence)
        self.emit('inspection_observed', evidence=evidence)
        return evidence

    def record_clip(self, relative, since):
        # Ring buffer retains a bounded 20 seconds; clips use 10 sec before / 4 sec after an event.
        if not self.stop_event.wait(4):
            pass
        frames = self.robot.clip_frames(since)
        if not frames:
            return None
        path = self.folder / relative / 'event.webm'
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'VP80'), 2, (640, 360))
        if not writer.isOpened():
            raise RuntimeError('VP8 视频编码器不可用')
        for data in frames:
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            writer.write(cv2.resize(frame, (640, 360)))
        writer.release()
        clip = cv2.VideoCapture(str(path))
        decoded = int(clip.get(cv2.CAP_PROP_FRAME_COUNT)); clip.release()
        if decoded != len(frames):
            raise RuntimeError('事件视频帧数验证失败')
        return {'file': relative+'/event.webm', 'frames': decoded, 'fps': 2,
                'duration_seconds': decoded/2, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'source': 'actual_robot_camera_ring_buffer'}

    def review(self, action, note):
        if action not in ('continue', 'retry', 'end') or not isinstance(note, str) or len(note) > 300:
            raise ValueError('无效复核操作')
        with self.lock:
            if self.current['state'] != 'review_required':
                raise ValueError('当前没有待复核事件')
            if action == 'continue' and not note.strip():
                raise ValueError('继续前请填写确认说明；异常记录会保留')
            self.review_answer = {'action': action, 'note': note.strip(), 'timestamp': now()}
            self.emit('human_review', **self.review_answer)
            self.review_event.set()

    def occluder(self, create, name):
        if create:
            xml = f'<sdf version="1.6"><model name="{name}"><static>true</static><pose>3.42 1 .58 0 0 0</pose><link name="link"><visual name="cover"><geometry><box><size>.02 .82 .42</size></box></geometry><material><ambient>.3 .3 .3 1</ambient><diffuse>.3 .3 .3 1</diffuse></material></visual></link></model></sdf>'
            request = 'sdf: '+json.dumps(xml)+' allow_renaming: false'
            service, reqtype = 'create', 'gz.msgs.EntityFactory'
        else:
            request = 'name: '+json.dumps(name)+' type: MODEL'
            service, reqtype = 'remove', 'gz.msgs.Entity'
        result = subprocess.run(['gz', 'service', '-s', '/world/default/'+service, '--reqtype', reqtype,
            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request],
            capture_output=True, text=True, timeout=6)
        if result.returncode or 'data: true' not in result.stdout:
            raise RuntimeError('Gazebo 遮挡演练操作失败: '+result.stdout[-200:]+result.stderr[-200:])
        self.emit('occlusion_created' if create else 'occlusion_removed', entity=name,
                  source='controlled_gazebo_fault_injection')

    def inspect(self, destination, index):
        if self.current.get('inspection_mode') == 'cabinet_cycle':
            return self.cycle_controller.inspect(destination,index,self)
        occluder = None
        if destination == 'inspection_c' and self.current['occlusion_demo']:
            occluder = 'inspection_demo_'+uuid4().hex[:10]
            self.occluder(True, occluder)
            time.sleep(.7)
        try:
            attempt = 1
            while not self.stop_event.is_set():
                evidence = self.capture(destination, index, attempt)
                choice = evidence['execution_choice']
                if choice == 'retry_observation' and attempt < 3:
                    self.emit('automatic_retake', destination=destination, attempt=attempt,
                              model_suggestion=evidence['model'].get('proposed_choice'))
                    if occluder:
                        self.occluder(False, occluder); occluder = None
                    self.stop_event.wait(1.)
                    attempt += 1
                    continue
                if choice == 'continue':
                    self.current['checkins'] += 1
                    self.emit('checkin_saved', destination=destination, evidence=evidence, result='normal')
                    return 'normal'
                self.current['anomalies'] += 1
                self.current['state'] = 'observing'
                relative = str(Path(evidence['raw_image']).parent)
                evidence['video'] = self.record_clip(relative, time.monotonic()-10)
                self.review_answer = None; self.review_event.clear()
                self.current['state'] = 'review_required'
                self.emit('review_required', destination=destination, evidence=evidence)
                while not self.stop_event.is_set() and not self.review_event.wait(.2):
                    pass
                if self.stop_event.is_set():
                    return 'canceled'
                answer = self.review_answer
                evidence['human_review'] = answer
                (self.folder / relative / 'observation.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2)+'\n')
                if answer['action'] == 'end':
                    self.stop_event.set(); return 'canceled'
                if answer['action'] == 'retry':
                    if attempt >= 5:
                        raise RuntimeError('已达到人工重拍上限')
                    attempt += 1; continue
                self.current['checkins'] += 1
                self.emit('checkin_saved', destination=destination, result='anomaly_acknowledged_not_resolved',
                          evidence=evidence)
                return 'anomaly_acknowledged'
            return 'canceled'
        finally:
            if occluder:
                self.occluder(False, occluder)

    def run(self, registry, plan):
        try:
            for index, step in enumerate(plan['steps'], 1):
                if self.stop_event.is_set():
                    break
                validate_plan(plan, load_registry(ROOT))
                self.current['step_index'] = index
                self.current['destination'] = step['destination']
                navigation = self.navigate(step['destination'], index)
                self.current['steps'].append({'destination': step['destination'], 'navigation': navigation})
                if self.stop_event.is_set():
                    break
                if not navigation or navigation.get('outcome') != 'succeeded':
                    raise RuntimeError('本步导航失败，后续步骤未执行')
                if not self.wait_stopped():
                    raise RuntimeError('到点后未确认稳定停车')
                if step['destination'] in self.policy['stations']:
                    self.current['steps'][-1]['inspection'] = self.inspect(step['destination'], index)
            self.current['motion_confirmed_stopped'] = self.wait_stopped() and not self.robot.snapshot()['active_actions']
            if self.stop_event.is_set():
                self.current['state'] = 'canceled' if self.current['motion_confirmed_stopped'] else 'stop_unconfirmed'
            else:
                self.current['state'] = 'completed_with_anomalies' if self.current['anomalies'] else 'completed'
            self.emit('mission_finished', state=self.current['state'])
        except Exception as exc:
            if self.process and self.process.poll() is None:
                if not self.cancel_sent:
                    self.process.send_signal(signal.SIGINT); self.cancel_sent = True
                try:
                    self.process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    pass
            stopped = self.wait_stopped()
            if isinstance(exc, InterruptedError) and self.stop_event.is_set():
                self.current.update(state='canceled' if stopped else 'stop_unconfirmed',
                                    motion_confirmed_stopped=stopped)
                self.emit('mission_finished', state=self.current['state'])
            else:
                self.current.update(state='failed', error=str(exc), motion_confirmed_stopped=stopped)
                self.emit('mission_failed', reason=str(exc))
        finally:
            self.current['finished_at'] = now()
            try:
                if self.current.get('inspection_mode') in ('cabinet','cabinet_cycle') and self.cabinet_controller:
                    self.cabinet_controller.finish(self)
            except Exception as exc:
                self.current.update(state='failed', error='货柜证据归档失败: '+str(exc))
                self.emit('mission_failed', reason=self.current['error'])
            finally:
                self.owner(False)
                self.save()

    def stop(self):
        with self.lock:
            if self.robot.manual:
                self.robot.set_manual(False)
                if self.manual_lock:
                    fcntl.flock(self.manual_lock, fcntl.LOCK_UN)
                    self.manual_lock.close(); self.manual_lock = None
                self.manual_session = None
                self.owner(False)
                self.emit('manual_stopped')
            if self.current['state'] in BUSY:
                self.stop_event.set(); self.review_event.set()
                self.current['state'] = 'canceling'
                if self.process and self.process.poll() is None and not self.cancel_sent:
                    self.process.send_signal(signal.SIGINT)
                    self.cancel_sent = True
                self.emit('operator_stop_requested')

    def takeover(self):
        with self.lock:
            if self.cycle_controller and self.cycle_controller.reserved:
                raise ValueError('请先取消业务循环并等待场景/导航停止，再人工接管')
            if self.cabinet_controller and self.cabinet_controller.observing:
                raise ValueError('当前位置货柜观察尚未结束；可先停止，不能并行接管')
        self.stop()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=22)
        if self.thread and self.thread.is_alive():
            raise ValueError('取消仍在处理中，尚不能手动接管')
        if not self.wait_stopped():
            raise ValueError('停车尚未确认，接管被拒绝')
        with self.lock:
            if self.manual_lock:
                return
            handle = (ROOT / 'logs/task_runner.lock').open('a')
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.robot.set_manual(True)
            except Exception:
                handle.close(); raise
            self.manual_lock = handle
            self.manual_session = uuid4().hex
            self.manual_sequence = -1
            self.owner(True, 'manual')
            self.emit('manual_takeover')

    def manual_velocity(self, linear, angular, session, sequence):
        with self.lock:
            if session != self.manual_session or not session:
                raise ValueError('手动控制会话已失效')
            if not isinstance(sequence, int) or isinstance(sequence, bool) or sequence <= self.manual_sequence:
                raise ValueError('忽略过期的手动速度请求')
            self.robot.manual_velocity(linear, angular)
            self.manual_sequence = sequence

    def release_manual(self):
        self.robot.set_manual(False)
        if not self.wait_stopped():
            raise ValueError('退出手动后停车尚未确认')
        with self.lock:
            if self.manual_lock:
                fcntl.flock(self.manual_lock, fcntl.LOCK_UN)
                self.manual_lock.close(); self.manual_lock = None
            self.owner(False)
            self.manual_session = None
            self.emit('manual_released')

    def reconcile_manual(self):
        with self.lock:
            if self.manual_lock and not self.robot.manual:
                fcntl.flock(self.manual_lock, fcntl.LOCK_UN)
                self.manual_lock.close(); self.manual_lock = None
                self.manual_session = None
                self.owner(False)
                self.emit('manual_interlock', reason=self.robot.manual_fault)

    def shutdown(self):
        self.stop()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=25)
        if self.robot.manual or self.manual_lock:
            self.release_manual()
        self.owner(False)
