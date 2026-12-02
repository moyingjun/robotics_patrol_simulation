"""A-rack editing adapter for the existing console; never sends robot goals."""
from datetime import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import cv2
import numpy as np
from full_frame_qr import decode_full_frame, _quad_iou, DUPLICATE_IOU
from slot_scene import (CONFIG,FIXTURE,LEGACY,SlotScene,Transport,SceneUnavailable,SceneResultUnknown,
                        differences,expected_model,fixture_xml,prepare,slots,edit_lock,owned_scene,APPEARANCE_COLORS)
from slot_operations import SlotOperations,SceneRequestError,canonical_operation_id
from slot_occupancy import classify_occupancy

ROOT=Path(__file__).resolve().parent.parent
BUSY={'starting','navigating','observing','retrying','review_required','canceling'}


def decode_slot_frame(frame):
    """Keep the existing full scan, re-decode only its blank candidates.

    Crops derive from detected pixels, never from a slot plan or Scene truth.
    The old duplicate-IoU rule verifies that a recovered code is the SAME
    geometric candidate, not a neighboring barcode in the padded crop.
    """
    candidates,audit=decode_full_frame(frame);decoded=[];recovered=[]
    audit['initial_decoded']=[value for value,_ in candidates if value]
    for value,points in candidates:
        method='full_frame_multi'
        if not value:
            x0,y0=points.min(axis=0);x1,y1=points.max(axis=0);pad=.25*max(x1-x0,y1-y0)
            left,top=max(0,int(x0-pad)),max(0,int(y0-pad))
            right,bottom=min(frame.shape[1],int(x1+pad)),min(frame.shape[0],int(y1+pad))
            crop=frame[top:bottom,left:right]
            if not crop.size:continue
            text,local,_=cv2.QRCodeDetector().detectAndDecode(crop)
            if text and local is not None:
                actual=local.reshape(4,2)+np.array([left,top],np.float32)
                if _quad_iou(points,actual)>=DUPLICATE_IOU:
                    value,points,method=text,actual,'detected_candidate_single_redecode'
                    recovered.append({'text':text,'crop_bounds':[left,top,right,bottom],'corners':actual.tolist()})
        if value:decoded.append({'text':value,'corners':points.tolist(),'method':method})
    audit['candidate_redecode']=recovered
    return decoded,audit


class NativeCamera:
    def __init__(self,node):
        from gz.msgs10.image_pb2 import Image
        self.lock=threading.Lock();self.latest=None;self.error=None
        if not node.subscribe(Image,'/inspection/camera/image',self.receive):
            raise RuntimeError('原生机器人RGB订阅失败')

    def receive(self,msg):
        try:
            encoding=msg.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_number[msg.pixel_format_type].name
            if encoding!='RGB_INT8':raise ValueError('Unsupported native RGB: '+encoding)
            frame=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
            sample=(msg.header.stamp.sec+msg.header.stamp.nsec/1e9,time.monotonic(),cv2.cvtColor(frame,cv2.COLOR_RGB2BGR),msg.SerializeToString())
            with self.lock:self.latest=sample
        except Exception as exc:
            with self.lock:self.error=repr(exc)

    def fresh(self,after_sensor_stamp=None):
        started=time.monotonic();deadline=started+5
        while time.monotonic()<deadline:
            with self.lock:sample,error=self.latest,self.error
            if error:raise RuntimeError(error)
            if (sample and sample[1]>started and time.monotonic()-sample[1]<1
                    and (after_sensor_stamp is None or sample[0]>after_sensor_stamp)):return sample
            time.sleep(.04)
        raise RuntimeError('5秒内没有机器人原生RGB新帧；未复用历史图')


class WarehouseSlots:
    def __init__(self,robot,patrol,cabinet,cycle,root=ROOT):
        self.robot,self.patrol,self.cabinet,self.cycle=robot,patrol,cabinet,cycle
        self.root=Path(root);self.lock=threading.RLock();self.busy=False
        self.rpc=None;self.editor=None;self.scene_actions=None;self.camera=None;self.enabled=False
        self.cancel_event=threading.Event()
        self.camera_session_id=uuid4().hex
        self.cached=None;self.read_at=0.;self.last_error=None;self.last_capture=None

    def guard(self):
        if self.busy and self.cancel_event.is_set():raise ValueError('货位操作已取消；不再发送后续实体修改')
        snapshot=self.robot.snapshot()
        if self.cycle.reserved or self.cabinet.observing or self.patrol.current.get('state') in BUSY:
            raise ValueError('巡检、业务循环或相机观察占用中')
        if self.robot.manual or self.patrol.manual_lock or snapshot['active_actions']:
            raise ValueError('请先退出手动接管并结束导航目标')
        if not self.robot.stopped():raise ValueError('未确认停车，拒绝改变货物场景')
        if any(snapshot['ages'].get(k,999)>.7 for k in ('clock','scan','odom')):
            raise ValueError('时钟、激光或里程计不新鲜，拒绝场景操作')
        return True

    def cancel_current(self):
        self.cancel_event.set()

    def connect(self):
        if self.rpc is None:
            self.rpc=Transport(guard=self.guard);self.editor=SlotScene(self.rpc)
            self.rpc.trace_sink=self._record_rpc
            self.scene_actions=SlotOperations(self.editor,self.root)

    def _record_rpc(self,event):
        with (self.root/'logs/scene_rpc.jsonl').open('a',encoding='utf-8') as output:
            output.write(json.dumps(event,ensure_ascii=False)+'\n')

    def _accept_scene(self,scene):
        self.enabled=FIXTURE in scene
        if self.enabled:
            if differences(expected_model(fixture_xml()),scene[FIXTURE]):
                raise ValueError('A区固定LOC支架与当前配置不一致')
            self.cached=self.editor.state(scene)
        else:self.cached=None
        self.read_at=time.monotonic();self.last_error=None
        return scene

    def refresh(self):
        self.connect()
        with edit_lock():return self._accept_scene(self.rpc.scene())

    def snapshot(self):
        if not self.busy and time.monotonic()-self.read_at>6 and self.lock.acquire(blocking=False):
            try:
                self.refresh()
            except Exception as exc:
                self.last_error=str(exc);self.read_at=time.monotonic()
            finally:self.lock.release()
        try:self.guard();blocked=None
        except Exception as exc:blocked=str(exc)
        return {'enabled':self.enabled,'busy':self.busy,'can_edit':not self.busy and not blocked and not self.last_error,
                'can_capture':self.enabled and not self.busy and not blocked,
                'blocked_reason':blocked or self.last_error,'slots':self.cached['slots'] if self.cached else {x:None for x in slots()},
                'catalog':CONFIG['catalog'],'source':'private_Gazebo_scene_control_NOT_robot_observation',
                'appearances':self.cached.get('appearances',{}) if self.cached else {},
                'supported_appearances':list(APPEARANCE_COLORS),
                'readback_age_s':round(time.monotonic()-self.read_at,3) if self.read_at else None,
                'last_capture':self.last_capture,'label_side_mm':CONFIG['label_side_m']*1000,
                'inventory':self.cycle.slot_inventory(),'scene_reliability_version':'W2.23',
                'can_reconcile':not self.busy and not blocked,
                'pending_scene_operations':self.scene_actions.pending() if self.scene_actions else []}

    def recheck_boundary(self):
        clock=self.robot.get_clock().now().nanoseconds/1e9
        if not np.isfinite(clock) or clock<=0:raise ValueError('申请复查时仿真时钟尚未有效')
        latest=self.cycle.slot_inventory()['last_observation']
        floor=max(clock,latest['sensor_stamp'] if latest else 0)
        return {'sensor_floor':floor,'requested_steady_s':time.monotonic(),
                'camera_session_id':self.camera_session_id,'source':'live_ROS_sim_clock_and_latest_observation'}

    def apply(self,body,operation_source=None):
        if not isinstance(body,dict) or set(body)-{'operation','box','slot','order_id','note','operation_id','appearance'}:raise ValueError('无效场景操作字段')
        operation=body.get('operation')
        if 'appearance' in body and (operation!='add' or body['appearance'] not in APPEARANCE_COLORS):
            raise ValueError('仅放入箱体时可选择已配置的蓝色/黄色；原实体不直接换色')
        if operation not in ('install','add','move','remove','capture','begin_inspection','submit_capture','request_recheck','capture_recheck'):raise ValueError('不支持的货位操作')
        scene_operation=operation in ('install','add','move','remove')
        scene_identity=canonical_operation_id(body.get('operation_id')) if scene_operation else None
        with self.lock:
            handle=None
            with self.patrol.lock:
                self.guard()
                if self.busy:raise ValueError('已有货位操作正在执行')
                handle=(self.root/'logs/task_runner.lock').open('a')
                try:fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:handle.close();raise ValueError('其他任务正在占用机器人')
                self.busy=True;self.patrol.owner(True,'warehouse_slot_scene_edit')
                self.cancel_event.clear()
            name=datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')+'_'+uuid4().hex[:6]
            folder=self.root/'logs/slot_edits'/name
            entry={'operation':operation,'box':body.get('box'),'slot':body.get('slot'),
                   'started_at':datetime.now().astimezone().isoformat(),'status':'FAILED',
                   'robot_before':self.robot.snapshot(),'changes_expected_ledger':False,'robot_motion_requested':False}
            if scene_operation:entry['operation_id']=scene_identity
            try:
                folder.mkdir(parents=True,exist_ok=False)
                if operation in ('capture','begin_inspection','submit_capture','request_recheck','capture_recheck'):
                    if not self.enabled:raise ValueError('请先启用A区双货位')
                    # Scene truth is neither an input nor a gate for pixels.
                    # A readback failure must not discard a valid new image.
                    entry['scene_readback']='NOT_REQUIRED_FOR_CAMERA_CAPTURE'
                    if operation=='begin_inspection':
                        entry['result']={'inspection_id':self.cycle.begin_slot_inspection()}
                    elif operation=='submit_capture':
                        if not self.last_capture:raise ValueError('尚无本次相机结果，不能提交')
                        entry['result']=self.cycle.submit_slot_capture(self.last_capture,
                            self.root/'logs/slot_edits'/self.last_capture['observation_id'])
                    elif operation=='request_recheck':
                        entry['result']=self.cycle.request_slot_recheck(body.get('order_id'),self.recheck_boundary(),
                            operation_source=operation_source,note=body.get('note',''))
                    elif operation=='capture_recheck':
                        tasks=self.cycle.pending_slot_rechecks()
                        if not tasks:raise ValueError('没有等待复查的申请；先对工单点击“已整改，申请复查”')
                        try:entry['result']=self.capture(folder,recheck_tasks=tasks)
                        except Exception as exc:
                            self.cycle.event('identity_recheck_capture_failed','未取得有效新图，工单不销项。',
                                request_ids=[x['id'] for x in tasks],error=str(exc))
                            raise
                    else:entry['result']=self.capture(folder)
                else:
                    self.connect()
                    if operation=='install':
                        with edit_lock(),self.rpc.operation_scope(entry['operation_id']):
                            if self.scene_actions.pending():
                                raise SceneRequestError('Resolve pending entity operations before changing the fixture')
                            scene=self._accept_scene(self.rpc.scene());entry['before']=owned_scene(scene)
                            prepare(self.root);entry['legacy_removal']=[]
                            for old in LEGACY:
                                if old in scene:entry['legacy_removal'].append(self.rpc.mutate('remove',old))
                            entry['result']=self.editor._apply('init') if FIXTURE not in scene else {'confirmed':True,'already_installed':True,'confirmed_scene':owned_scene(scene)}
                    elif not self.enabled:raise ValueError('请先启用A区双货位')
                    else:
                        kwargs={'appearance':body['appearance']} if 'appearance' in body else {}
                        entry['result']=self.scene_actions.execute(operation,body.get('box'),body.get('slot'),entry['operation_id'],**kwargs)
                    # Reuse the ACTUAL Scene that already confirmed the write.
                    # Never downgrade confirmed success with a redundant RPC.
                    after=entry['result'].get('confirmed_scene')
                    if not after:raise SceneRequestError('No actual Scene confirmation available',detail={'operation_id':entry['operation_id']})
                    entry['operation_state']='OPERATION_CONFIRMED';entry['after']=owned_scene(after)
                    entry.setdefault('before',entry['result'].get('before_scene'))
                    try:self._accept_scene(after)
                    except Exception as exc:
                        self.last_error=str(exc);entry['state_readback_error']=str(exc)
                entry['status']='PASS';entry['robot_after']=self.robot.snapshot()
                return {'status':'PASS','operation_state':entry.get('operation_state'),
                    'operation_id':entry.get('operation_id'),'evidence':'/slot-evidence/'+name+'/operation.json',
                    'state':self.snapshot(),'result':entry['result'],'state_warning':entry.get('state_readback_error')}
            except Exception as exc:
                self.last_error=str(exc);entry['error']=repr(exc)
                if scene_operation:
                    entry['operation_state']=getattr(exc,'operation_state','RESULT_UNKNOWN' if isinstance(exc,SceneResultUnknown) else 'OPERATION_FAILED')
                    entry['error_detail']=getattr(exc,'detail',{})
                raise
            finally:
                entry['finished_at']=datetime.now().astimezone().isoformat()
                if scene_operation and self.rpc:
                    entry['rpc_events']=[x for x in self.rpc.events if x.get('operation_id')==entry['operation_id']]
                try:
                    if folder.is_dir():(folder/'operation.json').write_text(json.dumps(entry,ensure_ascii=False,indent=2)+'\n')
                finally:
                    with self.patrol.lock:
                        self.busy=False
                        try:self.patrol.owner(False)
                        finally:
                            if handle:fcntl.flock(handle,fcntl.LOCK_UN);handle.close()

    def capture(self,folder,recheck_tasks=None):
        inventory=self.cycle.slot_inventory()
        inspection_id=inventory['inspection_id'] or self.cycle.begin_slot_inspection()
        if recheck_tasks and any(x['camera_boundary']['camera_session_id']!=self.camera_session_id for x in recheck_tasks):
            raise ValueError('采集会话已经变化；请重新点击申请复查，不能沿用重载前的申请')
        if self.camera is None:
            self.connect();self.camera=NativeCamera(self.rpc.observer_node)
        started=time.monotonic()
        if recheck_tasks:
            floor=max(x['camera_boundary']['sensor_floor'] for x in recheck_tasks)
            stamp,received,frame,raw=self.camera.fresh(after_sensor_stamp=floor)
        else:stamp,received,frame,raw=self.camera.fresh()
        self.guard()
        decoded,audit=decode_slot_frame(frame)
        occupancy=classify_occupancy(frame,decoded)
        if not cv2.imwrite(str(folder/'raw.png'),frame):raise OSError('相机图片保存失败')
        (folder/'image.pb').write_bytes(raw)
        pose=self.robot.pose();at_a=bool(pose and pose['fresh'] and np.hypot(pose['x']-2.1,pose['y']-5.8)<=.25 and abs(pose['yaw'])<=.07)
        result={'source':'native_Gazebo_robot_RGB','topic':'/inspection/camera/image','sensor_stamp':stamp,
                'timestamp':datetime.now().astimezone().isoformat(timespec='milliseconds'),
                'inspection_id':inspection_id,'observation_id':folder.name,
                'purpose':'recheck' if recheck_tasks else 'inspection',
                'recheck_request_ids':[x['id'] for x in recheck_tasks] if recheck_tasks else [],
                'camera_session_id':self.camera_session_id,'acquisition_started_steady_s':started,'received_steady_s':received,
                'resolution':[frame.shape[1],frame.shape[0]],'decoded':decoded,'qr_scan':audit,
                'occupancy_observation':occupancy,
                'raw_image':'/slot-evidence/'+folder.name+'/raw.png','at_inspection_a':at_a,'robot_pose':pose,
                'raw_message_sha256':hashlib.sha256(raw).hexdigest(),
                'png_sha256':hashlib.sha256((folder/'raw.png').read_bytes()).hexdigest(),
                'business_result':'NOT_EVALUATED','note':'扫码来自像素；只有申请后有效新帧的显式复查可以销项，普通拍照不销项'}
        (folder/'camera.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        self.last_capture=result
        self.guard()
        if at_a:
            try:
                registered=self.cycle.submit_slot_capture(result,folder)
                result.update(business_result='EVALUATED',inventory=registered['inventory'])
            except Exception as exc:
                result.update(business_result='FAILED',business_error=str(exc))
        else:result.update(business_result='NOT_EVALUATED',business_error='当前位置不符合 A 点观察条件；仅保存原图')
        (folder/'camera.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        return result

    def evidence_file(self,relative):
        base=(self.root/'logs/slot_edits').resolve();target=(base/relative).resolve()
        if not target.is_relative_to(base) or not target.is_file() or target.suffix not in ('.png','.json','.pb'):
            raise ValueError('货位证据路径不可用')
        return target
