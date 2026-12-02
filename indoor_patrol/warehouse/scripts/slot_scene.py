"""Two-slot scene editing increment. No ROS, navigation or inventory writes.

Warehouse A integration; edits require the existing panel stopped/task-owner guard.
"""
import argparse
from contextlib import contextmanager
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from uuid import uuid4

HERE = Path(__file__).resolve().parent.parent
WORLD = 'default'
FIXTURE = 'patrol_slot_v1_fixture'
PREFIX = 'patrol_slot_v1_box_'
LEGACY = ('inspection_label_inspection_a', 'patrol_cabinet_grid_v1_A')
CONFIG = json.loads((HERE/'config/slot_scene.json').read_text())
from cycle_gz_rpc import expected_model, observed_model, differences

COLORS = {'blue': [.12, .38, .72, 1], 'red': [.8, .12, .12, 1],
          'green': [.12, .65, .3, 1], 'yellow': [.9, .75, .12, 1]}
APPEARANCE_CONFIG = json.loads((HERE/'config/slot_appearance_profiles.json').read_text(encoding='utf-8'))
APPEARANCE_COLORS = {k:v['rgba'] for k,v in APPEARANCE_CONFIG['appearances'].items()}


class SceneUnavailable(RuntimeError):
    """A read failed. It says nothing about a previously dispatched write."""
    def __init__(self, message, detail=None):
        super().__init__(message);self.detail=detail or {}


class SceneResultUnknown(RuntimeError):
    def __init__(self, message, detail=None):
        super().__init__(message);self.detail=detail or {}


def owned_scene(scene):
    return {k:deepcopy(v) for k,v in scene.items() if k in (FIXTURE,*LEGACY) or k.startswith(PREFIX)}


@contextmanager
def edit_lock():
    """Serialize the read/check/mutate transaction across CLI processes."""
    folder = HERE/'logs'; folder.mkdir(exist_ok=True)
    with (folder/'editor.lock').open('a+b') as handle:
        if os.name == 'posix':
            import fcntl
            try:fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:raise RuntimeError('Another editor owns this fixture')
            try:yield
            finally:fcntl.flock(handle, fcntl.LOCK_UN)
        else:
            import msvcrt
            if handle.tell() == 0:handle.write(b'0');handle.flush()
            handle.seek(0)
            try:msvcrt.locking(handle.fileno(),msvcrt.LK_NBLCK,1)
            except OSError:raise RuntimeError('Another editor owns this fixture')
            try:yield
            finally:handle.seek(0);msvcrt.locking(handle.fileno(),msvcrt.LK_UNLCK,1)


def slots(config=CONFIG):
    """Compute snap poses; no arbitrary user coordinates are accepted."""
    if not re.fullmatch('[A-Z]', config['rack_id']):
        raise ValueError('Rack identity must be one uppercase ASCII character')
    for key in ('rows', 'columns'):
        if type(config[key]) is not int or config[key] < 1:
            raise ValueError('Positive integer grid dimensions required')
    for values in (config['origin'], config['box_size']):
        if len(values) != 3 or any(type(x) not in (float, int) or not math.isfinite(x) for x in values):
            raise ValueError('Finite xyz and box dimensions required')
    for key in ('column_pitch', 'row_pitch', 'label_side_m'):
        if type(config[key]) not in (float, int) or not math.isfinite(config[key]) or config[key] <= 0:
            raise ValueError('Positive finite pitches and label size required')
    if min(config['box_size']) <= 0 or config['column_pitch'] <= config['box_size'][1]:
        raise ValueError('Box footprints overlap or have invalid dimensions')
    if config['rows'] > 1 and config['row_pitch'] <= config['box_size'][2]:
        raise ValueError('Vertical box envelopes overlap')
    x, y, z = config['origin']
    return {f"{config['rack_id']}-{r*config['columns']+c+1:02}":
            [x, y-c*config['column_pitch'], z+r*config['row_pitch']]
            for r in range(config['rows']) for c in range(config['columns'])}


def add(parent, tag, text=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    if text is not None:
        item.text = str(text)
    return item


def solid(link, name, pose, size, color, collision=False):
    visual = add(link, 'visual', name=name)
    add(visual, 'pose', ' '.join(map(str, pose))+' 0 0 0')
    add(add(add(visual, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
    material = add(visual, 'material')
    rgba = ' '.join(map(str, color))
    add(material, 'ambient', rgba); add(material, 'diffuse', rgba)
    if collision:
        hit = add(link, 'collision', name=name+'_collision')
        add(hit, 'pose', ' '.join(map(str, pose))+' 0 0 0')
        add(add(add(hit, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))


def label(link, name, pose, filename, side):
    visual = add(link, 'visual', name=name)
    add(visual, 'pose', ' '.join(map(str, pose))+f' {math.pi/2} 0 {-math.pi/2}')
    plane = add(add(visual, 'geometry'), 'plane')
    add(plane, 'normal', '0 0 1'); add(plane, 'size', f'{side} {side}')
    material = add(visual, 'material')
    add(material, 'ambient', '1 1 1 1'); add(material, 'diffuse', '1 1 1 1')
    metal = add(add(material, 'pbr'), 'metal')
    add(metal, 'albedo_map', 'model://slot_labels/materials/textures/'+filename)
    add(metal, 'roughness', '1'); add(metal, 'metalness', '0')


def model(name, pose):
    doc = ET.Element('sdf', version='1.9')
    obj = add(doc, 'model', name=name)
    add(obj, 'static', 'true'); add(obj, 'pose', ' '.join(map(str, pose))+' 0 0 0')
    return doc, add(obj, 'link', name='body')


def fixture_xml(config=CONFIG):
    positions = slots(config)
    doc, link = model(FIXTURE, [0, 0, 0])
    gray = [.5, .55, .6, 1]
    for index, (slot, (x, y, z)) in enumerate(positions.items()):
        solid(link, 'shelf_'+slot, [x, y, z-.105], [.28, .34, .025], gray, True)
        solid(link, 'loc_back_'+slot, [x-.15, y, z-.18], [.008, .13, .13], [1, 1, 1, 1])
        label(link, 'LOC_'+slot, [x-.156, y, z-.18], 'LOC_'+slot+'.png', config['label_side_m'])
    for y in (max(p[1] for p in positions.values())+.18, min(p[1] for p in positions.values())-.18):
        solid(link, 'post_'+str(y), [config['origin'][0]+.1, y, .45], [.035, .035, .9], gray, True)
    return ET.tostring(doc, encoding='unicode')


def box_xml(box_id, slot_id, config=CONFIG, appearance=None):
    positions = slots(config)
    if box_id not in config['catalog'] or not re.fullmatch('BOX[0-9]{3}', box_id):
        raise ValueError('Unknown box identity')
    if slot_id not in positions:
        raise ValueError('Unknown target slot')
    dx, dy, dz = config['box_size']; wall = .008
    doc, link = model(PREFIX+box_id, positions[slot_id])
    appearance = config['catalog'][box_id]['color'] if appearance is None else appearance
    if appearance not in APPEARANCE_COLORS:raise ValueError('Unsupported box appearance')
    color = APPEARANCE_COLORS[appearance]
    # A reusable open-top bin, not a thin color patch.
    solid(link, 'bottom', [0, 0, -dz/2+wall/2], [dx, dy, wall], color, True)
    for sign, name in [(-1, 'front'), (1, 'back')]:
        solid(link, name, [sign*(dx-wall)/2, 0, 0], [wall, dy, dz], color, True)
        solid(link, 'side_'+name, [0, sign*(dy-wall)/2, 0], [dx, wall, dz], color, True)
    label(link, 'MAT_'+box_id, [-dx/2-.002, 0, 0], 'MAT_'+box_id+'.png', config['label_side_m'])
    return ET.tostring(doc, encoding='unicode')


def prepare(directory=HERE):
    import cv2
    import numpy as np
    directory = Path(directory)
    textures = directory/'assets/slot_labels/materials/textures'
    textures.mkdir(parents=True, exist_ok=True)
    labels = [('LOC:'+s, 'LOC_'+s+'.png') for s in slots()]
    labels += [('MAT:'+b, 'MAT_'+b+'.png') for b in CONFIG['catalog']]
    rows = []
    for payload, filename in labels:
        image = cv2.QRCodeEncoder_create().encode(payload)
        ys, xs = np.where(image < 128)
        core = image[ys.min():ys.max()+1, xs.min():xs.max()+1]
        image = np.pad(core, 4, constant_values=255)
        image = cv2.resize(image, None, fx=16, fy=16, interpolation=cv2.INTER_NEAREST)
        target = textures/filename
        if not cv2.imwrite(str(target), image):
            raise OSError('QR texture could not be saved')
        decoded, _, _ = cv2.QRCodeDetector().detectAndDecode(image)
        if decoded != payload:
            raise ValueError('Generated QR self-check failed: '+payload)
        rows.append({'payload':payload, 'file':str(target.relative_to(directory)),
                     'physical_side_m':CONFIG['label_side_m'], 'core_modules':int(core.shape[0]),
                     'quiet_zone_modules':4, 'sha256':hashlib.sha256(target.read_bytes()).hexdigest()})
    (directory/'assets/slot_labels/LABELS.json').write_text(json.dumps(rows, indent=2)+'\n')
    generated=directory/'generated/slot_scene'; generated.mkdir(parents=True,exist_ok=True)
    (generated/'fixture.sdf').write_text(fixture_xml())
    return rows


class Transport:
    """Native CLI RPCs, native pose subscription, existing Scene comparisons."""
    def __init__(self, guard=None):
        self.guard=guard
        from gz.transport13 import Node
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.scene_pb2 import Scene
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.pose_v_pb2 import Pose_V
        # The native CLI is already used by cabinet_scene.service(). Keeping
        # requests in a child process leaves Python sensor callbacks running.
        self.observer_node = Node()
        self.Boolean, self.Empty, self.Entity = Boolean, Empty, Entity
        self.EntityFactory, self.Scene, self.Pose = EntityFactory, Scene, Pose
        self.events = []
        self.request_lock=threading.Lock();self.trace_context=threading.local();self.trace_sink=None
        self.pose_lock=threading.Lock();self.pose_changed=threading.Condition(self.pose_lock)
        self.poses={};self.last_pose_message=None;self.last_pose_received=-1
        if not self.observer_node.subscribe(Pose_V,f'/world/{WORLD}/pose/info',self.receive_poses):
            raise RuntimeError('Native pose subscription failed')

    def receive_poses(self, msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nsec/1e9
        received=time.monotonic()
        with self.pose_lock:
            self.last_pose_message=msg.SerializeToString()
            self.last_pose_received=received
            self.poses={}
            for pose in msg.pose:
                self.poses[pose.id]={'name':pose.name,'position':[pose.position.x,pose.position.y,pose.position.z],
                    'orientation':[pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w],
                    'sensor_stamp':stamp,'received_steady_s':received}
            self.pose_changed.notify_all()

    def wait_mutation_update(self, name, expected, dispatched):
        """Wait on real update notifications, not a longer service ACK budget.

        Gazebo UserCommands queues an edit. A positive Boolean is not proof
        that the following simulation/render update has executed it.
        """
        deadline=time.monotonic()+3
        with self.pose_changed:
            while time.monotonic()<deadline:
                poses=[p for p in self.poses.values() if p['name']==name]
                fresh=self.last_pose_received>dispatched
                matches=(not poses) if expected is None else any(
                    not differences(expected['position'],p['position']) and
                    not differences(expected['orientation'],p['orientation'],'.orientation') for p in poses)
                if fresh and matches:
                    return {'confirmed':True,'source':f'/world/{WORLD}/pose/info',
                            'received_steady_s':self.last_pose_received,'after_dispatch':dispatched}
                self.pose_changed.wait(max(0,deadline-time.monotonic()))
        return {'confirmed':False,'reason':'No matching post-dispatch native pose update within 3s'}

    @contextmanager
    def operation_scope(self, identity):
        previous=getattr(self.trace_context,'operation_id',None)
        self.trace_context.operation_id=identity
        try:yield
        finally:self.trace_context.operation_id=previous

    def request(self, service, message, reply):
        from google.protobuf import text_format
        queued=time.monotonic()
        with self.request_lock:
            started=time.monotonic();response=None;ok=False
            detail={'request_id':uuid4().hex,'operation_id':getattr(self.trace_context,'operation_id',None),
                'service':service,'pid':os.getpid(),'started_at':datetime.now().astimezone().isoformat(),
                'started_steady_s':started,'queued_steady_s':queued,'lock_wait_s':started-queued,
                'backend':'native_gz_cli_child_process','transport_ok':False,
                'rpc_timeout_ms':2500,'process_timeout_s':6,'failure_kind':None,
                'timing_scope':'client_call_including_CLI_start_discovery_reply_NOT_server_latency'}
            called=None
            try:
                command=['gz','service','-s',f'/world/{WORLD}/'+service,
                         '--reqtype',message.DESCRIPTOR.full_name,'--reptype',reply.DESCRIPTOR.full_name,
                         '--timeout','2500','--req',text_format.MessageToString(message)]
                called=time.monotonic()
                process=subprocess.run(command,capture_output=True,text=True,timeout=6)
                detail['process_elapsed_s']=time.monotonic()-called
                detail.update(exit_code=process.returncode,stdout=process.stdout[:4096],stderr=process.stderr[:4096],
                    stdout_bytes=len(process.stdout.encode()),stdout_sha256=hashlib.sha256(process.stdout.encode()).hexdigest())
                # Gazebo 13.6 CLI returns zero even when the RPC times out.
                # Retain the diagnostic; never promote a timeout to an ACK.
                if 'service call timed out' in process.stderr.lower():
                    detail['failure_kind']='RPC_TIMEOUT'
                elif process.returncode!=0:detail['failure_kind']='CLI_EXIT_NONZERO'
                elif not process.stdout.strip():detail['failure_kind']='EMPTY_REPLY'
                else:
                    parsed=time.monotonic()
                    response=reply();text_format.Parse(process.stdout,response)
                    detail['parse_elapsed_s']=time.monotonic()-parsed;ok=True
                    if hasattr(response,'data'):detail['reply_boolean']=bool(response.data)
            except subprocess.TimeoutExpired as exc:
                # subprocess.run already kills/reaps its own timed-out child.
                # This does NOT prove that a dispatched world edit did not run.
                def decoded(value):return value.decode(errors='replace') if isinstance(value,bytes) else (value or '')
                stdout,stderr=decoded(exc.stdout),decoded(exc.stderr)
                detail.update(failure_kind='LOCAL_PROCESS_TIMEOUT',exit_code=None,
                    stdout=stdout[:4096],stderr=stderr[:4096],stdout_bytes=len(stdout.encode()),
                    stdout_sha256=hashlib.sha256(stdout.encode()).hexdigest(),
                    process_elapsed_s=time.monotonic()-called if called is not None else None,
                    error=type(exc).__name__+': local CLI process deadline exceeded')
            except text_format.ParseError as exc:
                detail.update(failure_kind='PROTOBUF_PARSE_FAILED',error=type(exc).__name__+': '+str(exc))
                response=None
            except Exception as exc:
                ok=False;response=None;detail.update(failure_kind='LOCAL_CALL_ERROR',error=type(exc).__name__+': '+str(exc))
            detail.update(transport_ok=bool(ok),elapsed_s=time.monotonic()-started,
                          finished_steady_s=time.monotonic(),finished_at=datetime.now().astimezone().isoformat())
            self.events.append(detail);self.events[:]=self.events[-256:]
            if self.trace_sink:
                try:self.trace_sink(deepcopy(detail))
                except OSError as exc:detail['trace_error']=str(exc)
            return ok,response,detail

    def scene(self, read_attempts=2):
        attempts=[]
        for attempt in range(read_attempts):
            if attempt:time.sleep(.15)
            ok,scene,detail=self.request('scene/info',self.Empty(),self.Scene)
            attempts.append(detail)
            if ok and scene is not None:break
        if not ok or scene is None:
            raise SceneUnavailable('Scene readback unavailable; write outcome must be assessed separately',{'read_attempts':attempts})
        # The structural graph must be the actual production warehouse.
        if not any(m.name=='rack_a_north' for m in scene.model):
            raise SceneUnavailable('Expected warehouse A rack is absent',{'kind':'wrong_world'})
        if len({m.name for m in scene.model}) != len(scene.model):
            raise SceneUnavailable('Duplicate entity names; no mutation authorized',{'kind':'ambiguous_graph'})
        models={m.name:observed_model(m) for m in scene.model}
        # SceneInfo is a structural graph; moved-model positions are read from
        # the native pose stream, keyed by BOTH entity ID and model name.
        with self.pose_lock:poses=deepcopy(self.poses)
        for name,model in models.items():
            if name==FIXTURE or name.startswith(PREFIX):
                pose=poses.get(model['entity_id'])
                if not pose or pose['name']!=name or time.monotonic()-pose['received_steady_s']>.5:
                    raise SceneUnavailable('Current native model pose missing or stale',{'kind':'native_pose_unavailable'})
                model['scene_info_position']=model['position']
                model['position'],model['orientation']=pose['position'],pose['orientation']
                model['pose_readback_source']=f'/world/{WORLD}/pose/info'
                model['pose_sensor_stamp']=pose['sensor_stamp']
        return models

    def mutate(self, operation, name, xml=None, position=None):
        if name not in {FIXTURE,*LEGACY} | {PREFIX+b for b in CONFIG['catalog']}:
            raise ValueError('Entity is outside this adapter ownership')
        if not callable(self.guard) or self.guard() is not True:
            raise ValueError('Scene edit requires the live panel safety guard; no write sent')
        initial = self.scene()
        if operation == 'create':
            if name in initial:
                raise ValueError('Existing entity will not be overwritten')
            expected = expected_model(xml)
            if expected['name'] != name:
                raise ValueError('SDF identity mismatch')
            req = self.EntityFactory(); req.sdf = xml; req.allow_renaming = False
        elif operation in ('set_pose', 'remove') and (name.startswith(PREFIX) or operation=='remove' and name in LEGACY):
            if name not in initial:
                raise ValueError('Box not present')
            expected = {k:deepcopy(initial[name][k]) for k in ('name','entity_id','position','orientation','visuals')} if operation == 'set_pose' else None
            if operation == 'set_pose':
                expected['position'] = list(position)
                req = self.Pose(); req.name = name; req.id = initial[name]['entity_id']
                req.position.x, req.position.y, req.position.z = position
                req.orientation.w = 1
            else:
                req = self.Entity(); req.name = name; req.id = initial[name]['entity_id']; req.type = self.Entity.MODEL
        else:
            raise ValueError('Operation not allowed for this entity')
        if self.guard() is not True:
            raise ValueError('Scene safety changed before dispatch; no write sent')
        dispatched=time.monotonic()
        ok, response, detail = self.request(operation, req, self.Boolean)
        detail.update(entity=name, acknowledged=bool(ok and response is not None and response.data),
                      expected=expected, confirmed=False, readbacks=[])
        detail['update_barrier']=self.wait_mutation_update(name,expected,dispatched)
        for attempt in range(3):
            if attempt:
                time.sleep(.15)
            try:
                actual_scene = self.scene()
                actual = actual_scene.get(name)
                mismatch = differences(expected, actual) if expected is not None else ([] if actual is None else ['entity still present'])
                detail['readbacks'].append({'actual':actual, 'differences':mismatch})
                if not mismatch and detail['update_barrier']['confirmed']:
                    detail['confirmed'] = True
                    detail['operation_state']='OPERATION_CONFIRMED'
                    detail['confirmed_scene']=owned_scene(actual_scene)
                    break
            except Exception as exc:
                detail['readbacks'].append({'error':str(exc)})
        if not detail['confirmed']:
            detail['operation_state']='RESULT_UNKNOWN';detail['write_dispatched']=True
            raise SceneResultUnknown('World mutation unconfirmed; do not repeat the write',detail)
        return detail


class SlotScene:
    def __init__(self, transport, config=CONFIG):
        self.transport, self.config = transport, deepcopy(config)
        self.positions = slots(self.config)

    def state(self, scene=None):
        if scene is None:
            with edit_lock():return self.state(self.transport.scene())
        result = {'source':'private_scene_not_robot_observation', 'slots':{s:None for s in self.positions}, 'boxes':{}, 'appearances':{}}
        for box in self.config['catalog']:
            entity = scene.get(PREFIX+box)
            if entity is None:
                continue
            matches = [slot for slot, pose in self.positions.items()
                       if all(abs(a-b)<1e-5 for a,b in zip(pose,entity['position']))]
            if len(matches) != 1 or result['slots'][matches[0]] is not None:
                raise RuntimeError('Box outside its snap grid or overlapping; edits blocked')
            slot = matches[0]
            # A name alone is not enough: material and MAT child must match too.
            appearances=[key for key in APPEARANCE_COLORS if not differences(
                expected_model(box_xml(box,slot,self.config,appearance=key)), entity)]
            if len(appearances)!=1:
                raise RuntimeError('Box geometry or label identity changed; edits blocked')
            result['slots'][slot] = box; result['boxes'][box] = slot
            result['appearances'][box] = appearances[0]
        return result

    def apply(self, operation, box=None, target=None, appearance=None):
        with edit_lock():
            return self._apply(operation, box, target, appearance=appearance)

    def _apply(self, operation, box=None, target=None, scene=None, appearance=None):
        """Internal entry: the caller must hold edit_lock for the transaction."""
        if appearance is not None and (operation!='add' or appearance not in APPEARANCE_COLORS):
            raise ValueError('Appearance can only be selected on creation; no in-place recoloring')
        if operation == 'init':
            return self.transport.mutate('create', FIXTURE, xml=fixture_xml(self.config))
        if operation not in ('add','move','remove') or box not in self.config['catalog']:
            raise ValueError('Unknown operation or box')
        if operation != 'remove' and target not in self.positions:
            raise ValueError('Target is not a configured slot; no arbitrary poses allowed')
        scene = self.transport.scene() if scene is None else scene
        if FIXTURE not in scene or differences(expected_model(fixture_xml(self.config)),scene[FIXTURE]):
            raise RuntimeError('Fixed rack/LOC fixture missing or changed')
        state = self.state(scene)
        if operation == 'add' and box in state['boxes']:
            raise ValueError('Box already exists')
        if operation in ('move','remove') and box not in state['boxes']:
            raise ValueError('Box does not exist')
        if operation != 'remove' and state['slots'][target] is not None:
            raise ValueError('Target is occupied; no silent overwrite or overlap')
        if operation == 'add':
            return self.transport.mutate('create', PREFIX+box, xml=box_xml(box,target,self.config,appearance=appearance))
        if operation == 'move':
            return self.transport.mutate('set_pose', PREFIX+box, position=self.positions[target])
        return self.transport.mutate('remove', PREFIX+box)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['prepare','state','init','add','move','remove'])
    parser.add_argument('--box', choices=list(CONFIG['catalog']))
    parser.add_argument('--slot', choices=list(slots()))
    args = parser.parse_args()
    if args.command == 'prepare':
        print(json.dumps(prepare(),indent=2)); return
    transport = Transport(); editor = SlotScene(transport)
    result = editor.state() if args.command == 'state' else editor.apply(args.command,args.box,args.slot)
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
