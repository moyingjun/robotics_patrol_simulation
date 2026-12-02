#!/usr/bin/env python3
"""Loopback warehouse console: real telemetry, bounded task API and evidence."""
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import hashlib
import json
import marshal
import mimetypes
import os
from pathlib import Path
import shutil
import signal
import sys
import threading
import time
import urllib.parse
import urllib.request
import zipfile

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
import yaml

from panel_robot import RobotIO
from inspection_mission import Patrol, ROOT, now
from cabinet_runtime import CabinetController
from business_cycle import BusinessCycle
from slot_editor import WarehouseSlots
from slot_operations import SceneRequestError
from slot_scene import SceneUnavailable,SceneResultUnknown
import full_frame_qr
import slot_occupancy
import slot_editor as slot_editor_module

print('QR_RUNTIME_IMPORT '+json.dumps({
    'module_path':str(Path(full_frame_qr.__file__).resolve()),
    'module_file_sha256':hashlib.sha256(Path(full_frame_qr.__file__).read_bytes()).hexdigest(),
    'function_code_file':full_frame_qr.decode_full_frame.__code__.co_filename,
    'function_code_sha256':hashlib.sha256(marshal.dumps(full_frame_qr.decode_full_frame.__code__)).hexdigest(),
    'pid':os.getpid()},ensure_ascii=False),flush=True)

for visual_module, functions in ((slot_occupancy,('classify_occupancy','evaluate_inventory')),
                                 (slot_editor_module,('decode_slot_frame',))):
    print('VISION_RUNTIME_IMPORT '+json.dumps({
        'module_path':str(Path(visual_module.__file__).resolve()),
        'module_file_sha256':hashlib.sha256(Path(visual_module.__file__).read_bytes()).hexdigest(),
        'function_code_sha256':{name:hashlib.sha256(marshal.dumps(getattr(visual_module,name).__code__)).hexdigest() for name in functions},
        'geometry_profile':getattr(visual_module,'GEOMETRY_PROFILE',None),
        'pid':os.getpid()},ensure_ascii=False),flush=True)

WEB = ROOT / 'panel'
PORT = 8765
RUNNING = True
STOP_REASON = None
model_health = {'status': 'unknown'}
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
robot = RobotIO()
executor = MultiThreadedExecutor(num_threads=2)
executor.add_node(robot)
ros_thread = threading.Thread(target=executor.spin, daemon=True)
ros_thread.start()
patrol = Patrol(robot)
cabinet = CabinetController(robot, patrol)
patrol.cabinet_controller = cabinet
cycle = BusinessCycle(robot,patrol,cabinet)
patrol.cycle_controller = cycle
slot_editor = WarehouseSlots(robot, patrol, cabinet, cycle)
pose_trace = []
map_config = yaml.safe_load((ROOT / 'maps/warehouse.yaml').read_text())
raw_map = cv2.imread(str(ROOT / 'maps' / map_config['image']), cv2.IMREAD_GRAYSCALE)
if raw_map is None:
    raise RuntimeError('Saved occupancy map is unreadable')
registry = json.loads((ROOT / 'config/waypoints.json').read_text())


def refresh():
    global model_health
    next_model = 0
    while RUNNING:
        patrol.reconcile_manual()
        pose = robot.pose()
        if pose and pose['fresh']:
            if not pose_trace or np.hypot(pose['x']-pose_trace[-1][0], pose['y']-pose_trace[-1][1]) > .025:
                pose_trace.append((pose['x'], pose['y']))
                if len(pose_trace) > 3000:
                    del pose_trace[:1000]
        if time.monotonic() >= next_model:
            try:
                with urllib.request.urlopen('http://127.0.0.1:8766/health', timeout=1) as response:
                    model_health = json.load(response)
            except Exception:
                model_health = {'status': 'unavailable'}
            next_model = time.monotonic()+5
        time.sleep(.2)


threading.Thread(target=refresh, daemon=True).start()


def map_png():
    canvas = np.full((*raw_map.shape, 3), (191, 202, 208), np.uint8)
    canvas[raw_map > 245] = (248, 250, 250)
    canvas[raw_map < 80] = (64, 79, 91)
    scale = 3
    canvas = cv2.resize(canvas, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    def pixel(x, y):
        return (int((x-map_config['origin'][0])/map_config['resolution']*scale),
                int((raw_map.shape[0]-1-(y-map_config['origin'][1])/map_config['resolution'])*scale))
    trace = list(pose_trace)
    if len(trace) > 1:
        cv2.polylines(canvas, [np.array([pixel(x,y) for x,y in trace], np.int32)], False, (158, 151, 65), 2)
    for point, letter in zip(registry['patrol'], 'ABCH'):
        at = pixel(point['x'], point['y'])
        cv2.circle(canvas, at, 12, (133, 121, 6), -1)
        cv2.putText(canvas, letter, (at[0]-5, at[1]+5), cv2.FONT_HERSHEY_SIMPLEX, .45, (255,255,255), 1)
    pose = robot.pose()
    if pose:
        at = pixel(pose['x'], pose['y'])
        heading = (int(at[0]+25*np.cos(pose['yaw'])), int(at[1]-25*np.sin(pose['yaw'])))
        cv2.circle(canvas, at, 10, (40, 44, 217), -1)
        cv2.arrowedLine(canvas, at, heading, (40, 44, 217), 4, tipLength=.4)
    return cv2.imencode('.png', canvas)[1].tobytes()


def evidence_file(path):
    base = (ROOT / 'logs/missions').resolve()
    target = (base / path).resolve()
    if not target.is_relative_to(base) or not target.is_file() or target.suffix not in ('.png', '.json', '.jsonl', '.webm', '.log'):
        raise ValueError('证据路径不可用')
    return target


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt, *args):
        if args and str(args[0]).startswith(('POST', 'GET /api/archive')):
            print(now(), fmt % args, flush=True)

    def send(self, data, content_type='application/json; charset=utf-8', status=200):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        if self.close_connection:
            self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, path):
        total = path.stat().st_size
        first, last, status = 0, total-1, 200
        range_header = self.headers.get('Range')
        if range_header and range_header.startswith('bytes='):
            try:
                start, end = range_header[6:].split('-', 1)
                first = int(start) if start else 0
                last = min(int(end), total-1) if end else total-1
                if first < 0 or first > last:
                    raise ValueError()
                status = 206
            except ValueError:
                return self.send({'error': 'Invalid range'}, status=416)
        self.send_response(status)
        self.send_header('Content-Type', mimetypes.guess_type(path.name)[0] or 'application/octet-stream')
        self.send_header('Content-Length', str(last-first+1))
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Cache-Control', 'no-store')
        if status == 206:
            self.send_header('Content-Range', f'bytes {first}-{last}/{total}')
        self.end_headers()
        with path.open('rb') as source:
            source.seek(first)
            remaining = last-first+1
            while remaining:
                block = source.read(min(65536, remaining))
                if not block:
                    break
                self.wfile.write(block); remaining -= len(block)

    def do_GET(self):
        try:
            path = urllib.parse.urlparse(self.path).path
            if path == '/api/health':
                return self.send({'service':'warehouse_panel','pid':os.getpid(),
                    'run_id':os.environ.get('WAREHOUSE_CONSOLE_RUN_ID'),
                    'scope':'HTTP_PROCESS_ONLY_NOT_ROBOT_HEALTH'})
            if path in ('/', '/app.js', '/style.css', '/cabinet.js','/cycle.js','/slots.js','/slots.css'):
                return self.send_file(WEB / ('index.html' if path == '/' else path[1:]))
            if path == '/api/slots/state':
                return self.send(slot_editor.snapshot())
            if path.startswith('/slot-evidence/'):
                return self.send_file(slot_editor.evidence_file(urllib.parse.unquote(path[len('/slot-evidence/'):])) )
            if path == '/api/state':
                return self.send({**patrol.snapshot(), 'robot': robot.snapshot(), 'laya': model_health,
                    'manual_session': patrol.manual_session,
                    'places': [{'id': p['name'], 'label': p['label']} for p in registry['patrol']],
                    'storage_free_mb': round(shutil.disk_usage(ROOT).free/1024**2),
                    'timestamp': now(), 'model_role': 'advisory_only', 'logs_destination': 'local_archive'})
            if path == '/api/cabinet/state':
                return self.send(cabinet.snapshot())
            if path == '/api/cycle/state':
                return self.send(cycle.snapshot())
            if path == '/api/cycle/history':
                return self.send(cycle.history())
            if path == '/api/workorders/open':
                return self.send(cycle.open_work_orders())
            if path.startswith('/cycle-evidence/'):
                return self.send_file(cycle.evidence_file(urllib.parse.unquote(path[len('/cycle-evidence/'):])) )
            if path.startswith('/api/cycle/archive/'):
                directory = cycle.archive_directory(path.rsplit('/',1)[-1])
                import tempfile
                with tempfile.TemporaryFile() as temp:
                    with zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as archive:
                        for file in directory.rglob('*'):
                            if file.is_file() and file.resolve().is_relative_to(directory.resolve()):
                                archive.write(file,file.relative_to(directory))
                    length=temp.tell();temp.seek(0)
                    self.send_response(200)
                    self.send_header('Content-Type','application/zip')
                    self.send_header('Content-Disposition',f'attachment; filename="cycle_{directory.name}.zip"')
                    self.send_header('Content-Length',str(length));self.end_headers()
                    shutil.copyfileobj(temp,self.wfile)
                return
            if path == '/api/cabinet/history':
                results = []
                for file in sorted((ROOT/'logs/cabinet_rounds').glob('*/ledger.json'),reverse=True)[:30]:
                    saved = json.loads(file.read_text())
                    info = saved.get('round') or {}
                    results.append({key:info.get(key) for key in ('round_id','created_at','phase')} |
                                   {'observations_count':len(saved.get('observations',[]))})
                return self.send(results)
            if path.startswith('/cabinet-evidence/'):
                return self.send_file(cabinet.evidence_file(urllib.parse.unquote(path[len('/cabinet-evidence/'):])) )
            if path == '/api/map.png':
                return self.send(map_png(), 'image/png')
            if path == '/api/camera.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                while RUNNING:
                    data = robot.jpeg
                    if data:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
                        self.wfile.flush()
                    time.sleep(.2)
                return
            if path == '/api/history':
                files = sorted((ROOT / 'logs/missions').glob('*/result.json'), reverse=True)[:30]
                results = []
                for file in files:
                    row = json.loads(file.read_text())
                    results.append({key: row.get(key) for key in ('mission_id','state','started_at','finished_at','checkins','anomalies')})
                return self.send(results)
            if path.startswith('/evidence/'):
                return self.send_file(evidence_file(urllib.parse.unquote(path[len('/evidence/'):])) )
            if path.startswith('/api/archive/'):
                identity = path.rsplit('/',1)[-1]
                if not identity or any(c not in '0123456789_abcdef' for c in identity):
                    raise ValueError('无效任务编号')
                directory = (ROOT / 'logs/missions' / identity).resolve()
                if not directory.is_dir():
                    raise ValueError('任务归档不存在')
                import tempfile
                with tempfile.TemporaryFile() as temp:
                    with zipfile.ZipFile(temp, 'w', zipfile.ZIP_DEFLATED) as archive:
                        for file in directory.rglob('*'):
                            if file.is_file() and file.resolve().is_relative_to(directory):
                                archive.write(file, file.relative_to(directory))
                    length = temp.tell(); temp.seek(0)
                    self.send_response(200)
                    self.send_header('Content-Type','application/zip')
                    self.send_header('Content-Disposition',f'attachment; filename="patrol_{identity}.zip"')
                    self.send_header('Content-Length',str(length)); self.end_headers()
                    shutil.copyfileobj(temp, self.wfile)
                return
            self.send({'error':'Not found'}, status=404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except (SceneRequestError,SceneUnavailable,SceneResultUnknown) as exc:
            try:
                self.send({'error':str(exc),'operation_state':getattr(exc,'operation_state','RESULT_UNKNOWN'),
                    'detail':getattr(exc,'detail',{})},status=getattr(exc,'http_status',503))
            except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):pass
        except Exception as exc:
            self.send({'error':str(exc)}, status=400)

    def do_POST(self):
        # Early rejection can leave a request body unread. Close this connection
        # so those bytes cannot be parsed as a second HTTP request.
        self.close_connection = True
        try:
            if self.headers.get('Origin') not in (None, f'http://127.0.0.1:{PORT}', f'http://localhost:{PORT}'):
                return self.send({'error':'禁止跨站操作'}, status=403)
            if self.headers.get('Content-Type','').split(';')[0] != 'application/json':
                return self.send({'error':'需要 JSON 请求'}, status=415)
            size = int(self.headers.get('Content-Length','0'))
            if not 0 <= size <= 8192:
                raise ValueError('请求过大')
            body = json.loads(self.rfile.read(size) or b'{}')
            if not isinstance(body, dict):
                raise ValueError('请求必须为 JSON 对象')
            path = urllib.parse.urlparse(self.path).path
            if path == '/api/slots/action':
                return self.send(slot_editor.apply(body,operation_source={
                    'transport':'loopback_http_api','client_address':self.client_address[0],
                    'authenticated':False}))
            if slot_editor.busy and path not in ('/api/stop','/api/cycle/stop'):
                raise ValueError('正在编辑货位或保存相机证据，暂不接受其他控制命令')
            if slot_editor.enabled and path in ('/api/cycle/start','/api/cycle/resume','/api/cabinet/run','/api/cabinet/observe','/api/mission'):
                raise ValueError('A区已启用独立LOC/MAT箱体；旧WH/颜色面板巡检入口暂停，避免覆盖新场景。原导航Action不受修改。')
            if path == '/api/cycle/start':
                identity=cycle.start(body.get('scenario','mixed'),body.get('seed',42),
                                     body.get('rounds',1),body.get('interval_seconds',0),
                                     body.get('overrides'),body.get('occluded'))
                return self.send({'cycle_id':identity})
            if path == '/api/cycle/stop':
                cycle.stop();return self.send({'accepted':True})
            if path == '/api/cycle/resume':
                identity=cycle.resume(body.get('action'),body.get('note'))
                return self.send({'cycle_id':identity})
            if path == '/api/cabinet/run':
                identity = cabinet.run(body.get('cabinets'), body.get('return_home', True))
                return self.send({'mission_id':identity, 'round_id':cabinet.round['round_id']})
            if path == '/api/cabinet/observe':
                evidence = cabinet.observe(body.get('cabinet_id'))
                return self.send({'accepted':True, 'evidence':evidence})
            if path == '/api/mission':
                if not isinstance(body.get('occlusion_demo', False), bool):
                    raise ValueError('遮挡演练选项必须为布尔值')
                if shutil.disk_usage(ROOT).free < 512*1024**2:
                    raise ValueError('存储空间不足，未发送目标')
                identity = patrol.start(body.get('places'), body.get('occlusion_demo', False))
                return self.send({'mission_id':identity})
            if path == '/api/stop':
                slot_editor.cancel_current();cycle.stop();cabinet.stop(); patrol.stop(); return self.send({'state':patrol.current['state']})
            if path == '/api/review':
                patrol.review(body.get('action'), body.get('note','')); return self.send({'accepted':True})
            if path == '/api/takeover':
                cycle.cancel_for_takeover()
                patrol.takeover(); return self.send({'manual':True, 'session':patrol.manual_session})
            if path == '/api/release':
                patrol.release_manual(); return self.send({'manual':False})
            if path == '/api/manual':
                patrol.manual_velocity(body.get('linear'), body.get('angular'), body.get('session'), body.get('sequence'))
                return self.send({'accepted':True})
            self.send({'error':'Not found'}, status=404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except (SceneRequestError,SceneUnavailable,SceneResultUnknown) as exc:
            try:
                self.send({'error':str(exc),'operation_state':getattr(exc,'operation_state','RESULT_UNKNOWN'),
                    'detail':getattr(exc,'detail',{})},status=getattr(exc,'http_status',503))
            except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):pass
        except Exception as exc:
            try:
                self.send({'error':str(exc)}, status=409)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass


server = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
server.daemon_threads = True
(ROOT / 'logs/current_panel.pid').write_text(str(os.getpid()))
print('CONSOLE http://127.0.0.1:8765 | real ROS telemetry | local evidence only', flush=True)
def stop_handler(signum, frame):
    global STOP_REASON
    STOP_REASON=signal.Signals(signum).name
    print('PANEL_STOP_REQUEST '+STOP_REASON,flush=True)
    raise KeyboardInterrupt()
signal.signal(signal.SIGINT, stop_handler)
signal.signal(signal.SIGTERM, stop_handler)
try:
    server.serve_forever(poll_interval=.2)
except KeyboardInterrupt:
    if STOP_REASON is None:STOP_REASON='KeyboardInterrupt'
finally:
    RUNNING = False
    pending_exception=sys.exc_info()[1]
    exit_record={'pid':os.getpid(),'run_id':os.environ.get('WAREHOUSE_CONSOLE_RUN_ID'),
        'reason':STOP_REASON or ('unhandled_exception' if pending_exception else 'serve_forever_returned'),
        'exception':repr(pending_exception) if pending_exception else None,
        'shutdown_at':datetime.now().astimezone().isoformat(),'cleanup':'STARTED'}
    try:
        slot_editor.cancel_current()
        cycle.cancel_for_takeover()
        cabinet.stop()
        patrol.shutdown()
        server.server_close()
        executor.shutdown(timeout_sec=2)
        robot.destroy_node()
        rclpy.shutdown()
        exit_record['cleanup']='COMPLETED'
    except BaseException as exc:
        exit_record.update(cleanup='FAILED',cleanup_error=repr(exc));raise
    finally:
        target=ROOT/'logs/panel_exit.json';temporary=target.with_suffix('.tmp')
        temporary.write_text(json.dumps(exit_record,ensure_ascii=False,indent=2)+'\n')
        temporary.replace(target)
        print('PANEL_EXIT '+json.dumps(exit_record,ensure_ascii=False),flush=True)
