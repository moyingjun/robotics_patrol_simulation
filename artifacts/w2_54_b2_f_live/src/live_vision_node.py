#!/usr/bin/env python3
"""W2.54-B2-F — ROS 2 real-time vision node.

Subscribes /inspection/camera/image with SensorDataQoS (BEST_EFFORT), looks up
map -> base_footprint at *the image timestamp* (never at arrival time), converts the
map pose to the Gazebo world frame (map = world + (7.2, 4.6)) and runs the B2-A/B/E
detection + slot-assignment chain from b2f_pipeline.LivePipeline.

Outputs per processed frame:
  * runs/<run>/records.jsonl     full record (pose, tf, markers, detections, ROIs)
  * runs/<run>/frames/*.jpg      annotated frame
  * std_msgs/String JSON         topic /perception/b2f/live (default)
  * HTTP :8798                   /live page, /stream.mjpg, /status.json, /latest.jpg
  * runs/<run>/summary.json      counters, TF success rate, latency percentiles

The node never reads scene ground truth.  GT is used only by score_live.py afterwards.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import signal
import sys
import threading
import time
import traceback
from collections import Counter, defaultdict
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String

from b2f_pipeline import LivePipeline, MAP_OFFSET, robot_pose_from_map


# --------------------------------------------------------------------------- page --
PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>W2.54-B2-F · LIVE vision</title>
<style>
:root{color-scheme:dark}
body{background:#0e1116;color:#e6e9ef;font:13px/1.45 ui-monospace,SFMono-Regular,Consolas,monospace;margin:0}
header{display:flex;gap:18px;align-items:baseline;padding:10px 16px;background:#161a22;border-bottom:1px solid #232a36}
h1{font-size:14px;margin:0;letter-spacing:.03em}
#meta{color:#8d98a8}
main{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:12px;padding:12px}
img{width:100%;border:1px solid #273040;border-radius:6px;background:#000;display:block}
#side{max-height:calc(100vh - 76px);overflow:auto}
@media (max-width: 1100px){
  main{grid-template-columns:1fr;padding:8px}
  #side{max-height:none}
  header{flex-wrap:wrap;gap:4px 14px;padding:8px 10px}
  #meta{font-size:11.5px}
  h2{margin:10px 0 4px}
}
h2{font-size:11px;color:#8d98a8;text-transform:uppercase;letter-spacing:.08em;margin:14px 0 5px}
table{width:100%;border-collapse:collapse;font-size:12px}
th,td{padding:3px 5px;border-bottom:1px solid #1f2530;text-align:left;white-space:nowrap}
th{color:#7f8a9a;font-weight:600}
.ok{color:#4ade80}.unk{color:#fbbf24}.bad{color:#f87171}.dim{color:#6b7686}
tr.slot td:first-child{color:#7dd3fc}
</style></head><body>
<header><h1>W2.54-B2-F · LIVE vision</h1><span id="meta">connecting…</span></header>
<main><div><img id="vid" src="/stream.mjpg" alt="live stream"></div>
<div id="side">
 <h2>frame</h2><div id="frame" class="dim">no frame yet</div>
 <h2>detections → slot</h2><div id="dets" class="dim">—</div>
 <h2>markers</h2><div id="markers" class="dim">—</div>
 <h2>slot volumes</h2><div id="rois" class="dim">—</div>
 <h2>counters</h2><div id="counters" class="dim">—</div>
</div></main>
<script>
const F = (v, n=2) => (v === null || v === undefined) ? '—' : Number(v).toFixed(n);
function table(rows, head){
  if(!rows || !rows.length) return '<span class="dim">none</span>';
  let h='<table><tr>'+head.map(x=>'<th>'+x+'</th>').join('')+'</tr>';
  for(const r of rows) h+='<tr>'+r.map(c=>'<td>'+c+'</td>').join('')+'</tr>';
  return h+'</table>';
}
async function tick(){
  try{
    const r = await fetch('/status.json', {cache:'no-store'});
    const s = await r.json();
    document.getElementById('meta').textContent =
      `run ${s.run_id||'—'} · ${s.frames.processed}/${s.frames.received} frames · ` +
      `${F(s.rates.proc_fps,1)} Hz · TF ok ${F((s.tf.success_rate||0)*100,1)}% · ${s.topic}`;
    const fr = s.last || {};
    document.getElementById('frame').innerHTML = fr.seq === undefined ? 'no frame yet' :
      `seq ${fr.seq} · sim ${F(fr.sim_stamp,3)} s · pose <b>${fr.pose_source}</b>` +
      (fr.refine_rms_px !== null && fr.refine_rms_px !== undefined ? ` rms ${F(fr.refine_rms_px)}px` : '') +
      `<br>robot world (${F(fr.robot_world?.x)}, ${F(fr.robot_world?.y)}, ${F(fr.robot_world?.yaw,3)})` +
      `<br>proc ${F(fr.proc_ms,1)} ms · e2e(sim) ${F(fr.e2e_sim_s,3)} s` +
      (fr.refine_rejected && fr.refine_rejected.length ? `<br><span class="bad">refine rejected: ${fr.refine_rejected.join(', ')}</span>` : '');
    document.getElementById('dets').innerHTML = table((fr.detections||[]).map(d=>[
      'd'+d.index, d.slot_id ? '<span class="ok">'+d.slot_id+'</span>' : '<span class="unk">UNKNOWN</span>',
      F(d.distance_m,2)+' m', F(d.score,2), d.slot_id ? '' : `<span class="bad">${d.reason||''}</span>`
    ]), ['#','slot','dist','score','reason']);
    document.getElementById('markers').innerHTML = table((fr.markers||[]).map(m=>[
      '#'+m.marker_id, F(m.side_px,0)+' px'
    ]), ['id','side']);
    document.getElementById('rois').innerHTML = table((fr.slots||[]).map(x=>[
      `<span class="${x.visible?'ok':'dim'}">${x.slot_id}</span>`,
      F(x.distance_m,2)+' m', x.visible?'visible':'occluded', Math.round(x.area_px)+' px²'
    ]), ['slot','dist','view','roi']);
    const c = s.counters || {};
    document.getElementById('counters').innerHTML =
      `dets ${c.det_total||0} · assigned ${c.det_assigned||0} · unknown ${c.det_unknown||0}` +
      `<br>frames with detection ${c.frames_with_det||0} · tf fail ${s.frames.tf_failed||0}` +
      `<br>unknown reasons: ${Object.entries(c.unknown_reasons||{}).map(([k,v])=>k+'='+v).join(', ')||'—'}`;
  }catch(e){ document.getElementById('meta').textContent = 'status unreachable'; }
  setTimeout(tick, 500);
}
tick();
</script></body></html>"""


class StreamState:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None
        self.seq = 0
        self.status = {}

    def publish(self, jpeg, status):
        with self.lock:
            if jpeg is not None:          # a TF-failed frame must not blank the stream
                self.jpeg = jpeg
                self.seq += 1
            self.status = status

    def snapshot(self):
        with self.lock:
            return self.seq, self.jpeg, dict(self.status)


def make_handler(state, stop_event):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            return

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                self._send(200, 'text/html; charset=utf-8', PAGE.encode('utf-8'))
            elif path == '/status.json':
                seq, jpeg, st = state.snapshot()
                self._send(200, 'application/json; charset=utf-8',
                           json.dumps(st, ensure_ascii=False).encode('utf-8'))
            elif path == '/latest.jpg':
                seq, jpeg, st = state.snapshot()
                if jpeg is None:
                    self._send(404, 'text/plain', b'no frame yet')
                else:
                    self._send(200, 'image/jpeg', jpeg)
            elif path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                last = -1
                try:
                    while not stop_event.is_set():
                        seq, jpeg, st = state.snapshot()
                        if jpeg is not None and seq != last:
                            last = seq
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                             b'Content-Length: ' + str(len(jpeg)).encode() +
                                             b'\r\n\r\n')
                            self.wfile.write(jpeg)
                            self.wfile.write(b'\r\n')
                            self.wfile.flush()
                        else:
                            time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self._send(404, 'text/plain', b'not found')
    return Handler


# --------------------------------------------------------------------------- node --
class LiveVisionNode(Node):
    def __init__(self, args, pipeline, state, stop_event):
        super().__init__('b2f_live_vision', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.pipeline = pipeline
        self.state = state
        self.stop_event = stop_event
        self.min_interval = args.min_interval
        self.tf_timeout = args.tf_timeout

        self.run_dir = Path(args.out)
        self.frames_dir = self.run_dir / 'frames'
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.records_path = self.run_dir / 'records.jsonl'
        self.records_fh = open(self.records_path, 'a', encoding='utf-8')

        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=20.0))
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(String, args.pub_topic, 10)
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)

        self.stats = Counter({
            'frames_received': 0, 'frames_processed': 0,
            'dropped_by_rate': 0, 'dropped_stale': 0,
            'tf_failed': 0, 'bad_encoding': 0, 'process_errors': 0,
            'det_total': 0, 'det_assigned': 0, 'det_unknown': 0,
            'frames_with_det': 0, 'frames_with_assigned': 0,
            'pose_tf': 0, 'pose_refined_aruco': 0, 'refine_rejected_frames': 0,
        })
        self.unknown_reasons = Counter()
        self.marker_ids = Counter()
        self.slot_stats = defaultdict(lambda: {'frames_visible': 0, 'frames_with_det': 0,
                                               'det_hits': 0, 'roi_area_px': []})
        self.timing = []
        self.last_record = None
        self.seq = 0
        self._last_enqueue = 0.0
        self._lock = threading.Lock()
        self._q: queue.Queue = queue.Queue(maxsize=1)
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        self.start_wall = time.time()
        self.start_iso = datetime.now(timezone.utc).isoformat(timespec='seconds')
        self.get_logger().info(f'b2f live vision: topic={args.topic} out={self.run_dir} '
                               f'port={args.port} min_interval={self.min_interval}s')

    # ------------------------------------------------------------- receive --
    def on_image(self, m):
        now = time.monotonic()
        item = (m, time.time())
        with self._lock:
            if now - self._last_enqueue < self.min_interval:
                self.stats['dropped_by_rate'] += 1
                return
            self._last_enqueue = now
        self.stats['frames_received'] += 1
        while True:
            try:
                self._q.put_nowait(item)
                break
            except queue.Full:
                try:
                    self._q.get_nowait()
                    self.stats['dropped_stale'] += 1
                except queue.Empty:
                    pass

    # -------------------------------------------------------------- worker --
    def _worker_loop(self):
        while not self.stop_event.is_set():
            try:
                m, recv_wall = self._q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self._process(m, recv_wall)
            except Exception as e:  # keep the node alive, count the failure
                self.stats['process_errors'] += 1
                self.get_logger().error(f'process failed: {type(e).__name__}: {e}')
                self.get_logger().debug(traceback.format_exc())

    def _sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _decode(self, m):
        buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
        h, w, step = m.height, m.width, m.step
        if step == w * 3:
            arr = buf.reshape(h, w, 3)
        else:
            arr = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        enc = (m.encoding or '').lower()
        if enc == 'rgb8':
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if enc == 'bgr8':
            return arr.copy()
        raise ValueError(f'unsupported encoding {m.encoding!r}')

    def _process(self, m, recv_wall):
        t_wall0 = time.time()
        t_perf0 = time.perf_counter()
        stamp_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        sim_recv = self._sim_now()
        self.seq += 1
        seq = self.seq
        rec = {
            'schema': 'w254.b2f.live.frame.v1',
            'seq': seq,
            'sim_stamp': round(stamp_s, 4),
            'sim_recv': round(sim_recv, 4),
            'frame': m.header.frame_id,
            'encoding': m.encoding,
            'size': [m.width, m.height],
        }

        # --- TF at the IMAGE timestamp, never at arrival time ----------------
        tf_ok = False
        tf_info = {'parent': 'map', 'child': 'base_footprint', 'ok': False}
        t_tf0 = time.perf_counter()
        try:
            if stamp_s <= 0.0:
                # rclpy/tf2 treats a zero time as "latest"; that would silently turn
                # this into an arrival-time pose.  Refuse instead.
                raise ValueError('image stamp is zero; refusing latest-TF fallback')
            tr = self.tf_buf.lookup_transform(
                'map', 'base_footprint', Time.from_msg(m.header.stamp),
                Duration(seconds=self.tf_timeout))
            p, q = tr.transform.translation, tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            tf_info.update({
                'ok': True, 'map': {'x': round(p.x, 4), 'y': round(p.y, 4), 'z': round(p.z, 4),
                                    'yaw': round(yaw, 5)},
                'lookup_ms': round((time.perf_counter() - t_tf0) * 1000, 2),
            })
            tf_ok = True
        except Exception as e:
            tf_info['error'] = f'{type(e).__name__}: {e}'
            tf_info['lookup_ms'] = round((time.perf_counter() - t_tf0) * 1000, 2)
        tf_info['latest_age_s'] = None
        try:
            latest = self.tf_buf.get_latest_common_time('map', 'base_footprint')
            if latest.nanoseconds > 0:
                tf_info['latest_age_s'] = round(sim_recv - latest.nanoseconds / 1e9, 4)
        except Exception:
            pass
        rec['tf'] = tf_info

        if not tf_ok:
            self.stats['tf_failed'] += 1
            rec['pose'] = None
            rec['counts'] = {'detections': 0, 'assigned': 0, 'unknown': 0, 'markers': 0}
            rec['timing'] = {'proc_wall_ms': round((time.time() - t_wall0) * 1000, 2),
                             'e2e_sim_s': None}
            self._write_record(rec)
            self._publish_status(rec)
            return

        # --- image + live pipeline -------------------------------------------
        try:
            bgr = self._decode(m)
        except Exception as e:
            self.stats['bad_encoding'] += 1
            rec['error'] = f'decode: {type(e).__name__}: {e}'
            self._write_record(rec)
            return

        world = robot_pose_from_map(tf_info['map']['x'], tf_info['map']['y'],
                                    tf_info['map']['yaw'])
        result, cam = self.pipeline.process(bgr, world)
        sim_after = self._sim_now()
        proc_wall = time.time() - t_wall0
        e2e_sim = sim_after - stamp_s

        rec.update({
            'pose': result['pose'],
            'quality': result['quality'],
            'markers': result['markers'],
            'detections': result['detections'],
            'slot_rois': result['slot_rois'],
            'slot_visibility': result['slot_visibility'],
            'counts': result['counts'],
            'timing': {
                **result['timings_ms'],
                'tf_lookup_ms': tf_info['lookup_ms'],
                'proc_wall_ms': round(proc_wall * 1000, 2),
                'e2e_sim_s': round(e2e_sim, 4),
                'queue_sim_s': round(sim_recv - stamp_s, 4),
                'recv_wall': round(recv_wall, 3),
            },
        })

        # --- annotated frame + side effects ----------------------------------
        hud = [
            f"B2-F LIVE seq={seq} sim={stamp_s:.3f}s pose={result['pose']['source']}"
            + (f" rms={result['pose']['refinement']['rms_px']}px"
               if result['pose']['refinement'] and
               result['pose']['refinement'].get('rms_px') is not None else '')
            + f" tf={tf_info['lookup_ms']:.1f}ms",
            f"dets={result['counts']['detections']} assigned={result['counts']['assigned']}"
            f" unknown={result['counts']['unknown']} markers={result['counts']['markers']}"
            f" proc={proc_wall * 1000:.0f}ms e2e_sim={e2e_sim:.3f}s",
        ]
        annotated = LivePipeline.draw(bgr, result, hud)
        ok, enc = cv2.imencode('.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, 85])
        jpeg = enc.tobytes() if ok else None
        if jpeg:
            cv2.imwrite(str(self.frames_dir / f'{seq:06d}.jpg'), annotated)
        if seq == 1:
            cv2.imwrite(str(self.frames_dir / 'first_raw.jpg'), bgr)

        self._accumulate(result, proc_wall, e2e_sim)
        self._write_record(rec)
        self.stats['frames_processed'] += 1     # counted before publish: shutdown-safe
        self._publish_status(rec, jpeg)

        if rclpy.ok() and not self.stop_event.is_set():   # context may be gone on shutdown
            msg = String()
            msg.data = json.dumps(self._trim(rec), ensure_ascii=False)
            try:
                self.pub.publish(msg)
            except Exception:
                pass

        t_perf = time.perf_counter() - t_perf0
        if seq % 10 == 0:
            self.get_logger().info(
                f"seq={seq} dets={result['counts']['detections']} "
                f"assigned={result['counts']['assigned']} tf_fail={self.stats['tf_failed']} "
                f"proc={t_perf * 1000:.0f}ms e2e_sim={e2e_sim:.3f}s")

    # ------------------------------------------------------------- helpers --
    def _write_record(self, rec):
        self.last_record = rec
        self.records_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.records_fh.flush()

    def _accumulate(self, result, proc_wall, e2e_sim):
        dets = result['detections']
        self.stats['det_total'] += len(dets)
        assigned = [d for d in dets if d['slot_id']]
        self.stats['det_assigned'] += len(assigned)
        self.stats['det_unknown'] += len(dets) - len(assigned)
        if dets:
            self.stats['frames_with_det'] += 1
        if assigned:
            self.stats['frames_with_assigned'] += 1
        for d in dets:
            if not d['slot_id']:
                reason = (d.get('mapping') or {}).get('reason', 'unknown')
                self.unknown_reasons[reason] += 1
        for mk in result['markers']:
            self.marker_ids[mk['marker_id']] += 1
        src = result['pose']['source']
        key = 'pose_refined_aruco' if src == 'refined_aruco' else 'pose_tf'
        self.stats[key] += 1
        if result['pose'].get('refine_rejected'):
            self.stats['refine_rejected_frames'] += 1
        hit_slots = {d['slot_id'] for d in assigned}
        for sid, v in result['slot_visibility'].items():
            st = self.slot_stats[sid]
            if v['visible']:
                st['frames_visible'] += 1
            roi = result['slot_rois'].get(sid)
            if roi:
                st['roi_area_px'].append(roi['area_px'])
            if sid in hit_slots:
                st['frames_with_det'] += 1
                st['det_hits'] += sum(1 for d in assigned if d['slot_id'] == sid)
        self.timing.append({'proc_wall_ms': proc_wall * 1000,
                            'e2e_sim_ms': e2e_sim * 1000})

    @staticmethod
    def _trim(rec):
        out = {k: rec[k] for k in ('schema', 'seq', 'sim_stamp', 'sim_recv', 'tf', 'pose',
                                   'counts', 'timing', 'quality') if k in rec}
        out['markers'] = rec.get('markers', [])
        out['detections'] = [{
            'index': d['index'], 'bbox': d['bbox'], 'score': d['score'],
            'slot_id': d['slot_id'], 'distance_m': d['distance_m'],
            'reason': (d.get('mapping') or {}).get('reason'),
        } for d in rec.get('detections', [])]
        out['slots'] = [{
            'slot_id': sid, 'distance_m': roi['distance_m'], 'area_px': roi['area_px'],
            'visible': rec.get('slot_visibility', {}).get(sid, {}).get('visible', False),
        } for sid, roi in rec.get('slot_rois', {}).items()]
        return out

    def _status(self):
        elapsed = max(1e-6, time.time() - self.start_wall)
        attempts = self.stats['frames_processed'] + self.stats['tf_failed']
        last = None
        if self.last_record and self.last_record.get('pose'):
            r = self.last_record
            last = {
                'seq': r['seq'], 'sim_stamp': r['sim_stamp'],
                'robot_world': r['pose']['robot_world'], 'pose_source': r['pose']['source'],
                'refine_rms_px': ((r['pose'].get('refinement') or {}).get('rms_px')),
                'refine_rejected': r['pose'].get('refine_rejected') or [],
                'proc_ms': r['timing']['proc_wall_ms'], 'e2e_sim_s': r['timing']['e2e_sim_s'],
                'detections': [{'index': d['index'], 'slot_id': d['slot_id'],
                                'distance_m': d['distance_m'], 'score': d['score'],
                                'reason': (d.get('mapping') or {}).get('reason')}
                               for d in r['detections']],
                'markers': [{'marker_id': m['marker_id'], 'side_px': m['side_px']}
                            for m in r['markers']],
                'slots': [{'slot_id': sid, 'distance_m': roi['distance_m'],
                           'area_px': roi['area_px'],
                           'visible': r.get('slot_visibility', {}).get(sid, {}).get('visible', False)}
                          for sid, roi in r['slot_rois'].items()],
            }
        return {
            'schema': 'w254.b2f.live.status.v1',
            'run_id': self.run_dir.name,
            'topic': self.args.topic,
            'running': not self.stop_event.is_set(),
            'frames': {'received': self.stats['frames_received'],
                       'processed': self.stats['frames_processed'],
                       'tf_failed': self.stats['tf_failed'],
                       'dropped_by_rate': self.stats['dropped_by_rate'],
                       'dropped_stale': self.stats['dropped_stale'],
                       'process_errors': self.stats['process_errors']},
            'rates': {'proc_fps': round(self.stats['frames_processed'] / elapsed, 2)},
            'tf': {'success_rate': round(self.stats['frames_processed'] / attempts, 4)
                   if attempts else None},
            'counters': {'det_total': self.stats['det_total'],
                         'det_assigned': self.stats['det_assigned'],
                         'det_unknown': self.stats['det_unknown'],
                         'frames_with_det': self.stats['frames_with_det'],
                         'unknown_reasons': dict(self.unknown_reasons)},
            'last': last,
        }

    def _publish_status(self, rec, jpeg=None):
        self.state.publish(jpeg, self._status())

    # ------------------------------------------------------------- shutdown --
    def finish(self):
        self.stop_event.set()
        self._worker.join(timeout=2.0)
        self.records_fh.close()
        summary = self._summary()
        (self.run_dir / 'summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        return summary

    def _summary(self):
        def pct(vals, p):
            if not vals:
                return None
            a = sorted(vals)
            k = min(len(a) - 1, max(0, int(round((p / 100.0) * (len(a) - 1)))))
            return round(a[k], 2)
        proc = [t['proc_wall_ms'] for t in self.timing]
        e2e = [t['e2e_sim_ms'] for t in self.timing]
        attempts = self.stats['frames_processed'] + self.stats['tf_failed']
        elapsed = max(1e-6, time.time() - self.start_wall)
        slots = {}
        for sid, st in sorted(self.slot_stats.items()):
            areas = st['roi_area_px']
            slots[sid] = {
                'frames_visible': st['frames_visible'],
                'frames_with_det': st['frames_with_det'],
                'det_hits': st['det_hits'],
                'roi_area_px_mean': round(sum(areas) / len(areas), 1) if areas else None,
            }
        return {
            'schema': 'w254.b2f.live.summary.v1',
            'run_id': self.run_dir.name,
            'started_at': self.start_iso,
            'ended_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'duration_wall_s': round(elapsed, 2),
            'frames': dict(self.stats),
            'rates': {'proc_fps': round(self.stats['frames_processed'] / elapsed, 3)},
            'tf': {
                'attempts': attempts,
                'ok': self.stats['frames_processed'],
                'failed': self.stats['tf_failed'],
                'success_rate': round(self.stats['frames_processed'] / attempts, 4)
                if attempts else None,
            },
            'timing_ms': {'proc_mean': round(sum(proc) / len(proc), 2) if proc else None,
                          'proc_p50': pct(proc, 50), 'proc_p95': pct(proc, 95),
                          'proc_max': round(max(proc), 2) if proc else None,
                          'e2e_sim_p50': pct(e2e, 50), 'e2e_sim_p95': pct(e2e, 95),
                          'e2e_sim_max': round(max(e2e), 2) if e2e else None},
            'pose_sources': {'tf': self.stats['pose_tf'],
                             'refined_aruco': self.stats['pose_refined_aruco'],
                             'refine_rejected_frames': self.stats['refine_rejected_frames']},
            'unknown_reasons': dict(self.unknown_reasons),
            'marker_ids': {str(k): v for k, v in sorted(self.marker_ids.items())},
            'slots': slots,
            'config': {
                'topic': self.args.topic, 'min_interval_s': self.min_interval,
                'tf_timeout_s': self.tf_timeout, 'refine': self.pipeline.refine_enabled,
                'params': str(self.pipeline.params.get('version')),
            },
        }


# --------------------------------------------------------------------------- main --
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, help='run directory')
    ap.add_argument('--topic', default='/inspection/camera/image')
    ap.add_argument('--pub-topic', default='/perception/b2f/live')
    ap.add_argument('--port', type=int, default=8798)
    ap.add_argument('--min-interval', type=float, default=0.25,
                    help='minimum wall seconds between processed frames (default 4 Hz)')
    ap.add_argument('--tf-timeout', type=float, default=0.3)
    ap.add_argument('--no-refine', action='store_true')
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'config.json').write_text(json.dumps({
        'argv': sys.argv,
        'started_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'map_offset': MAP_OFFSET,
    }, ensure_ascii=False, indent=2), encoding='utf-8')

    pipeline = LivePipeline(refine=not args.no_refine)
    state = StreamState()
    stop_event = threading.Event()
    httpd = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(state, stop_event))
    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()

    def on_sigint(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    rclpy.init()
    node = LiveVisionNode(args, pipeline, state, stop_event)
    try:
        while rclpy.ok() and not stop_event.is_set():
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
            except KeyboardInterrupt:
                raise
            except Exception as e:      # a callback bug must not kill the live stream
                node.get_logger().error(f'spin error: {type(e).__name__}: {e}')
                time.sleep(0.05)
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        summary = node.finish()
        state.status = {**summary, 'running': False}
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        httpd.shutdown()
        httpd.server_close()
    print(json.dumps({'run_id': summary['run_id'],
                      'frames': summary['frames'],
                      'tf': summary['tf'],
                      'timing_ms': summary['timing_ms']}, ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
