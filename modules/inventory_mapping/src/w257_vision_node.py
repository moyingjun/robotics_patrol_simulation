#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 live perception node (16 slots, two rack rows facing each other).

Adapted from W2.55's w255_vision_node.py with only these changes:
  * the scene comes from w257_scene.SceneW257 (resolved, rotation-aware);
  * topic /perception/w257/live, HTTP port 8799, record schema w257.live.frame.v1;
  * HUD text says W2.57.

Everything else is the proven W2.55/B2-F chain, unchanged:
  * B2-F LivePipeline.detect_markers / refine_gated (inverted-ArUco local params)
  * B2-A geom_rect detector, B2-B refine_pose/ray helpers, B2-E slot ROIs
  * pose = map->base_footprint at the IMAGE stamp, converted with the map offset;
  * only slots whose ROI lies fully in frame (and <= 4.6 m) are decidable;
  * markers are attributed to the slot they are OBSERVED in; the identity table
    only says what a marker is.  No ground truth is read anywhere in this file.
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

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ART = W257.parent

for _p in (HERE,
           ART / 'vision_live_tools' / 'src',
           ART / 'vision_integration' / 'src',
           ART / 'vision_regions' / 'tools',
           ART / 'opencv_pipeline' / 'src',
           ART / 'vision_pipeline' / 'vision'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cv2.aruco as aruco                    # noqa: E402
import b2e_core as core                      # noqa: E402
import detector as b2a                       # noqa: E402
import b2f_pipeline as b2f                   # noqa: E402
from b2f_pipeline import LivePipeline        # noqa: E402
from perception import detect_markers as w250_detect_markers  # noqa: E402
import w257_scene as W                       # noqa: E402


def w257_aruco_params():
    """B2-F's detector parameters plus inverted-polarity decoding.

    Measured in W2.55 (diag_marker_render, run w255_20261120_141032_49137): the
    rendered tags come out with inverted polarity under this ogre2 build; the
    inverted pass decodes every one of them.  W2.57 keeps both passes enabled.
    """
    p = aruco.DetectorParameters_create()
    p.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    for attr in ('detectInvertedMarker', 'markerInverted'):
        if hasattr(p, attr):
            setattr(p, attr, True)
    return p


class LivePipelineW257(LivePipeline):
    """B2-F's pipeline with one local detector-parameter override."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.w257_params = w257_aruco_params()

    def detect_markers(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        out = []
        for d in w250_detect_markers(gray, params=self.w257_params):
            if d['side_px'] < b2f.MIN_MARKER_SIDE_PX:
                continue
            out.append({
                'marker_id': int(d['id']),
                'side_px': round(float(d['side_px']), 2),
                'center_px': [round(float(v), 1) for v in d['center_px']],
                'corners_px': [[round(float(x), 2), round(float(y), 2)]
                               for x, y in np.asarray(d['corners_px']).reshape(4, 2)],
            })
        return out


def draw_w257(bgr, result, hud_lines=()):
    img = bgr.copy()
    h, w = img.shape[:2]
    rois = result['slot_rois']
    dec = result.get('decidable_slots', {})
    for sid, roi in rois.items():
        if roi['area_px'] < 250:
            continue
        poly = np.asarray(roi['poly_px'], np.int32)
        color = (40, 160, 200) if dec.get(sid) else (90, 90, 90)
        cv2.polylines(img, [poly], True, color, 1, cv2.LINE_AA)
        if roi['area_px'] >= 900:
            cx, cy = poly.mean(axis=0)
            tag = f"{sid} {roi['distance_m']:.1f}m" + ('' if dec.get(sid) else ' edge')
            cv2.putText(img, tag, (int(cx) - 40, int(cy) + 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.36, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, tag, (int(cx) - 40, int(cy) + 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.36, color, 1, cv2.LINE_AA)
    for d in result['detections']:
        x1, y1, x2, y2 = (int(round(v)) for v in d['bbox'])
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w - 1, x2), min(h - 1, y2)
        assigned = bool(d['slot_id'])
        colour = (40, 220, 40) if assigned else (30, 170, 255)
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 240, 255), 2, cv2.LINE_AA)
        if assigned and d['slot_id'] in rois:
            cv2.polylines(img, [np.asarray(rois[d['slot_id']]['poly_px'], np.int32)],
                          True, colour, 2, cv2.LINE_AA)
        label = f"d{d['index']}->{d['slot_id'] or 'UNKNOWN'}"
        ty = max(44, y1 - 6)
        cv2.putText(img, label, (x1 + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, label, (x1 + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                    colour, 1, cv2.LINE_AA)
    for m in result['markers']:
        cx, cy = int(m['center_px'][0]), int(m['center_px'][1])
        cv2.circle(img, (cx, cy), 3, (255, 60, 255), -1, cv2.LINE_AA)
        kind = {'bin': 'B', 'placard': 'P'}.get(m.get('kind'), '?')
        cv2.putText(img, f"{kind}{m['marker_id']}", (cx + 5, cy - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 60, 255), 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (w, 22), (24, 24, 24), -1)
    for i, line in enumerate(hud_lines[:2]):
        cv2.putText(img, line, (8, 15 + i * 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (235, 235, 235), 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, h - 20), (w, h), (24, 24, 24), -1)
    cv2.putText(img, "cyan=decidable slot ROI grey=edge/other rack green=assigned "
                     "yellow=detection magenta=marker (B=bin P=placard)",
                (8, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (210, 210, 210), 1, cv2.LINE_AA)
    return img


class Vision256(Node):
    def __init__(self, args):
        super().__init__('w257_vision', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.run_dir = Path(args.out)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        (self.run_dir / 'frames').mkdir(exist_ok=True)
        self.frames_dir = self.run_dir / 'frames'
        self.scene = W.SceneW257(origin=tuple(args.origin),
                                 occluder_scenario=getattr(args, 'scenario', None))
        self.core = W.CoreW257(core)
        self.pipeline = LivePipelineW257(refine=not args.no_refine)
        self.pipeline.scene = self.scene      # swap the scene, keep B2-F's maths
        self.map_offset = (args.map_offset_x, args.map_offset_y)
        self.stop_event = threading.Event()
        self.seq = 0
        self.lock = threading.Lock()
        self.last = None
        self.last_jpeg = None
        self.queue = queue.Queue(maxsize=4)
        self.stats = {'received': 0, 'processed': 0, 'tf_failed': 0, 'dropped': 0}
        self.records_fh = open(self.run_dir / 'records.jsonl', 'a', encoding='utf-8')

        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(String, args.pub_topic, 10)
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        # Processing on its own thread: _pose_world() waits for a transform AMCL
        # stamps slightly in the future; doing that inside the executor would
        # block /tf delivery and every lookup would time out (W2.55 finding).
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.get_logger().info(f'w257 vision: out={self.run_dir} port={args.port} '
                               f'map_offset={self.map_offset}')

    def _sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_image(self, msg):
        self.stats['received'] += 1
        try:
            self.queue.put_nowait((msg, time.time()))
        except queue.Full:
            self.stats['dropped'] += 1

    # ------------------------------------------------------------------ TF --
    def _pose_world(self, stamp_msg):
        last_err = None
        t_end = time.time() + self.args.tf_wait_s
        while time.time() < t_end:
            try:
                tr = self.tf_buf.lookup_transform(
                    'map', 'base_footprint', Time.from_msg(stamp_msg),
                    Duration(seconds=0.05))
                p, q = tr.transform.translation, tr.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                return (p.x - self.map_offset[0], p.y - self.map_offset[1], yaw), \
                       {'x': p.x, 'y': p.y, 'yaw': yaw}
            except Exception as e:
                last_err = e
                time.sleep(0.05)
        raise last_err if last_err else RuntimeError('tf lookup failed')

    @staticmethod
    def _decode(m):
        buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
        h, w, step = m.height, m.width, m.step
        arr = (buf.reshape(h, w, 3) if step == w * 3
               else buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3))
        if (m.encoding or '').lower() == 'rgb8':
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        return arr.copy()

    @staticmethod
    def _attribute_marker(mk, rois):
        """Geometric 'which slot does this marker appear in' for one frame."""
        cx, cy = (float(v) for v in mk['center_px'])
        cand = []
        for sid, r in rois.items():
            if cv2.pointPolygonTest(np.asarray(r['poly_px'], dtype=np.float32),
                                    (cx, cy), False) < 0:
                continue
            x0, y0, x1, y1 = r['bbox_px']
            hw = max(1.0, (x1 - x0) / 2.0)
            hh = max(1.0, (y1 - y0) / 2.0)
            d = float(np.hypot((cx - (x0 + x1) / 2.0) / hw,
                               (cy - (y0 + y1) / 2.0) / hh))
            cand.append((d, sid))
        if not cand:
            return None, None, None
        cand.sort()
        second = cand[1][0] if len(cand) > 1 else 9.9
        return cand[0][1], round(cand[0][0], 3), round(second - cand[0][0], 3)

    def _decidable_slots(self, cam, rois):
        """Slots whose projected ROI is fully inside the frame and within 4.6 m."""
        out = {}
        for sid, r in rois.items():
            out[sid] = bool(r.get('in_frame')) and r['distance_m'] <= 4.6
        return out

    # ------------------------------------------------------------- process --
    def _process(self, m, recv_wall):
        t0 = time.perf_counter()
        stamp_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.seq += 1
        rec = {'schema': 'w257.live.frame.v1', 'seq': self.seq,
               'sim_stamp': round(stamp_s, 4), 'sim_recv': round(self._sim_now(), 4)}
        if stamp_s <= 0.0:
            rec['tf'] = {'ok': False, 'error': 'zero image stamp'}
            self._write(rec)
            return
        try:
            pose_world, pose_map = self._pose_world(m.header.stamp)
        except Exception as e:
            self.stats['tf_failed'] += 1
            rec['tf'] = {'ok': False, 'error': f'{type(e).__name__}: {e}'}
            self._write(rec)
            return
        rec['tf'] = {'ok': True, 'map': {k: round(v, 4) for k, v in pose_map.items()},
                     'world': {'x': round(pose_world[0], 4), 'y': round(pose_world[1], 4),
                               'yaw': round(pose_world[2], 5)}}
        bgr = self._decode(m)

        markers = self.pipeline.detect_markers(bgr)
        cam0 = W.camera_from_robot(pose_world)
        cam, pose_source, refinement, rejected = self.pipeline.refine_gated(cam0, markers)

        raw, quality = b2a.detect(bgr, 'geom_rect', self.pipeline.params)
        dets = []
        for d in raw:
            if d['candidate_class'] != b2a.CANDIDATE:
                continue
            x1, y1, x2, y2 = (float(v) for v in d['bbox_xyxy'])
            dets.append({'index': len(dets) + 1,
                         'bbox': [round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)],
                         'score': round(float(d['heuristic_score']), 4),
                         'method': d['detection_method'], 'slot_id': None,
                         'distance_m': None, 'mapping': None})
        rois = self.core.slot_rois(self.scene, cam)
        for d in dets:
            sid, info = self.core.assign_slot(d['bbox'], rois)
            d['slot_id'] = sid
            d['mapping'] = {'reason': info.get('reason'),
                            'coverage': (info.get('best') or {}).get('coverage')}
            if info.get('best'):
                d['distance_m'] = info['best'].get('distance_m')

        decidable = self._decidable_slots(cam, rois)
        slot_vis = {sid: round(self.scene.slot_visible_fraction(sid, cam), 3)
                    for sid, ok in decidable.items() if ok}
        # slot_id       -- where the identity table says it is (the WMS plan);
        # observed_slot -- which slot volume it actually sits in this frame.
        # Inventory attributes evidence by observed_slot (W2.55 rule).
        marker_slots = []
        for mk in markers:
            entry = self.scene.markers.get(mk['marker_id'])
            obs, obs_score, obs_margin = self._attribute_marker(mk, rois)
            marker_slots.append({
                'marker_id': mk['marker_id'], 'side_px': mk['side_px'],
                'center_px': mk['center_px'],
                'kind': entry['kind'] if entry else None,
                'slot_id': entry['slot_id'] if entry else None,
                'object_id': entry.get('object_id') if entry else None,
                'observed_slot': obs, 'observed_score': obs_score,
                'observed_margin': obs_margin})

        result = {
            'pose': {'robot_world': {'x': round(pose_world[0], 4),
                                     'y': round(pose_world[1], 4),
                                     'yaw': round(pose_world[2], 5)},
                     'camera_world': {'x': round(cam[0], 4), 'y': round(cam[1], 4),
                                      'z': round(cam[2], 4), 'yaw': round(cam[3], 5)},
                     'source': pose_source, 'refinement': refinement,
                     'refine_rejected': rejected},
            'quality': quality, 'markers': marker_slots, 'detections': dets,
            'slot_rois': rois, 'decidable_slots': decidable,
            'slot_visibility': slot_vis,
            'counts': {'detections': len(dets),
                       'assigned': sum(1 for d in dets if d['slot_id']),
                       'markers': len(markers),
                       'decidable': sum(1 for v in decidable.values() if v)},
        }
        rec.update({k: result[k] for k in ('pose', 'quality', 'markers', 'detections',
                                           'slot_rois', 'decidable_slots',
                                           'slot_visibility', 'counts')})
        rec['timing'] = {'proc_ms': round((time.perf_counter() - t0) * 1000, 2),
                         'recv_wall': round(recv_wall, 3)}
        self._write(rec)
        self.stats['processed'] += 1

        hud = [f"W2.57 seq={self.seq} sim={stamp_s:.2f}s pose={pose_source}",
               f"dets={result['counts']['detections']} assigned={result['counts']['assigned']}"
               f" markers={result['counts']['markers']} decidable={result['counts']['decidable']}"]
        annotated = draw_w257(bgr, result, hud)
        # Encode once at the existing archive quality and reuse the bytes for HTTP.
        ok, enc = cv2.imencode('.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, 95])
        jpeg = enc.tobytes() if ok else None
        if jpeg:
            (self.frames_dir / f'{self.seq:06d}.jpg').write_bytes(jpeg)
        if self.seq == 1:
            cv2.imwrite(str(self.frames_dir / 'first_raw.jpg'), bgr)
        with self.lock:
            self.last = rec
            self.last_jpeg = jpeg
        if rclpy.ok() and not self.stop_event.is_set():
            msg = String()
            msg.data = json.dumps({k: rec[k] for k in
                                   ('seq', 'sim_stamp', 'tf', 'pose', 'markers',
                                    'detections', 'counts')}, ensure_ascii=False)
            self.pub.publish(msg)

    def _write(self, rec):
        try:
            self.records_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self.records_fh.flush()
        except Exception:
            pass

    def status(self):
        with self.lock:
            last = self.last
        return {'schema': 'w257.live.status.v1', 'stats': dict(self.stats),
                'frames': {'received': self.stats['received'],
                           'processed': self.stats['processed']},
                'last': last}

    def finish(self):
        self.stop_event.set()
        try:
            self.worker.join(timeout=3.0)
        except Exception:
            pass
        summary = {'schema': 'w257.live.summary.v1',
                   'ended_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
                   'stats': dict(self.stats),
                   'frames_written': len(list(self.frames_dir.glob('*.jpg')))}
        (self.run_dir / 'summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        try:
            self.records_fh.close()
        except Exception:
            pass

    def _work(self):
        while not self.stop_event.is_set():
            try:
                item = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self._process(*item)
            except Exception:
                self.get_logger().error(traceback.format_exc())


def make_handler(node, map_png):
    class H(BaseHTTPRequestHandler):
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
            if path == '/status.json':
                self._send(200, 'application/json; charset=utf-8',
                           json.dumps(node.status(), ensure_ascii=False).encode('utf-8'))
            elif path == '/latest.jpg':
                with node.lock:
                    j = node.last_jpeg
                self._send(200, 'image/jpeg', j) if j else self._send(404, 'text/plain', b'none')
            elif path == '/map.png':
                try:
                    self._send(200, 'image/png', Path(map_png).read_bytes())
                except Exception:
                    self._send(404, 'text/plain', b'missing')
            elif path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type',
                                 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while not node.stop_event.is_set():
                        with node.lock:
                            j = node.last_jpeg
                        if j:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                             b'Content-Length: ' + str(len(j)).encode()
                                             + b'\r\n\r\n' + j + b'\r\n')
                            self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            elif path in ('/', '/index.html'):
                self._send(200, 'text/html; charset=utf-8',
                           b'<html><body style="background:#0e1116;color:#ddd">'
                           b'<h3>W2.57 vision</h3><img src="/stream.mjpg" style="width:100%">'
                           b'</body></html>')
            else:
                self._send(404, 'text/plain', b'not found')
    return H


def main():
    # The camera pipeline already runs in its own worker. Keep OpenCV from
    # competing for every WSL CPU on each frame.
    cv2.setNumThreads(2)
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--topic', default='/inspection/camera/image')
    ap.add_argument('--pub-topic', default='/perception/w257/live')
    ap.add_argument('--port', type=int, default=8799)
    ap.add_argument('--tf-wait-s', type=float, default=1.2,
                    help='bounded wall-clock wait for a TF that is still "in the future"')
    ap.add_argument('--no-refine', action='store_true')
    ap.add_argument('--map-offset-x', type=float, default=0.0)
    ap.add_argument('--map-offset-y', type=float, default=0.0)
    ap.add_argument('--origin', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument('--map-png', default=None)
    ap.add_argument('--scenario', default='SCN-A',
                    help='running scenario: its static occluders count in '
                         'slot visibility (SCN-D)')
    args = ap.parse_args()

    rclpy.init()
    node = Vision256(args)
    httpd = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(node, args.map_png))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    def on_sig(signum, frame):
        node.stop_event.set()

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:
        while rclpy.ok() and not node.stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        httpd.shutdown()
        httpd.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
