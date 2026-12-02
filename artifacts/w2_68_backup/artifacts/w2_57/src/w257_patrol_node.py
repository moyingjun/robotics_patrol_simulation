#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 patrol orchestrator: HOME -> obs_A1 -> obs_A2 -> obs_B1 -> obs_B2 -> HOME.

Copied from W2.55's node (w2_55_scene_run/src/w255_patrol_node.py, read-only)
with two changes:
  * W2.57 station set / perception topic (/perception/w257/live);
  * the first goal of a stack start is occasionally lost in DDS discovery
    (W2.57 run 1: send_goal_async unanswered for 30 s at t_sim 60.9), so a
    goal send is retried up to 3 times instead of abandoning the station.
The W2.55 and B2-G files are not modified.

Per station it records
  * Nav2 goal + feedback + result
  * settle time (AMCL pose stops changing)
  * a 15-20 s observation window (frames from /perception/w257/live)
  * one raw camera frame per second at the IMAGE stamp (for TF timing evidence)

No motion command is published; all motion goes through Nav2.
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import threading
import time
import traceback
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import rclpy
import tf2_ros
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def decode_image(m):
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
    h, w, step = m.height, m.width, m.step
    arr = (buf.reshape(h, w, 3) if step == w * 3
           else buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3))
    if (m.encoding or '').lower() == 'rgb8':
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    return arr.copy()


class Patrol256(Node):
    def __init__(self, args):
        super().__init__('w257_patrol', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.route = json.loads(Path(args.route).read_text(encoding='utf-8'))
        self.run_dir = Path(args.out)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        (self.run_dir / 'raw').mkdir(exist_ok=True)
        self.stop_event = threading.Event()
        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lock = threading.Lock()
        self.perception = []
        self.max_perception = 6000
        self.latest_image = None
        self._last_raw_stamp = -1.0
        self.events = []
        self.station_entries = []
        self.home_leg = None
        self.started_sim = None
        self.status = {'state': 'INIT', 'station': None, 'stage': 0,
                       'stations': [s['name'] for s in self.route['stations']],
                       'sim_now': None}
        self.events_fh = open(self.run_dir / 'events.jsonl', 'a', encoding='utf-8')
        self.create_subscription(String, args.perception_topic, self.on_perception, 50)
        self.create_subscription(Image, args.image_topic, self.on_image,
                                 qos_profile_sensor_data)
        self.mission = threading.Thread(target=self._mission, daemon=True)
        self.mission.start()

    # --------------------------------------------------------------- utils --
    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _log(self, msg, **kw):
        rec = {'t_wall': datetime.now(timezone.utc).isoformat(timespec='seconds'),
               't_sim': round(self.sim_now(), 3), 'event': msg, **kw}
        self.events.append(rec)
        self.events_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.events_fh.flush()
        self.get_logger().info(msg + (' ' + json.dumps(kw) if kw else ''))

    def _pose_map(self, stamp=None, timeout=0.25):
        try:
            tr = self.tf_buf.lookup_transform(
                'map', 'base_footprint',
                Time() if stamp is None else Time.from_msg(stamp),
                Duration(seconds=timeout))
        except Exception:
            return None
        p, q = tr.transform.translation, tr.transform.rotation
        return {'x': p.x, 'y': p.y, 'yaw': quat_yaw(q)}

    def on_perception(self, msg):
        try:
            rec = json.loads(msg.data)
        except Exception:
            return
        rec['recv_sim'] = round(self.sim_now(), 4)
        with self.lock:
            self.perception.append(rec)
            if len(self.perception) > self.max_perception:
                self.perception = self.perception[-self.max_perception:]

    def on_image(self, msg):
        self.latest_image = msg

    # ------------------------------------------------------------- mission --
    def _mission(self):
        try:
            self._log('waiting for navigate_to_pose')
            t0 = time.time()
            while not self.stop_event.is_set() and time.time() - t0 < 420:
                if self.client.server_is_ready():
                    break
                time.sleep(1.0)
            else:
                raise RuntimeError('navigate_to_pose not available in 420 s')
            self._log('action server ready', waited_s=round(time.time() - t0, 1))

            t0 = time.time()
            while not self.stop_event.is_set() and time.time() - t0 < 120:
                if self._pose_map():
                    break
                time.sleep(1.0)
            else:
                raise RuntimeError('map->base_footprint not resolvable in 120 s')
            self._log('TF OK', pose=self._pose_map())

            t0 = time.time()
            while not self.stop_event.is_set() and time.time() - t0 < 120:
                with self.lock:
                    n = len(self.perception)
                    last = self.perception[-1] if self.perception else None
                if n >= 5 and last and self.sim_now() - last.get('recv_sim', 0) < 3.0:
                    break
                time.sleep(1.0)
            else:
                raise RuntimeError('no perception frames in 120 s')
            self._log('perception flowing', frames=n)

            self.started_sim = self.sim_now()
            self.status['state'] = 'RUNNING'
            for i, st in enumerate(self.route['stations']):
                if self.stop_event.is_set():
                    self.status['state'] = 'STOPPED'
                    self._log('mission stopped by request')
                    return
                self._station(i, st)
            if not self.stop_event.is_set():
                self._home()
            # A4/A5: a stop request (SIGINT from the launcher's graded teardown,
            # i.e. the operator pressed "安全停止") must never be recorded as
            # COMPLETED.  Before this, the RUNNING->COMPLETED assignment ran even
            # when the HOME leg had just been cancelled (Nav2 status -4).
            if self.stop_event.is_set():
                self.status['state'] = 'STOPPED'
                self._log('mission stopped by request')
            else:
                self.status['state'] = 'COMPLETED'
                self._log('mission complete')
        except Exception as e:
            self.status['state'] = 'ERROR'
            self.status['error'] = f'{type(e).__name__}: {e}'
            self._log('mission error', error=str(e))
            self.get_logger().error(traceback.format_exc())
        finally:
            self._write_summary()
            (self.run_dir / 'DONE').write_text(
                datetime.now(timezone.utc).isoformat(timespec='seconds'), encoding='utf-8')

    def _navigate(self, name, xy, yaw, timeout_s):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(xy[0])
        goal.pose.pose.position.y = float(xy[1])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        out = {'name': name, 'goal_map': list(xy), 'goal_yaw': yaw, 'accepted': False,
               'status': None, 't_send_sim': round(self.sim_now(), 3),
               'dur_sim_s': None, 'timed_out': False, 'recoveries': None}
        self._last_feedback = None
        # W2.57: the first goal after stack start can be lost in discovery
        # (unanswered send_goal future), so send up to 3 times.  A rejected
        # goal is also retried; nav failures (status 5/6/timeout) are not.
        handle = None
        for attempt in (1, 2, 3):
            t0 = time.time()
            fut = self.client.send_goal_async(goal, feedback_callback=self._on_fb)
            while not fut.done() and time.time() - t0 < 30.0:
                time.sleep(0.05)
            if not fut.done():
                self._log('goal send unanswered, retrying', name=name,
                          attempt=attempt)
                time.sleep(2.0)
                continue
            handle = fut.result()
            if handle and handle.accepted:
                break
            self._log('goal rejected, retrying', name=name, attempt=attempt)
            handle = None
            time.sleep(1.0)
        out['accepted'] = bool(handle and handle.accepted)
        if not out['accepted']:
            out['status'] = -1 if handle is not None else -3
            self._log('nav failed', name=name, status=out['status'])
            return out
        rf = handle.get_result_async()
        t_send = out['t_send_sim']
        wall_deadline = time.time() + max(120.0, timeout_s * 3.0)
        cancelled = False
        while not rf.done():
            if self.stop_event.is_set():
                break
            if self.sim_now() - t_send > timeout_s or time.time() > wall_deadline:
                out['timed_out'] = True
                handle.cancel_goal_async()
                cancelled = True
                break
            time.sleep(0.1)
        if cancelled:
            tc = time.time()
            while not rf.done() and time.time() - tc < 20.0:
                time.sleep(0.05)
        out['status'] = int(rf.result().status) if rf.done() else -4
        out['dur_sim_s'] = round(self.sim_now() - t_send, 2)
        out['recoveries'] = (self._last_feedback or {}).get('number_of_recoveries')
        self._log('nav result', name=name, status=out['status'], dur_sim_s=out['dur_sim_s'])
        return out

    def _on_fb(self, msg):
        try:
            fb = msg.feedback
            self._last_feedback = {'distance_remaining': round(float(fb.distance_remaining), 2),
                                   'number_of_recoveries': int(fb.number_of_recoveries)}
        except Exception:
            pass

    def _settle(self, max_s=12.0):
        t0 = self.sim_now()
        samples = []
        while self.sim_now() - t0 < max_s and not self.stop_event.is_set():
            p = self._pose_map()
            if p:
                samples.append((self.sim_now(), p))
            win = [x for x in samples if self.sim_now() - x[0] <= 1.0]
            if len(win) >= 4:
                xs = [x[1]['x'] for x in win]
                ys = [x[1]['y'] for x in win]
                if max(math.hypot(a - xs[0], b - ys[0]) for a, b in zip(xs, ys)) < 0.01:
                    break
            time.sleep(0.2)
        return round(self.sim_now() - t0, 2)

    def _station(self, index, st):
        self.status.update(state='NAVIGATING', station=st['name'], stage=index)
        self._log('depart', station=st['name'], goal=st['map'], yaw=st['yaw'])
        nav = self._navigate(st['name'], st['map'], st['yaw'], self.args.nav_timeout)
        entry = {'station': st['name'], 'index': index, 'nav': nav}
        if self.stop_event.is_set():
            # Canceled mid-navigation (operator stop): record the attempt only.
            self.station_entries.append(entry)
            (self.run_dir / f'station_{st["name"]}.json').write_text(
                json.dumps(entry, ensure_ascii=False, indent=2), encoding='utf-8')
            return
        if nav['status'] == 4:
            entry['arrival_pose'] = self._pose_map()
            self.status['state'] = 'SETTLE'
            entry['settle_sim_s'] = self._settle()
            self.status['state'] = 'OBSERVE'
            entry['window'] = self._observe(st)
        self.station_entries.append(entry)
        (self.run_dir / f'station_{st["name"]}.json').write_text(
            json.dumps(entry, ensure_ascii=False, indent=2), encoding='utf-8')

    def _observe(self, st):
        t0 = self.sim_now()
        t_end = t0 + float(st.get('observe_s', 18.0))
        next_raw = t0
        raw_list = []
        while self.sim_now() < t_end and not self.stop_event.is_set():
            if self.sim_now() >= next_raw:
                r = self._save_raw(st['name'], len(raw_list))
                if r:
                    raw_list.append(r)
                next_raw += 1.0
            time.sleep(0.05)
        t1 = self.sim_now()
        with self.lock:
            frames = [r for r in self.perception
                      if t0 - 0.2 <= float(r.get('sim_stamp', -1)) <= t1 + 0.2]
        (self.run_dir / f'window_{st["name"]}.json').write_text(
            json.dumps(frames, ensure_ascii=False), encoding='utf-8')
        self._log('observation window', station=st['name'], frames=len(frames),
                  raw=len(raw_list), t0=round(t0, 2), t1=round(t1, 2))
        return {'t0_sim': round(t0, 3), 't1_sim': round(t1, 3), 'frames': len(frames),
                'raw_saved': len(raw_list), 'window_file': f'window_{st["name"]}.json'}

    def _save_raw(self, station, index):
        m = self.latest_image
        if m is None:
            return None
        stamp_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if stamp_s <= self._last_raw_stamp:
            return None
        pose = self._pose_map(stamp=m.header.stamp, timeout=0.3)
        if not pose:
            return None
        try:
            bgr = decode_image(m)
        except Exception:
            return None
        self._last_raw_stamp = stamp_s
        name = f'{station}_{index:03d}.jpg'
        cv2.imwrite(str(self.run_dir / 'raw' / name), bgr,
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        rec = {'file': name, 'station': station,
               'image_stamp_sim': round(stamp_s, 4),
               'tf_map_at_image_stamp': {k: round(v, 4) for k, v in pose.items()},
               'tf_lookup_time_sim': round(self.sim_now(), 4),
               'tf_age_sim_s': round(self.sim_now() - stamp_s, 3)}
        with open(self.run_dir / 'raw' / 'meta.jsonl', 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        return rec

    def _home(self):
        h = self.route['home']
        self.status.update(state='RETURNING_HOME', station=h['name'])
        nav = self._navigate(h['name'], h['map'], h['yaw'], self.args.nav_timeout)
        self.home_leg = {'nav': nav, 'final_pose': self._pose_map()}
        (self.run_dir / 'home_leg.json').write_text(
            json.dumps(self.home_leg, ensure_ascii=False, indent=2), encoding='utf-8')

    def _write_summary(self):
        out = {'schema': 'w257.run.summary.v1', 'run_id': self.run_dir.name,
               'ended_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
               'route': str(self.args.route),
               'started_sim': round(self.started_sim, 3) if self.started_sim else None,
               'ended_sim': round(self.sim_now(), 3),
               'duration_sim_s': round(self.sim_now() - self.started_sim, 2)
               if self.started_sim else None,
               'state': self.status.get('state'), 'error': self.status.get('error'),
               'stations': self.station_entries, 'home_leg': self.home_leg}
        (self.run_dir / 'summary.json').write_text(
            json.dumps(out, ensure_ascii=False, indent=2), encoding='utf-8')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--perception-topic', default='/perception/w257/live')
    ap.add_argument('--image-topic', default='/inspection/camera/image')
    ap.add_argument('--nav-timeout', type=float, default=240.0)
    args = ap.parse_args()

    Path(args.out).mkdir(parents=True, exist_ok=True)
    (Path(args.out) / 'config.json').write_text(
        json.dumps({'argv': sys.argv,
                    'started_at': datetime.now(timezone.utc).isoformat(timespec='seconds')},
                   ensure_ascii=False, indent=2), encoding='utf-8')
    rclpy.init()
    node = Patrol256(args)
    stop = threading.Event()

    def on_sig(signum, frame):
        stop.set()
        node.stop_event.set()

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.stop_event.set()
        try:
            node.mission.join(timeout=8.0)
        except Exception:
            pass
        if not (node.run_dir / 'summary.json').exists():
            node._write_summary()
        try:
            node.events_fh.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
