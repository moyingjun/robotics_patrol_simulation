#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.60 patrol node — ROS adapter around w260_manager.MissionEngine.

The engine (src/w260_manager.py, no ROS imports) owns every mission decision:
retries, re-planning, pause/resume, checkpointing, the consecutive-failure
breaker and the terminal-state rules.  This node only executes its commands:

  navigate()   NavigateToPose action; cancels on pause/stop; never publishes
               velocity itself
  settle()     waits until map->base_footprint stops moving
  observe()    observation window: counts perception messages, saves raw camera
               frames at the image stamp (W2.55/W2.57 method)
  vision_health()  age of the newest /perception message + vision-node HTTP probe
  request_vision_restart()  writes <run>/manager/vision_restart.request, which
               the W2.60 launcher watches and turns into one vision-node restart

Operator control is file based, matching the existing launcher convention:
  /tmp/w260_stop   graded teardown; the manager finishes as STOPPED, never
                   COMPLETED
  /tmp/w260_pause  present = paused (in-flight Nav2 goal canceled, station not
                   counted as a fault and re-run on resume)

Backwards compatible with the W2.57 console readers: patrol/events.jsonl gets
depart / nav result / observation window / mission complete entries, and
patrol/summary.json keeps schema w257.run.summary.v1 with a `manager` block.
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
import urllib.request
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import w260_manager as M  # noqa: E402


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


class RosDriver(M.Driver):
    def __init__(self, node):
        self.node = node
        self.args = node.args
        self.perception = []
        self.perception_lock = threading.Lock()
        self.latest_image = None
        self._last_raw_stamp = -1.0
        self.last_feedback = None
        self.watch = M.Watch(pause_fn=node.pause_requested,
                             stop_fn=node.stop_requested)

    # --------------------------------------------------------------- basics --
    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def sleep(self, seconds):
        end = time.time() + max(0.0, float(seconds))
        while time.time() < end and not self.node.stop_event.is_set():
            time.sleep(min(0.2, max(0.0, end - time.time())))

    # ------------------------------------------------------------ movement --
    def _pose_map(self, stamp=None, timeout=0.25):
        try:
            tr = self.node.tf_buf.lookup_transform(
                'map', 'base_footprint',
                Time() if stamp is None else Time.from_msg(stamp),
                Duration(seconds=timeout))
        except Exception:
            return None
        p, q = tr.transform.translation, tr.transform.rotation
        return {'x': round(p.x, 4), 'y': round(p.y, 4), 'yaw': round(quat_yaw(q), 4)}

    def navigate(self, goal, *, watch=None, timeout_s=240.0, via_home=False):
        # Last line of defence: a None timeout must never crash the mission.
        timeout_s = float(timeout_s) if timeout_s is not None else 240.0
        out = M.NavOutcome()
        if self.node.stop_requested():
            out.stopped = True
            return out
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.node.get_clock().now().to_msg()
        g.pose.pose.position.x = float(goal['map'][0])
        g.pose.pose.position.y = float(goal['map'][1])
        yaw = float(goal.get('yaw') or 0.0)
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        handle = None
        t_send = self.now()
        for attempt in (1, 2, 3):
            t0 = time.time()
            fut = self.node.client.send_goal_async(g, feedback_callback=self._on_fb)
            while not fut.done() and time.time() - t0 < 30.0:
                if self.node.stop_event.is_set():
                    out.stopped = True
                    return out
                time.sleep(0.05)
            if not fut.done():
                self.node.log_event('goal send unanswered', goal=goal.get('name'),
                                    send_attempt=attempt)
                time.sleep(2.0)
                continue
            handle = fut.result()
            if handle and handle.accepted:
                break
            handle = None
            time.sleep(1.0)
        if not handle:
            out.rejected = True
            out.status = -3
            return out
        rf = handle.get_result_async()
        cancel_future = None
        wall_deadline = time.time() + max(120.0, float(timeout_s) * 3.0)
        while not rf.done():
            if self.node.stop_event.is_set():
                cancel_future = handle.cancel_goal_async()
                out.stopped = True
                break
            if self.node.pause_requested():
                cancel_future = handle.cancel_goal_async()
                out.paused = True
                break
            if self.now() - t_send > float(timeout_s) or time.time() > wall_deadline:
                cancel_future = handle.cancel_goal_async()
                out.timed_out = True
                break
            time.sleep(0.1)
        if cancel_future is not None:
            # D8: the physical stop is already requested (Nav2 cancel). Confirm
            # it with the CancelGoal response, then give the terminal Action
            # result a bounded chance to arrive. main() keeps spinning while the
            # mission thread runs, so these futures can actually complete; the
            # safety stop never waits on them.
            tc = time.time()
            try:
                # Bounded budgets keep the whole STOP path inside the 5 s
                # regression target: physical cancel is already in flight, and
                # task-state commit never waits on a future beyond these caps.
                while not cancel_future.done() and time.time() - tc < 2.0:
                    time.sleep(0.02)
            except Exception:
                pass
            try:
                if cancel_future.done() and cancel_future.result() is not None:
                    resp = cancel_future.result()
                    ids = [bytes(gi.goal_id.uuid) for gi in resp.goals_canceling]
                    want = bytes(handle.goal_id.uuid)
                    out.cancel_return_code = int(resp.return_code)
                    out.cancel_ack = (out.cancel_return_code == 0 and want in ids)
            except Exception as exc:
                out.detail['cancel_error'] = repr(exc)
            while not rf.done() and time.time() - tc < 3.5:
                time.sleep(0.02)
            out.result_pending = not rf.done()
        if rf.done():
            try:
                out.status = int(rf.result().status)
            except Exception as exc:
                out.detail['result_error'] = repr(exc)
                out.status = -4
        else:
            out.status = -4
        out.duration_s = round(self.now() - t_send, 2)
        out.ok = (out.status == 4) and not (out.stopped or out.paused or out.timed_out)
        out.recoveries = (self.last_feedback or {}).get('number_of_recoveries')
        out.pose = self._pose_map()
        out.detail = {'goal': goal.get('name'), 'via_home': bool(via_home)}
        return out

    def _on_fb(self, msg):
        try:
            fb = msg.feedback
            self.last_feedback = {'distance_remaining': round(float(fb.distance_remaining), 2),
                                  'number_of_recoveries': int(fb.number_of_recoveries)}
        except Exception:
            pass

    def settle(self, *, watch=None, max_s=12.0):
        t0 = self.now()
        samples = []
        while self.now() - t0 < max_s and not self.node.stop_event.is_set():
            p = self._pose_map()
            if p:
                samples.append((self.now(), p))
            win = [x for x in samples if self.now() - x[0] <= 1.0]
            if len(win) >= 4:
                xs = [x[1]['x'] for x in win]
                ys = [x[1]['y'] for x in win]
                if max(math.hypot(a - xs[0], b - ys[0]) for a, b in zip(xs, ys)) < 0.01:
                    break
            time.sleep(0.2)
        return round(self.now() - t0, 2)

    # ---------------------------------------------------------- observation --
    def observe(self, station, *, watch=None, attempt=1):
        name = station['name']
        out = M.ObsOutcome()
        t0 = self.now()
        t_end = t0 + float(station.get('observe_s', 18.0))
        next_raw = t0
        raw = []
        while self.now() < t_end:
            if self.node.stop_requested():
                out.stopped = True
                break
            if self.node.pause_requested():
                out.paused = True
                break
            if self.now() >= next_raw:
                r = self._save_raw(name, len(raw))
                if r:
                    raw.append(r)
                next_raw += 1.0
            time.sleep(0.05)
        t1 = self.now()
        with self.perception_lock:
            frames = [r for r in self.perception
                      if t0 - 0.2 <= float(r.get('sim_stamp', -1)) <= t1 + 0.2]
        out.frames = len(frames)
        out.raw_saved = len(raw)
        out.decidable_slots = None
        if frames:
            last = frames[-1]
            out.decidable_slots = len(last.get('decidable_slots') or {})
        h = self.vision_health()
        out.vision_ok = h.ok
        out.vision_age_s = h.age_s
        out.window = {'t0_sim': round(t0, 3), 't1_sim': round(t1, 3),
                      'frames': len(frames), 'raw_saved': len(raw),
                      'window_file': 'window_%s.json' % name,
                      'attempt': attempt}
        (self.node.run_dir / 'patrol' / ('window_%s.json' % name)).write_text(
            json.dumps(frames, ensure_ascii=False), encoding='utf-8')
        pol = self.node.engine.policy.observation if self.node.engine else None
        min_frames = pol.min_frames if pol else 8
        min_raw = pol.min_raw if pol else 1
        # "sufficient" is about DATA, never about what the slots were classified
        # as: UNKNOWN verdicts still count as a completed observation.
        out.ok = (not out.paused and not out.stopped and out.vision_ok
                  and len(frames) >= min_frames and len(raw) >= min_raw)
        self.node.log_event('observation window', station=name, frames=len(frames),
                            raw=len(raw), t0=round(t0, 2), t1=round(t1, 2),
                            ok=bool(out.ok), vision_age_s=out.vision_age_s)
        return out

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
        raw_dir = self.node.run_dir / 'patrol' / 'raw'
        raw_dir.mkdir(parents=True, exist_ok=True)
        fname = '%s_%03d.jpg' % (station, index)
        cv2.imwrite(str(raw_dir / fname), bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        rec = {'file': fname, 'station': station,
               'image_stamp_sim': round(stamp_s, 4),
               'tf_map_at_image_stamp': pose,
               'tf_age_sim_s': round(self.now() - stamp_s, 3)}
        with open(raw_dir / 'meta.jsonl', 'a', encoding='utf-8') as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
        return rec

    # --------------------------------------------------------- vision state --
    def vision_health(self):
        h = M.VisionHealth()
        now = self.now()
        with self.perception_lock:
            last = self.perception[-1] if self.perception else None
        if last is None:
            h.ok = False
            h.note = 'no perception message yet'
        else:
            h.last_sim = float(last.get('sim_stamp', last.get('recv_sim', 0.0)))
            h.age_s = round(now - float(last.get('recv_sim', h.last_sim)), 2)
        stale = self.node.engine.policy.observation.vision_stale_s if self.node.engine else 5.0
        try:
            with urllib.request.urlopen(
                    'http://127.0.0.1:%d/status.json' % self.args.vision_port,
                    timeout=0.4) as r:
                st = json.loads(r.read())
            h.http_ok = True
            h.processed = int((st.get('frames') or {}).get('processed') or 0)
            sim_stamp = (st.get('last') or {}).get('sim_stamp')
            if sim_stamp is not None:
                h.last_sim = float(sim_stamp)
                h.age_s = round(now - h.last_sim, 2)
        except Exception as exc:
            h.http_ok = False
            h.note = 'status.json unreachable: %r' % (exc,)
        h.ok = bool(h.age_s is not None and h.age_s <= float(stale))
        return h

    def request_vision_restart(self, station=None):
        req = self.node.manager_dir / 'vision_restart.request'
        rec = {'station': station, 't_sim': round(self.now(), 3),
               't_wall': datetime.now(timezone.utc).isoformat(timespec='seconds'),
               'seq': self.node.vision_restart_seq + 1}
        self.node.vision_restart_seq += 1
        tmp = req.with_suffix('.tmp')
        tmp.write_text(json.dumps(rec, ensure_ascii=False), encoding='utf-8')
        tmp.replace(req)
        return {'ok': True, 'request': rec, 'file': str(req)}


class W260Patrol(Node):
    def __init__(self, args):
        super().__init__('w260_patrol', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.route = json.loads(Path(args.route).read_text(encoding='utf-8'))
        self.run_dir = Path(args.out)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        (self.run_dir / 'patrol').mkdir(exist_ok=True)
        self.manager_dir = self.run_dir / M.MANAGER_DIRNAME
        self.manager_dir.mkdir(exist_ok=True)
        self.stop_event = threading.Event()
        self.vision_restart_seq = 0
        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.perception = []
        self.lock = threading.Lock()
        self.events_fh = open(self.run_dir / 'patrol' / 'events.jsonl', 'a', encoding='utf-8')
        self.create_subscription(String, args.perception_topic, self.on_perception, 50)
        self.create_subscription(Image, args.image_topic, self.on_image,
                                 qos_profile_sensor_data)
        self.driver = RosDriver(self)
        self.driver.watch = M.Watch(pause_fn=self.pause_requested,
                                    stop_fn=self.stop_requested)
        policy = M.load_policy(args.policy) if args.policy else M.Policy()
        self.engine = M.MissionEngine(self.route, self.run_dir, policy=policy,
                                      driver=self.driver, resume=args.resume,
                                      log=lambda *a, **k: self.get_logger().info(*a))
        self.engine.watch = self.driver.watch
        self.mission = threading.Thread(target=self._mission, daemon=True)
        self.mission.start()

    # --------------------------------------------------------------- input --
    def on_perception(self, msg):
        try:
            rec = json.loads(msg.data)
        except Exception:
            return
        rec['recv_sim'] = round(self.get_clock().now().nanoseconds / 1e9, 4)
        with self.driver.perception_lock:
            self.driver.perception.append(rec)
            if len(self.driver.perception) > 6000:
                self.driver.perception = self.driver.perception[-6000:]

    def on_image(self, msg):
        self.driver.latest_image = msg

    def pause_requested(self):
        return (Path(self.args.pause_flag).exists()
                and not self.stop_event.is_set())

    def stop_requested(self):
        return self.stop_event.is_set() or Path(self.args.stop_flag).exists()

    def log_event(self, name, **kw):
        rec = {'t_wall': datetime.now(timezone.utc).isoformat(timespec='seconds'),
               't_sim': round(self.get_clock().now().nanoseconds / 1e9, 3),
               'event': name, **kw}
        try:
            self.events_fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self.events_fh.flush()
        except Exception:
            pass

    # ------------------------------------------------------------- mission --
    def _wait_ready(self):
        t0 = time.time()
        while not self.stop_event.is_set() and time.time() - t0 < 420:
            if self.client.server_is_ready():
                break
            time.sleep(1.0)
        else:
            raise M.MissionError('navigate_to_pose not available in 420 s')
        self.log_event('action server ready')
        t0 = time.time()
        while not self.stop_event.is_set() and time.time() - t0 < 120:
            if self.driver._pose_map():
                break
            time.sleep(1.0)
        else:
            raise M.MissionError('map->base_footprint not resolvable in 120 s')
        self.log_event('TF OK', pose=self.driver._pose_map())
        t0 = time.time()
        while not self.stop_event.is_set() and time.time() - t0 < 120:
            h = self.driver.vision_health()
            if h.ok:
                break
            time.sleep(1.0)
        else:
            raise M.MissionError('no perception frames in 120 s')
        self.log_event('perception flowing', frames=len(self.driver.perception))

    def _mission(self):
        try:
            self._wait_ready()
            self.engine.started_sim = round(
                self.get_clock().now().nanoseconds / 1e9, 3)
            summary = self.engine.run()
            self.get_logger().info('manager finished: %s' % (summary or {}).get('state'))
        except Exception as exc:
            self.get_logger().error(traceback.format_exc())
            try:
                self.engine._journal('MISSION_EXCEPTION',
                                     error='%s: %s' % (type(exc).__name__, exc))
                if not (self.run_dir / 'patrol' / 'summary.json').exists():
                    self.engine._finish(M.FAILED, reason='exception')
            except Exception:
                pass
        finally:
            (self.run_dir / 'patrol' / 'DONE').write_text(
                datetime.now(timezone.utc).isoformat(timespec='seconds'),
                encoding='utf-8')

    def on_signal(self):
        self.stop_event.set()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--policy', default=None,
                    help='YAML policy (config/w260_manager.yaml)')
    ap.add_argument('--perception-topic', default='/perception/w257/live')
    ap.add_argument('--image-topic', default='/inspection/camera/image')
    ap.add_argument('--vision-port', type=int, default=8800)
    ap.add_argument('--stop-flag', default='/tmp/w260_stop')
    ap.add_argument('--pause-flag', default='/tmp/w260_pause')
    ap.add_argument('--resume', action='store_true')
    args = ap.parse_args()

    Path(args.out).mkdir(parents=True, exist_ok=True)
    (Path(args.out) / 'config.json').write_text(
        json.dumps({'argv': sys.argv, 'resume': bool(args.resume),
                    'started_at': datetime.now(timezone.utc).isoformat(timespec='seconds')},
                   ensure_ascii=False, indent=2), encoding='utf-8')
    rclpy.init()
    node = W260Patrol(args)

    def on_sig(signum, frame):
        node.on_signal()

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:
        while rclpy.ok() and not node.stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.stop_event.set()
        try:
            # W2.67-06R1 D8: the mission thread still needs Nav2 cancel/result
            # callbacks to run while it commits STOPPED. Spinning here (bounded)
            # replaces a bare join that guaranteed a -4 sentinel after 20 s.
            deadline = time.time() + 45.0
            while rclpy.ok() and node.mission.is_alive() and time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            node.mission.join(timeout=max(0.0, deadline - time.time()))
        except Exception:
            pass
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
