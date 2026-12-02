#!/usr/bin/env python3
"""ROS adapter for bounded tasks. Reuses the existing NavigateToPose server."""
import fcntl
import json
import math
import os
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from task_plan import execute_steps, load_registry, timestamp, validate_plan


class Navigation(Node):
    def __init__(self, registry, emit, timeout, cancel_after):
        super().__init__('known_place_task_runner', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.registry, self.emit = registry, emit
        self.timeout, self.cancel_after = timeout, cancel_after
        self.goal_handle = self.result_future = None
        self.odom = None
        self.odom_received = 0.0
        self.distance = 0.0
        self.last_xy = None
        self.busy = {}
        self.map = None
        self.read_clients = {}
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [self.create_subscription(Odometry, '/odom', self.on_odom, best),
                     self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)]
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints'):
            self.subs.append(self.create_subscription(
                GoalStatusArray, '/' + action + '/_action/status',
                lambda msg, name=action: self.busy.update({name: any(x.status in (1, 2, 3) for x in msg.status_list)}),
                latched))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def on_map(self, msg):
        self.map = msg

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_xy:
            self.distance += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        self.odom, self.odom_received = msg, time.monotonic()

    def spin_for(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, future, seconds):
        until = time.monotonic() + seconds
        while not future.done() and time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.done()

    def service(self, service_type, name, request):
        key = (service_type, name)
        if key not in self.read_clients:
            self.read_clients[key] = self.create_client(service_type, name)
        client = self.read_clients[key]
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError('服务不可用: ' + name)
        # Keep readers alive for DDS discovery. Only idempotent queries retry;
        # navigation goals are never automatically resent.
        for attempt in range(2):
            future = client.call_async(request)
            if self.wait(future, 4) and future.result() is not None:
                return future.result()
            future.cancel()
            if attempt == 0:
                self.emit('read_query_retry', service=name)
                self.spin_for(0.2)
        raise RuntimeError('服务超时: ' + name)

    def parameters(self, node, names):
        request = GetParameters.Request()
        request.names = names
        return self.service(GetParameters, '/' + node + '/get_parameters', request).values

    def pose(self):
        transform = self.buffer.lookup_transform('map', 'base_link', Time())
        p, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {'x': p.x, 'y': p.y, 'yaw': yaw,
                'stamp': transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9}

    def stopped(self, timeout=4):
        until, stable_since = time.monotonic() + timeout, None
        while time.monotonic() < until:
            self.spin_for(0.05)
            t = self.odom.twist.twist if self.odom else None
            slow = t and time.monotonic() - self.odom_received < 0.5 and math.hypot(t.linear.x, t.linear.y) < 0.03 and abs(t.angular.z) < 0.03
            if slow:
                if stable_since is None:
                    stable_since = time.monotonic()
                if time.monotonic() - stable_since >= 0.5:
                    return True
            else:
                stable_since = None
        return False

    def recent_pose(self, timeout=4):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            self.spin_for(.1)
            try:
                last = self.pose()
                if self.get_clock().now().nanoseconds / 1e9 - last['stamp'] <= 1:
                    return last
            except Exception:
                pass
        raise RuntimeError('定位 TF 未在有限等待内更新；未发送新目标。最后变换: ' + str(last))

    def preflight(self):
        first_clock = None
        clock_advancing = False
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            self.spin_for(0.1)
            current = self.get_clock().now().nanoseconds
            if current > 0:
                if first_clock is None:
                    first_clock = current
                clock_advancing = current > first_clock
            if clock_advancing and self.odom and self.map:
                break
        if not clock_advancing:
            raise RuntimeError('仿真时钟未推进；未发送目标')
        if len(self.get_publishers_info_by_topic('/clock')) != 1:
            raise RuntimeError('/clock 不是单一来源；未发送目标')
        if not self.odom or time.monotonic() - self.odom_received > 1 or not self.map:
            raise RuntimeError('地图或里程计不可用；未发送目标')
        active = {}
        for name in ('map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator', 'waypoint_follower'):
            state = self.service(GetState, '/' + name + '/get_state', GetState.Request()).current_state
            active[name] = state.label
            if state.id != 3:
                raise RuntimeError(name + ' 尚未 active；未发送目标')
        map_parameters = self.parameters('map_server', ['yaml_filename', 'use_sim_time'])
        if Path(map_parameters[0].string_value).resolve() != self.registry['map_path'] or not map_parameters[1].bool_value:
            raise RuntimeError('运行地图或仿真时间配置不匹配；未发送目标')
        for name in ('amcl', 'controller_server', 'planner_server', 'bt_navigator'):
            if not self.parameters(name, ['use_sim_time'])[0].bool_value:
                raise RuntimeError(name + ' 未使用仿真时间；未发送目标')
        # Dynamic /tf is volatile: a new listener may need several scan cycles.
        # Wait with a wall-clock deadline instead of assuming two seconds suffice.
        deadline = time.monotonic() + 6
        while True:
            try:
                for parent, child in (('odom', 'base_footprint'), ('base_footprint', 'base_link'), ('map', 'odom'), ('map', 'base_link')):
                    self.buffer.lookup_transform(parent, child, Time())
                break
            except Exception as exc:
                if time.monotonic() >= deadline:
                    raise RuntimeError('关键 TF 未就绪；未发送目标: ' + str(exc)) from exc
                self.spin_for(0.1)
        if any(self.busy.values()):
            raise RuntimeError('已有导航任务执行中；未发送新目标')
        if not self.client.wait_for_server(timeout_sec=5):
            raise RuntimeError('NavigateToPose 不可用')
        tolerances = self.parameters('controller_server', ['general_goal_checker.xy_goal_tolerance',
                                                           'general_goal_checker.yaw_goal_tolerance'])
        self.xy_tolerance, self.yaw_tolerance = [v.double_value for v in tolerances]
        if not 0 < self.xy_tolerance <= 1 or not 0 < self.yaw_tolerance <= math.pi:
            raise RuntimeError('无法确认目标检查器容差；未发送目标')
        self.emit('preflight_passed', lifecycle=active, pose=self.pose(),
                  map_yaml=str(self.registry['map_path']), goal_tolerances={
                      'xy_m': self.xy_tolerance, 'yaw_rad': self.yaw_tolerance})

    def cancel_current(self):
        if self.goal_handle is None:
            return {'requested': False, 'terminal_confirmed': False}
        self.emit('cancel_requested')
        cancel = self.goal_handle.cancel_goal_async()
        acknowledged = self.wait(cancel, 5) and cancel.result() is not None
        accepted = acknowledged and bool(cancel.result().goals_canceling)
        terminal = self.result_future is not None and self.wait(self.result_future, 8)
        status = int(self.result_future.result().status) if terminal else None
        stopped = self.stopped() if terminal else False
        result = {'requested': True, 'accepted': accepted, 'terminal_confirmed': terminal,
                  'terminal_status': status, 'stopped_observed': stopped,
                  'canceled_confirmed': terminal and status == 5 and stopped}
        self.emit('cancel_result', cancellation=result)
        return result

    def navigate(self, point, step):
        self.goal_handle = self.result_future = None
        start, distance_start = time.monotonic(), self.distance
        output = {'success': False, 'goal': point.copy(), 'motion_requested': False}
        try:
            validate_plan(self.plan, load_registry(self.registry['root']))
            output['start_pose'] = self.recent_pose()
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = point['x'], point['y']
            goal.pose.pose.orientation.z = math.sin(point['yaw'] / 2)
            goal.pose.pose.orientation.w = math.cos(point['yaw'] / 2)
            last_feedback = [0.0]

            def feedback(msg):
                if time.monotonic() - last_feedback[0] >= 2:
                    self.emit('navigation_feedback', step_id=step['step_id'],
                              distance_remaining_m=round(msg.feedback.distance_remaining, 3),
                              recoveries=int(msg.feedback.number_of_recoveries))
                    last_feedback[0] = time.monotonic()

            sent = self.client.send_goal_async(goal, feedback_callback=feedback)
            output['motion_requested'] = True
            if not self.wait(sent, 10):
                # Keep observing briefly so a late acceptance can still be canceled.
                if self.wait(sent, 5) and sent.result() and sent.result().accepted:
                    self.goal_handle = sent.result()
                    self.result_future = self.goal_handle.get_result_async()
                    output['cancellation'] = self.cancel_current()
                raise RuntimeError('目标响应超时，不能确认执行结果；不发送后续步骤')
            self.goal_handle = sent.result()
            if not self.goal_handle or not self.goal_handle.accepted:
                raise RuntimeError('Nav2 拒绝目标')
            self.emit('goal_accepted', step_id=step['step_id'], destination=step['destination'])
            self.result_future = self.goal_handle.get_result_async()
            accepted_at = time.monotonic()
            while not self.result_future.done():
                elapsed = time.monotonic() - accepted_at
                if self.cancel_after is not None and elapsed >= self.cancel_after:
                    output['reason'] = 'operator_cancel_test'
                    output['cancellation'] = self.cancel_current()
                    return output
                if time.monotonic() - start >= self.timeout:
                    output['reason'] = 'navigation_timeout'
                    output['cancellation'] = self.cancel_current()
                    return output
                rclpy.spin_once(self, timeout_sec=0.05)
            response = self.result_future.result()
            output.update(status=int(response.status), error_code=int(response.result.error_code),
                          error_msg=response.result.error_msg)
            output['stopped_observed'] = self.stopped()
            final = self.recent_pose()
            error_xy = math.hypot(final['x'] - point['x'], final['y'] - point['y'])
            error_yaw = abs(math.atan2(math.sin(final['yaw'] - point['yaw']), math.cos(final['yaw'] - point['yaw'])))
            output.update(final_pose=final, position_error_m=round(error_xy, 4), yaw_error_rad=round(error_yaw, 4),
                          goal_tolerances={'xy_m': self.xy_tolerance, 'yaw_rad': self.yaw_tolerance})
            output['success'] = response.status == 4 and response.result.error_code == 0 and error_xy <= self.xy_tolerance and error_yaw <= self.yaw_tolerance and output['stopped_observed']
            if not output['success']:
                output['reason'] = 'action_or_arrival_verification_failed'
        except KeyboardInterrupt:
            output['reason'] = 'keyboard_interrupt'
            if self.goal_handle:
                output['cancellation'] = self.cancel_current()
        except Exception as exc:
            output['reason'] = str(exc)
            if self.goal_handle and self.result_future and not self.result_future.done():
                output['cancellation'] = self.cancel_current()
        finally:
            output['elapsed_wall_s'] = round(time.monotonic() - start, 3)
            output['odom_distance_m'] = round(self.distance - distance_start, 4)
        return output


def run_navigation(plan, registry, folder, timeout, cancel_after=None):
    result = {'plan_id': plan['plan_id'], 'started_at': timestamp(), 'outcome': 'running',
              'scope': 'known_place_navigation_only', 'steps': [], 'completed_steps': 0,
              'skipped_steps': len(plan['steps'])}
    events = (folder / 'events.jsonl').open('a', encoding='utf-8')
    lock = (registry['root'] / 'logs/task_runner.lock').open('a')
    node = None
    initialized = locked = False

    def emit(event, **fields):
        entry = {'timestamp': timestamp(), 'event': event, **fields}
        events.write(json.dumps(entry, ensure_ascii=False) + '\n')
        events.flush()
        print('EVENT', json.dumps(entry, ensure_ascii=False), flush=True)

    def save():
        (folder / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

    start = time.monotonic()
    try:
        owner_path = registry['root'] / 'logs/panel_owner.json'
        if owner_path.exists():
            owner = json.loads(owner_path.read_text())
            owner_pid = owner.get('pid', 0)
            cmdline = Path(f'/proc/{owner_pid}/cmdline')
            live_panel = cmdline.exists() and b'panel_server.py' in cmdline.read_bytes()
            if owner.get('active') and live_panel and os.environ.get('PATROL_PANEL_OWNER_PID') != str(owner_pid):
                raise RuntimeError('巡检面板正在执行任务或手动接管；未发送目标')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        locked = True
        validate_plan(plan, load_registry(registry['root']))
        save()
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = Navigation(registry, emit, timeout, cancel_after)
        node.plan = plan
        emit('preflight_started')
        node.preflight()
        result.update(execute_steps(plan, registry, node.navigate, emit))
        if result['outcome'] == 'failed' and result['steps']:
            cancellation = result['steps'][-1]['navigation'].get('cancellation', {})
            if cancellation.get('canceled_confirmed'):
                result['outcome'] = 'canceled'
    except BlockingIOError:
        result.update(outcome='rejected', reason='另一任务客户端正在执行，未发送目标')
    except KeyboardInterrupt:
        result.update(outcome='interrupted', reason='操作员中断')
        if node and node.goal_handle:
            result['cancellation'] = node.cancel_current()
    except Exception as exc:
        result.update(outcome='failed', reason=str(exc))
    finally:
        if node:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()
        if locked:
            fcntl.flock(lock, fcntl.LOCK_UN)
        lock.close()
        result.update(finished_at=timestamp(), elapsed_wall_s=round(time.monotonic() - start, 3))
        emit('task_finished', outcome=result['outcome'], completed_steps=result['completed_steps'],
             skipped_steps=result['skipped_steps'])
        save()
        events.close()
    return result
