#!/usr/bin/env python3
"""One bounded startup after autostart=False: localization, TF, then navigation."""
import json
from datetime import datetime
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

ROOT = Path(__file__).resolve().parent.parent
events = []
rclpy.init()
node = Node('warehouse_deferred_startup', parameter_overrides=[Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
received = {'scan': 0, 'odom': 0}
subscriptions = [node.create_subscription(LaserScan, '/scan', lambda _: received.update(scan=received['scan']+1), qos_profile_sensor_data),
                 node.create_subscription(Odometry, '/odom', lambda _: received.update(odom=received['odom']+1), qos_profile_sensor_data)]


def emit(event, **fields):
    item = {'wall': time.time(), 'event': event, **fields}
    events.append(item)
    print(json.dumps(item), flush=True)


def call(kind, name, request, timeout=10):
    client = node.create_client(kind, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Service unavailable: ' + name)
        future = client.call_async(request)
        until = time.monotonic()+timeout
        while not future.done() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done() or future.result() is None:
            raise RuntimeError('Service timeout: ' + name)
        return future.result()
    finally:
        node.destroy_client(client)


def startup(manager):
    req = GetParameters.Request()
    req.names = ['node_names']
    names = list(call(GetParameters, '/' + manager + '/get_parameters', req).values[0].string_array_value)
    states = {name: call(GetState, '/' + name + '/get_state', GetState.Request()).current_state.label for name in names}
    emit('before_startup', manager=manager, states=states)
    if all(state == 'active' for state in states.values()):
        return
    if not states or any(state != 'unconfigured' for state in states.values()):
        raise RuntimeError('Mixed lifecycle states; refusing repeated configure: ' + str(states))
    request = ManageLifecycleNodes.Request()
    request.command = 0
    result = call(ManageLifecycleNodes, '/' + manager + '/manage_nodes', request, 40)
    if not result.success:
        raise RuntimeError('Manager startup failed: ' + manager)
    emit('startup_success', manager=manager)


try:
    until = time.monotonic()+20
    while (not all(received.values()) or node.get_clock().now().nanoseconds == 0) and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
    if not all(received.values()):
        raise RuntimeError('Sensors unavailable; no lifecycle command sent')
    startup('lifecycle_manager_localization')
    until, fresh = time.monotonic()+12, False
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
        try:
            tf = buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec/1e9
            fresh = -.6 <= node.get_clock().now().nanoseconds/1e9-stamp <= 1.
            if fresh:
                break
        except Exception:
            pass
    if not fresh:
        raise RuntimeError('Fresh map->base_link unavailable; navigation not started')
    emit('localization_tf_ready', sensor_counts=received)
    startup('lifecycle_manager_navigation')
    emit('completed')
except Exception as exc:
    emit('failed', reason=str(exc))
    raise
finally:
    evidence = ROOT / 'logs' / ('navigation_startup_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json')
    evidence.write_text(json.dumps(events, indent=2))
    print('STARTUP_EVIDENCE', evidence, flush=True)
    node.destroy_node()
    rclpy.shutdown()
