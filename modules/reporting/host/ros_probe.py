"""Run-scoped read-only ROS sampler, inside the existing private namespace.

Only GetState calls, subscriptions and graph discovery. No goal, publisher,
Trigger, parameter update or lifecycle transition. A single executor spins.
"""
import json
import os
from pathlib import Path
import sys
from time import monotonic
from math import atan2, isfinite

from readiness import (LOCALIZATION_NODES, NAV_NODES, SAFETY_NODES, PROBE_SCHEMA)
from support import ARTIFACTS, read


def main(run):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose, FollowWaypoints, NavigateThroughPoses, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    run = Path(run).resolve()
    meta = read(run / 'run_meta.json', 65536)
    if not ((run / 'control').is_dir() and os.environ.get('W260_RUN_TOKEN') == run.name
            and meta.get('run_id') == run.name and meta.get('ros_domain_id') == os.environ.get('ROS_DOMAIN_ID')
            and meta.get('net') == os.readlink('/proc/self/ns/net')
            and meta.get('mount') == os.readlink('/proc/self/ns/mnt')):
        raise RuntimeError('readiness sampler must join the existing run namespace')
    sys.path.insert(0, str(ARTIFACTS / 'map_and_control_ui/src'))
    from w266_map_contract import MapInfo, compute_map_id

    rclpy.init()
    node = Node('w26725_readiness', parameter_overrides=[Parameter('use_sim_time', value=True)])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    tf = Buffer()
    listener = TransformListener(tf, node)
    path = run / 'control/w26725_ros.json'
    tmp = path.with_suffix('.tmp')
    samples, stamps, grid = {}, {}, {}
    lifecycle, pending = {}, {}
    clients = {name: node.create_client(GetState, f'/{name}/get_state')
               for name in (*NAV_NODES, *LOCALIZATION_NODES, *SAFETY_NODES)}
    action_clients = {topic: ActionClient(node, kind, topic) for topic, kind in (
        ('/compute_path_to_pose', ComputePathToPose), ('/navigate_to_pose', NavigateToPose),
        ('/navigate_through_poses', NavigateThroughPoses), ('/follow_waypoints', FollowWaypoints),
    )}

    def progress(key, stamp):
        previous = stamps.get(key)
        if previous is not None and stamp < previous:
            samples.pop(key, None)
        elif previous is not None and stamp > previous:
            samples[key] = monotonic()
        stamps[key] = stamp

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def clock(msg):
        stamp = ns(msg.clock)
        progress('clock_progress', stamp)
        samples['sim_time'] = stamp / 1e9

    def capture_map(msg):
        grid.clear()
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not (msg.header.frame_id == 'map' and info.width > 0 and info.height > 0
                and len(msg.data) == info.width * info.height and 0 in msg.data
                and all(isfinite(v) for v in (p.x, p.y, yaw, info.resolution)) and info.resolution > 0):
            return
        spec = MapInfo(info.width, info.height, info.resolution, p.x, p.y, yaw, 'map')
        grid.update(valid=True, version=compute_map_id(spec, msg.data), width=info.width, height=info.height)

    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', lambda m: progress('scan', ns(m.header.stamp)), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda m: progress('odom', ns(m.header.stamp)), qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/map', capture_map,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def transform(target, source, key=None):
        try:
            transform = tf.lookup_transform(target, source, Time())
        except TransformException:
            return False
        stamp = ns(transform.header.stamp)
        if key:
            progress(key, stamp)
        return True

    def publishers(topic):
        return [p.node_namespace.rstrip('/') + '/' + p.node_name for p in node.get_publishers_info_by_topic(topic)]

    def cycle_clients(now):
        for name, client in clients.items():
            if name in pending:
                future, sent = pending[name]
                if not future.done() and now - sent < 2:
                    continue
                del pending[name]
                try:
                    lifecycle[name] = (future.result().current_state.label, now) if future.done() else (None, now)
                except Exception:
                    lifecycle[name] = (None, now)
                if not future.done():
                    client.remove_pending_request(future)
            elif client.service_is_ready():
                pending[name] = (client.call_async(GetState.Request()), now)
            else:
                lifecycle[name] = (None, now)

    due = lifecycle_due = 0.0
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=.05)
            now = monotonic()
            if now >= lifecycle_due:
                cycle_clients(now)
                lifecycle_due = now + .5
            if now < due:
                continue
            due = now + .2
            graph = set(node.get_node_names_and_namespaces())
            robot_links = transform('base_footprint', 'base_link')
            odom_chain = transform('odom', 'base_footprint', 'odom_progress') and robot_links
            map_chain = transform('map', 'odom', 'map_progress') and odom_chain
            # A composed stamp alone would miss a stalled localizer while odom moves.
            composed = transform('map', 'base_footprint') if map_chain else False
            map_at = [samples.get(k) for k in ('odom_progress', 'map_progress')]
            sources = {name: publishers(topic) for name, topic in {
                'scan': '/scan', 'odom': '/odom', 'clock': '/clock', 'map': '/map', 'cmd_vel': '/cmd_vel',
                'local_costmap': '/local_costmap/costmap_raw', 'global_costmap': '/global_costmap/costmap_raw',
            }.items()}
            for name in ('local_costmap', 'global_costmap'):
                if not sources[name]:
                    sources[name] = publishers('/' + name + '/costmap')
            record = {'schema': PROBE_SCHEMA, 'run_id': run.name, 'sample_at': monotonic(),
                      'rsp': ('robot_state_publisher', '/') in graph,
                      'slam_present': ('slam_toolbox', '/') in graph,
                      'vision_present': ('w257_vision', '/') in graph,
                      'sources': sources, 'streams': {k: samples.get(k) for k in ('clock_progress', 'sim_time', 'scan', 'odom')},
                      'tf': {'odom_chain': odom_chain, 'map_chain': composed,
                             'odom_progress': samples.get('odom_progress'),
                             'map_to_base_progress': min(map_at) if all(map_at) else None},
                      'map': grid, 'actions': {name: cli.server_is_ready() for name, cli in action_clients.items()},
                      'lifecycle': {name: state for name, (state, updated) in lifecycle.items() if now - updated <= 2}}
            tmp.write_text(json.dumps(record, allow_nan=False) + '\n', encoding='utf-8')
            tmp.replace(path)
    except KeyboardInterrupt:
        pass
    finally:
        tmp.unlink(missing_ok=True)
        executor.shutdown()
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
