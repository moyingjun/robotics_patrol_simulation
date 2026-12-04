"""Fail-closed policy over run-bound observations; this module cannot command motion."""
from dataclasses import dataclass
from pathlib import Path
from time import monotonic, time

from support import last_row, number, obj, read, stamp

MODES = {'AUTO_PATROL', 'MANUAL', 'REGION_PATROL', 'MAP_NAV'}
PROBE_SCHEMA = 'w26725.ros_probe.1'
# W2.67-21 C2 lifecycle list, split by role. Motion components are also needed
# for MANUAL. This profile matches the Phase A STATIC_AMCL launch, not SLAM mode.
SAFETY_NODES = ('velocity_smoother', 'collision_monitor')
LOCALIZATION_NODES = ('amcl', 'map_server')
NAV_NODES = ('planner_server', 'controller_server', 'bt_navigator', 'behavior_server',
             'waypoint_follower', 'smoother_server')
NAV_ACTIONS = ('/compute_path_to_pose', '/navigate_to_pose')
STOP_ACTIONS = ('/navigate_to_pose', '/navigate_through_poses', '/follow_waypoints')
# Phase A freshness: 0.85 s pose, 0.90 s scan and 1.80 s camera stamp.
# C6 stream TTLs: 1.5 s odom/TF, 4 s local costmap, 6 s global costmap.
# W2.17-B snapshot: 3 s GT, 5 s telemetry, 2.5 s camera. W2.60 vision: 5 sim s.
MAX = {'probe': 3.0, 'operator': .85, 'scan': .90, 'odom': 1.5, 'tf_odom': 1.5,
       'clock': 3.0, 'tf_map': .85, 'gt': 3.0, 'telemetry': 5.0, 'local': 4.0,
       'global': 6.0, 'camera': 1.8, 'vision_sim': 5.0, 'worker': 3.0}
COMMON = {'gazebo', 'ros_nodes', 'collision_monitor', 'motion_arbiter', 'web_backend',
          'active_task', 'motion_lease', 'odom_tf'}
NAV_ONLY = {'tf', 'map', 'localization', 'nav2_lifecycle', 'global_costmap',
            'local_costmap', 'nav2_action_server', 'patrol_worker', 'camera',
            'vision', 'stop_chain'}


@dataclass(frozen=True)
class Fact:
    ok: bool | None
    source: str
    at: float | None  # epoch seconds, normalized by the source adapter
    max_age: float | None = None
    reason: str | None = None


def evaluate(mode, run_id, facts, now):
    if mode not in MODES:
        raise ValueError('unknown readiness mode')
    checks = []
    for key in sorted(COMMON | NAV_ONLY):
        needed = key in COMMON or (
            mode != 'MANUAL' and (mode != 'MAP_NAV' or key not in {'camera', 'vision'}))
        fact = facts.get(key, Fact(None, 'unavailable', None))
        age = now - fact.at if number(fact.at) else None
        if fact.ok is None or age is None:
            state, reason = 'UNKNOWN', fact.reason or 'no current evidence'
        elif age < 0 or (fact.max_age is not None and age > fact.max_age):
            state, reason = 'STALE', 'observation expired or clock mismatch'
        elif fact.ok is not True:
            state, reason = 'FAIL', fact.reason or 'condition not satisfied'
        else:
            state, reason = 'PASS', None
        checks.append({'check': key, 'state': state, 'source': fact.source,
                       'updated_at': fact.at, 'age_s': round(age, 3) if age is not None else None,
                       'max_age_s': fact.max_age, 'reason': reason, 'required': needed,
                       'blocks': needed and state != 'PASS'})
    return {'schema': 'w26725.readiness.1', 'run_id': run_id, 'mode': mode,
            'evaluated_at': now, 'checks': checks,
            'status': 'BLOCKED' if any(x['blocks'] for x in checks) else
                      'DEGRADED' if any(x['state'] != 'PASS' for x in checks) else 'READY'}


def collect(bench, mode, *, resume=False, clock=time, steady=monotonic):
    """Collect just before admission, outside the W2.17-B STOP-critical lock."""
    run = Path(bench.run)
    probe = read(run / 'control/w26725_ros.json', 65536)
    operator = read(run / 'state.json')
    telemetry = read(run / 'telemetry/latest.json', 1024 * 1024)
    grid = read(run / 'map.json') if mode != 'MANUAL' else {}
    preflight = read(run / 'c2-preflight.json', 256 * 1024)
    worker = bench.patrol_status()
    # Use the source socket, not the render cache; 'ok' alone isn't a grant.
    try:
        motion = obj(bench.motion.call({'op': 'state', 'run_id': run.name}, timeout=.5))
    except (OSError, ValueError):
        motion = {}
    now, mono = clock(), steady()
    if probe.get('run_id') != run.name or probe.get('schema') != PROBE_SCHEMA:
        probe = {}
    if operator.get('run_id') != run.name:
        operator = {}
    if telemetry.get('run_id') != run.name or telemetry.get('source') != 'LIVE':
        telemetry = {}

    def epoch(value):
        return now - (mono - value) if number(value) and 0 < value <= mono else None

    def old(*values):
        return min(values) if values and all(number(v) for v in values) else None

    def recent(value, ttl):
        return number(value) and 0 <= now - value <= ttl

    at = epoch(probe.get('sample_at'))
    op_at = epoch(operator.get('sample_at'))
    worker_at = epoch(worker.get('updated_monotonic'))
    sources = obj(probe.get('sources'))
    lifecycle = obj(probe.get('lifecycle'))
    actions = obj(probe.get('actions'))
    stream = obj(probe.get('streams'))
    tf = obj(probe.get('tf'))
    clock_at = epoch(stream.get('clock_progress'))
    scan_at = epoch(stream.get('scan'))
    odom_at = epoch(stream.get('odom'))
    tf_odom_at = epoch(tf.get('odom_progress'))
    tf_map_at = epoch(tf.get('map_to_base_progress'))
    gt_at = stamp(run / 'gt.jsonl')
    vision_at = stamp(run / 'vision/records.jsonl')
    vision = last_row(run / 'vision/records.jsonl')
    sim = stream.get('sim_time')
    vision_sim = vision.get('sim_stamp')
    vision_age = sim - vision_sim if number(sim) and number(vision_sim) else None
    telem_at = telemetry.get('produced_at')
    scan_ok = recent(scan_at, MAX['scan'])
    odom_ok = recent(odom_at, MAX['odom'])
    actions_up = lambda names: all(actions.get(name) is True for name in names)
    active = lambda names: all(lifecycle.get(name) == 'active' for name in names)
    known_source = lambda name: isinstance(sources.get(name), list) and len(sources[name]) == 1
    owner_ok = motion.get('ok') is True
    authority_clear = (owner_ok and 'owner' in motion and motion['owner'] is None
                       and motion.get('lease_handle_present') is False
                       and motion.get('armed_action') is False)
    expected_mode = 'TELEOP' if mode in ('MANUAL', 'MAP_NAV') else 'PATROL'
    operator_idle = (recent(op_at, MAX['operator']) and operator.get('restful') is True
                     and 'active_uuid' in operator and operator['active_uuid'] is None
                     and 'owner' in operator and operator['owner'] is None)
    paused_ok = worker.get('pause_ready') is True and (resume or mode in ('MANUAL', 'MAP_NAV'))
    with bench.lock:
        worker_busy = worker.get('engine_alive') is True and not paused_ok
        cmd_busy = bool(bench.patrol_pending or bench.preview_inflight or bench.active_capture
                        or worker.get('capture_active') is True)
        ai_busy = bool(bench.ai_thread and bench.ai_thread.is_alive())
        manual_busy = bench.manual_nav.get('phase') in {'NAVIGATING', 'CANCELING'}
        mode_ok = (bench.mode == expected_mode and not bench.switch.get('busy')
                   and not bench.stop_latched() and not bench.sessions)
        generation = bench.generation

    def check(ok, source, updated=at, ttl=MAX['probe'], why=None):
        return Fact(ok, source, updated, ttl, why)

    def costmap(name, frame, startup=True):
        layer = obj(telemetry.get(f'{name}_costmap'))
        raw_age = layer.get('age_ms')
        last = telem_at - raw_age / 1000 if number(telem_at) and number(raw_age) and raw_age >= 0 else None
        valid = (layer.get('frame_id') == frame and all(type(layer.get(k)) is int and layer[k] > 0
                  for k in ('width', 'height')) and number(layer.get('resolution_m')) and layer['resolution_m'] > 0
                 and recent(telem_at, MAX['telemetry']) and known_source(f'{name}_costmap'))
        return check(valid and startup, f'C6 telemetry/live publisher: {name} costmap', old(last, at), MAX[name],
                     'costmap grid/source invalid, or original costmap preflight did not pass')

    unfrozen = obj(obj(preflight.get('checks')).get('costmap_unfrozen'))
    unfreeze_ok = (preflight.get('run_id') == run.name and preflight.get('ok') is True
                   and unfrozen.get('ok') is True
                   and unfrozen.get('detail') == {'success': True, 'message': 'unfrozen'}
                   and obj(unfrozen.get('detail')).get('success') is True)
    desc = obj(probe.get('map'))
    map_valid = (desc.get('valid') is True and sources.get('map') == ['/map_server']
                 and isinstance(desc.get('version'), str) and grid.get('run_id') == run.name
                 and grid.get('frame') == 'map' and desc.get('version') == grid.get('version') == operator.get('map_version')
                 and all(desc.get(k) == grid.get(k) for k in ('width', 'height'))
                 and isinstance(grid.get('cells'), list) and len(grid['cells']) == desc['width'] * desc['height'])
    ready_receipt = read(run / 'control/stop_worker_ready.json', 65536)
    worker_receipt = read(run / 'control/patrol_worker_ready.json', 65536)
    result = evaluate(mode, run.name, {
        'gazebo': check(recent(gt_at, MAX['gt']) and recent(clock_at, MAX['clock']) and known_source('clock'),
                        'run gt.jsonl + advancing /clock', old(gt_at, clock_at, at), MAX['gt'],
                        'Gazebo GT or simulation clock not progressing'),
        'ros_nodes': check(scan_ok and odom_ok and probe.get('rsp') is True
                           and known_source('scan') and known_source('odom'),
                           'rclpy graph robot_state_publisher + /scan /odom bridge', old(at, scan_at, odom_at), MAX['odom'],
                           'required publisher, scan or odometry missing'),
        'odom_tf': check(tf.get('odom_chain') is True, '/tf odom → base_footprint → base_link',
                         old(at, tf_odom_at), MAX['tf_odom'], 'odometry TF missing or stalled'),
        'tf': check(tf.get('map_chain') is True and recent(tf_map_at, MAX['tf_map']) and recent(op_at, MAX['operator'])
                    and bool(operator.get('pose')), '/tf map → odom → base_footprint + operator pose',
                    old(at, tf_map_at, op_at), MAX['tf_map'], 'map transform/pose missing or stale'),
        'map': check(map_valid, '/map TRANSIENT_LOCAL + live operator map digest', why='map invalid, wrong owner or digest mismatch'),
        'localization': check(active(LOCALIZATION_NODES) and sources.get('map') == ['/map_server']
                              and probe.get('slam_present') is False, 'AMCL/map_server get_state; SLAM must be inactive/absent',
                              why='not the supported STATIC_AMCL owner set'),
        'nav2_lifecycle': check(active(NAV_NODES), 'rclpy Nav2 get_state: ' + ', '.join(NAV_NODES),
                                why='Nav2 lifecycle node missing, inactive or timed out'),
        'global_costmap': costmap('global', 'map', unfreeze_ok),
        'local_costmap': costmap('local', 'odom'),
        'nav2_action_server': check(actions_up(NAV_ACTIONS), 'rclpy action server discovery: ' + ', '.join(NAV_ACTIONS),
                                    why='planning or navigation action server unavailable'),
        'stop_chain': check(actions_up(STOP_ACTIONS) and ready_receipt.get('run_id') == run.name
                            and ready_receipt.get('actions') is not None
                            and set(ready_receipt['actions']) == set(STOP_ACTIONS),
                            'control/stop_worker_ready.json + live action graph', why='existing STOP chain not confirmed'),
        'collision_monitor': check(active(SAFETY_NODES) and sources.get('cmd_vel') == ['/collision_monitor'],
                                   'safety Lifecycle + exclusive /cmd_vel publisher', why='safety stack inactive or topology mismatch'),
        'motion_arbiter': check(owner_ok and motion.get('ready') is True and motion.get('restful') is True
                                and motion.get('topology_verified') is True,
                                'same-run Motion Arbiter state RPC', now, MAX['probe'], 'arbiter unreachable, not quiet or not ready'),
        'motion_lease': check(authority_clear and (mode == 'MANUAL' or operator_idle)
                              and motion.get('mode_gate') == expected_mode and motion.get('mode_generation') == generation,
                              'Motion Arbiter grant + Phase A active UUID', now, MAX['probe'],
                              'motion lease, in-flight action or inconsistent mode grant'),
        'active_task': check(mode_ok and not (worker_busy or cmd_busy or manual_busy or ai_busy),
                             'workbench lock / patrol worker / STOP latch', now, MAX['probe'],
                             'task active, mode mismatch, switch in progress or STOP latched'),
        'patrol_worker': check(worker_receipt.get('run_id') == run.name and worker.get('state') != 'STARTING',
                               'control/patrol_worker_ready.json + heartbeat', worker_at, MAX['worker'], 'patrol worker not live'),
        'camera': check(number(sim) and number(operator.get('camera_stamp'))
                        and operator['camera_stamp'] > 0 and -0.25 <= sim - operator['camera_stamp'] <= MAX['camera']
                        and recent(clock_at, MAX['clock']) and recent(op_at, MAX['operator']),
                        '/inspection/camera/image header vs /clock; operator receipt', old(op_at, at, clock_at),
                        MAX['camera'], 'camera frame stale, missing, future-dated or simulation clock stalled'),
        'vision': check(probe.get('vision_present') is True and type(vision.get('seq')) is int
                        and vision['seq'] > 0 and number(vision_age) and 0 <= vision_age <= MAX['vision_sim'],
                        'W2.57 vision node + vision/records.jsonl (not an identification result)',
                        old(vision_at, at), MAX['telemetry'], 'vision not processing fresh frames'),
        'web_backend': check(True, 'executing W2.67-25 gateway request for the current run', now, MAX['probe']),
    }, now)
    result['mode_generation'] = generation
    result['sampled_monotonic'] = steady()
    return result
