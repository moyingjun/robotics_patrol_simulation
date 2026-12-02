#!/usr/bin/env python3
"""Private Gazebo layout generation and observation-authorized repair execution.

The camera/inspection modules must never read this private layout.  It describes
what to draw, not what the robot has observed.  Public geometry stays identical
to the already calibrated cabinet models.
"""
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import random
import time
from uuid import uuid4
import xml.etree.ElementTree as ET
from zoneinfo import ZoneInfo

import cabinet_scene as base_scene

ROOT = base_scene.ROOT
CABINETS = ('A', 'B')
CELL_IDS = tuple(base_scene.CELL_IDS)
COLORS = tuple(base_scene.PALETTE)
CONTENTS = (*COLORS, 'empty')
AUTO_TYPES = ('relocate', 'restock', 'quarantine')


def now():
    return datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds')


def layout_digest(layout):
    return hashlib.sha256(json.dumps(layout, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def validate_layout(layout):
    if not isinstance(layout, dict) or set(layout.get('cabinets', {})) != set(CABINETS):
        raise ValueError('Private layout must contain only cabinets A and B')
    for identity in CABINETS:
        cabinet = layout['cabinets'][identity]
        if not isinstance(cabinet, dict) or set(cabinet.get('cells', {})) != set(CELL_IDS):
            raise ValueError('Private layout must contain exactly eight cells per cabinet')
        if any(value not in CONTENTS for value in cabinet['cells'].values()):
            raise ValueError('Scene contents must be a known color or physically empty')
        covers = cabinet.get('occluded_cells', [])
        if not isinstance(covers, list) or len(set(covers)) != len(covers) or any(cell not in CELL_IDS for cell in covers):
            raise ValueError('Occlusion list contains an invalid or duplicate cell')
    return layout


def build_layout(plan, scenario='normal', seed=0, overrides=None, occluded=None):
    """Deterministic private generation from an approved plan, never mutating it.

    ``seeded`` selects a repeatable automatically repairable scenario.  Covers
    are explicit via ``occluded``/scenario, so an automatic demo cannot randomly
    become permanently blocked.  ``overrides`` is a partial per-cabinet cell map.
    """
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError('Seed must be an integer')
    allowed = ('normal', 'wrong_cabinet', 'missing', 'occluded', 'mixed', 'seeded', 'manual')
    if scenario not in allowed:
        raise ValueError('Unknown cycle scenario')
    layout = {'schema_version': 1, 'source': 'private_simulator_layout_not_robot_observation',
              'scenario': scenario, 'seed': seed, 'plan_id': plan.get('plan_id'),
              'cabinets': {}, 'generation_events': []}
    for cabinet in CABINETS:
        layout['cabinets'][cabinet] = {
            'cells': deepcopy(plan.get('cabinets', {}).get(cabinet, {}).get('cells', {})),
            'occluded_cells': []}
    validate_layout(layout)
    rng = random.Random(seed)
    occupied = [(cabinet, cell) for cabinet in CABINETS for cell in CELL_IDS
                if layout['cabinets'][cabinet]['cells'][cell] != 'empty']
    pairs = [(('A', a), ('B', b)) for a in CELL_IDS for b in CELL_IDS
             if layout['cabinets']['A']['cells'][a] != 'empty'
             and layout['cabinets']['B']['cells'][b] != 'empty'
             and layout['cabinets']['A']['cells'][a] != layout['cabinets']['B']['cells'][b]]
    selected = scenario
    if scenario == 'seeded':
        choices = ['normal'] + (['missing'] if occupied else [])
        if pairs:
            choices += ['wrong_cabinet']
            if len(occupied) > 2:
                choices += ['mixed']
        selected = rng.choice(choices)
    layout['applied_scenario'] = selected
    exchanged = set()
    if selected in ('wrong_cabinet', 'mixed'):
        if not pairs:
            raise ValueError('The plan has no different-color cross-cabinet pair to exchange')
        source, target = rng.choice(pairs)
        a, b = source; c, d = target
        first, second = layout['cabinets'][a]['cells'][b], layout['cabinets'][c]['cells'][d]
        layout['cabinets'][a]['cells'][b], layout['cabinets'][c]['cells'][d] = second, first
        exchanged = {source, target}
        layout['generation_events'].append({'type': 'simulated_cross_cabinet_exchange',
            'locations': [{'cabinet_id': a, 'cell': b}, {'cabinet_id': c, 'cell': d}]})
    if selected in ('missing', 'mixed'):
        candidates = [location for location in occupied if location not in exchanged]
        if not candidates:
            raise ValueError('No independent occupied slot can be omitted')
        cabinet, cell = rng.choice(candidates)
        removed = layout['cabinets'][cabinet]['cells'][cell]
        layout['cabinets'][cabinet]['cells'][cell] = 'empty'
        layout['generation_events'].append({'type': 'simulated_omission',
            'cabinet_id': cabinet, 'cell': cell, 'color': removed})
    if selected == 'occluded':
        candidates = [location for location in occupied if location[0] == 'A'] or occupied
        if not candidates:
            raise ValueError('No occupied slot can be covered')
        cabinet, cell = rng.choice(candidates)
        layout['cabinets'][cabinet]['occluded_cells'].append(cell)
        layout['generation_events'].append({'type': 'controlled_gray_cover', 'cabinet_id': cabinet, 'cell': cell})
    if overrides is not None:
        if not isinstance(overrides, dict) or any(cabinet not in CABINETS for cabinet in overrides):
            raise ValueError('Manual overrides must identify A/B cabinet cells')
        for cabinet, cells in overrides.items():
            if not isinstance(cells, dict) or any(cell not in CELL_IDS or color not in CONTENTS for cell, color in cells.items()):
                raise ValueError('Invalid manual slot override')
            layout['cabinets'][cabinet]['cells'].update(deepcopy(cells))
        layout['manual_overrides'] = deepcopy(overrides)
    if occluded is not None:
        if not isinstance(occluded, dict) or any(cabinet not in CABINETS for cabinet in occluded):
            raise ValueError('Invalid manual occlusion map')
        for cabinet, cells in occluded.items():
            layout['cabinets'][cabinet]['occluded_cells'] = deepcopy(cells)
    return validate_layout(layout)


def model_xml(cabinet_id, cabinet_layout, root=ROOT):
    """Render arbitrary contents using the exact existing camera calibration."""
    if cabinet_id not in CABINETS:
        raise ValueError('Unknown cabinet')
    root = Path(root)
    validate_layout({'cabinets': {cabinet: cabinet_layout if cabinet == cabinet_id else
                    {'cells': {cell: 'empty' for cell in CELL_IDS}, 'occluded_cells': []}
                    for cabinet in CABINETS}})
    rectangles, _ = base_scene.geometry()
    doc = ET.Element('sdf', version='1.6')
    add = base_scene.add
    model = add(doc, 'model', name=base_scene.PREFIX+cabinet_id)
    add(model, 'static', 'true')
    # Same pose, dimensions, normals and depth as cabinet_scene.model_xml.
    import math
    add(model, 'pose', ' '.join(map(str, [*base_scene.POSES[cabinet_id], math.pi/2, 0, -math.pi/2])))
    link = add(model, 'link', name='link')
    visual = add(link, 'visual', name='calibrated_board')
    plane = add(add(visual, 'geometry'), 'plane')
    add(plane, 'normal', '0 0 1')
    add(plane, 'size', f'{base_scene.WIDTH} {base_scene.HEIGHT}')
    material = add(visual, 'material')
    add(material, 'ambient', '1 1 1 1'); add(material, 'diffuse', '1 1 1 1')
    metal = add(add(material, 'pbr'), 'metal')
    texture = root/f'assets/cabinet_grids/materials/textures/{cabinet_id}.png'
    digest = hashlib.sha256(texture.read_bytes()).hexdigest()[:12]
    if not texture.with_name(f'{cabinet_id}_{digest}.png').is_file():
        raise ValueError('Missing fixed cabinet texture; run cabinet_scene.py prepare first')
    add(metal, 'albedo_map', f'model://cabinet_grids/materials/textures/{cabinet_id}_{digest}.png')
    add(metal, 'roughness', '1'); add(metal, 'metalness', '0')

    def block(cell, rgb, suffix='', z=.008):
        x0, y0, x1, y1 = rectangles[cell]
        x = ((x0+x1)/2/base_scene.SIZE[0]-.5)*base_scene.WIDTH
        y = (.5-(y0+y1)/2/base_scene.SIZE[1])*base_scene.HEIGHT
        item = add(link, 'visual', name='cargo_'+cell+suffix)
        add(item, 'pose', f'{x} {y} {z} 0 0 0')
        box = add(add(item, 'geometry'), 'box')
        add(box, 'size', f'{(x1-x0)/base_scene.SIZE[0]*base_scene.WIDTH} {(y1-y0)/base_scene.SIZE[1]*base_scene.HEIGHT} .012')
        mat = add(item, 'material')
        rgba = ' '.join(map(str, [*(value/255 for value in rgb), 1]))
        add(mat, 'ambient', rgba); add(mat, 'diffuse', rgba)
    for cell, color in cabinet_layout['cells'].items():
        if color != 'empty':
            block(cell, base_scene.PALETTE[color])
    for cell in cabinet_layout.get('occluded_cells', []):
        block(cell, (45, 45, 45), '_cover', .030)
    return ET.tostring(doc, encoding='unicode')


def _guard(guard):
    if not callable(guard):
        raise ValueError('An explicit stopped/cancel/manual safety guard is required')
    if guard() is False:
        raise RuntimeError('Scene update rejected by safety guard')


def _new_attempt(root, evidence_dir):
    base = Path(evidence_dir) if evidence_dir is not None else root/'logs/cycle_scene_runs'
    folder = base/(datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')+'_'+uuid4().hex[:8])
    folder.mkdir(parents=True, exist_ok=False)
    return folder


def _persist_attempt(root, folder, report):
    (folder/'scene_attempt.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    journal = root/'logs/cycle_scene_events.jsonl'
    journal.parent.mkdir(parents=True, exist_ok=True)
    with journal.open('a') as output:
        output.write(json.dumps(report, ensure_ascii=False)+'\n')


def apply_layout(layout, root=ROOT, guard=None, evidence_dir=None, service_call=None):
    """Replace only owned models, confirming their actual Gazebo world state.

    Production uses one persistent transport Node and bounded Scene readback.
    A lost ACK remains recorded as such; actual matching geometry/materials can
    independently confirm execution. Injected offline RPCs retain strict ACK
    semantics and are never presented as real simulator confirmation.
    """
    _guard(guard)
    layout = deepcopy(validate_layout(layout))
    root = Path(root)
    # Build both SDFs before touching a running world, avoiding validation-time
    # partial replacement.  The fixture never modifies the approved plan.
    models = {cabinet: model_xml(cabinet, layout['cabinets'][cabinet], root) for cabinet in CABINETS}
    folder = _new_attempt(root, evidence_dir)
    report = {'started_at': now(), 'completed': False, 'source': 'private_simulator_execution',
        'layout_sha256': layout_digest(layout), 'layout': layout, 'operations': [],
        'evidence_dir': str(folder), 'collision_geometry_added': False}
    try:
        if service_call is None:
            from cycle_gz_rpc import persistent_rpc
            native_rpc = persistent_rpc()
            report['transport_backend'] = 'persistent_gz_transport13_with_scene_readback'
        else:
            native_rpc = None
            report['transport_backend'] = 'injected_rpc_no_actual_world_readback'

        def mutate(operation, name, xml=None):
            if native_rpc is not None:
                detail = native_rpc.mutate(operation, name, xml=xml, guard=guard)
                return detail['confirmed'], detail
            request = ('name: '+json.dumps(name)+' type: MODEL' if operation == 'remove' else
                       'sdf: '+json.dumps(xml)+' allow_renaming: false')
            reqtype = 'gz.msgs.Entity' if operation == 'remove' else 'gz.msgs.EntityFactory'
            ok, response = service_call(operation, request, reqtype)
            return bool(ok), {'acknowledged': bool(ok), 'response': response,
                             'confirmation_source': 'injected_rpc_ack_only'}

        for cabinet, xml in models.items():
            name = base_scene.PREFIX+cabinet
            (folder/(cabinet+'.sdf')).write_text(xml+'\n')
            _guard(guard)
            removed, response = mutate('remove', name)
            report['operations'].append({'operation': 'remove_owned_model', 'name': name,
                **response})
            if not removed:
                raise RuntimeError('Owned cabinet removal not acknowledged/confirmed: '+str(response))
            _guard(guard)
            created, response = mutate('create', name, xml)
            report['operations'].append({'operation': 'create_owned_model', 'name': name,
                **response,
                'sdf_sha256': hashlib.sha256(xml.encode()).hexdigest()})
            if not created:
                raise RuntimeError('Visible cabinet creation not acknowledged/confirmed: '+str(response))
        _guard(guard)
        # Let the camera observe rendered entities in subsequent simulator ticks.
        time.sleep(.7)
        _guard(guard)
        report.update(completed=True, finished_at=now())
        _persist_attempt(root, folder, report)
        return report
    except BaseException as exc:
        report.update(error=type(exc).__name__+': '+str(exc), finished_at=now(),
                      partial_scene_possible=bool(report['operations']))
        _persist_attempt(root, folder, report)
        raise


def _location(location):
    if not isinstance(location, dict):
        raise ValueError('Task location must identify cabinet_id and cell')
    cabinet = location.get('cabinet_id', location.get('cabinet'))
    cell = location.get('cell')
    if cabinet not in CABINETS or cell not in CELL_IDS:
        raise ValueError('Task location is outside the two known cabinets')
    return cabinet, cell


def _slot(layout, location):
    cabinet, cell = location
    return layout['cabinets'][cabinet]['cells'][cell]


def _covered(layout, location):
    cabinet, cell = location
    return cell in layout['cabinets'][cabinet].get('occluded_cells', [])


def _validate_evidence(precondition):
    evidence = precondition.get('source_evidence', {})
    stamp = evidence.get('sensor_stamp')
    if (evidence.get('source') not in ('real_robot_camera', 'actual_ros_robot_camera')
            or not evidence.get('round_id') or not evidence.get('raw_image')
            or isinstance(stamp, bool) or not isinstance(stamp, (int, float))
            or not math.isfinite(stamp) or stamp < 0
            or not evidence.get('plan_sha256')):
        raise ValueError('Automatic repair requires real-camera provenance and a plan version')
    return evidence['plan_sha256']


def apply_tasks(tasks, private_layout, root=ROOT, guard=None, evidence_dir=None, service_call=None):
    """Execute only supplied, observation-authorized work-order tasks.

    All automatic preconditions are checked against ONE before-layout. All
    sources are removed into a software transfer buffer before any destination
    is filled, allowing cross-cabinet exchanges without overwriting a box.
    No task completion closes a work order; only a fresh robot recheck can do so.
    """
    _guard(guard)
    before = deepcopy(validate_layout(private_layout))
    after = deepcopy(before)
    if not isinstance(tasks, list):
        raise ValueError('Repair tasks must be a list')
    ids, batches, source_locations, target_locations, clear_locations = set(), set(), {}, {}, set()
    hashes = set()
    records = []
    for task in tasks:
        identity = task.get('task_id', task.get('id')) if isinstance(task, dict) else None
        kind = task.get('type') if isinstance(task, dict) else None
        work_orders = task.get('work_order_ids') if isinstance(task, dict) else None
        if (not identity or identity in ids or not isinstance(work_orders, list) or not work_orders
                or not all(isinstance(item, str) and item for item in work_orders)):
            raise ValueError('Every unique repair task must cite inspected work orders')
        ids.add(identity)
        if task.get('batch_id'):
            batches.add(task['batch_id'])
        if kind not in (*AUTO_TYPES, 'manual_review', 'clear_occlusion'):
            raise ValueError('Unknown repair action')
        if kind == 'manual_review':
            records.append({'task_id': identity, 'type': kind, 'status': 'retained_for_manual_review',
                            'work_order_ids': deepcopy(work_orders)})
            continue
        source = _location(task['source']) if kind in ('relocate', 'quarantine', 'clear_occlusion') else None
        target = _location(task['target']) if kind in ('relocate', 'restock') else None
        required = {location for location in (source, target) if location is not None}
        preconditions = task.get('preconditions')
        if not isinstance(preconditions, list):
            raise ValueError('Missing camera-based task preconditions')
        by_location = {_location(item): item for item in preconditions}
        if not required.issubset(by_location):
            raise ValueError('Task omitted a source or destination precondition')
        for location in required:
            condition = by_location[location]
            hashes.add(_validate_evidence(condition))
            if condition.get('expected') not in CONTENTS:
                raise ValueError('Task precondition must identify an approved expected state')
            observed = condition.get('observed')
            if kind == 'clear_occlusion':
                continue
            if observed not in CONTENTS or _covered(before, location):
                raise ValueError('Unknown or occluded cells cannot authorize automatic repair')
            if _slot(before, location) != observed:
                raise ValueError('Visible scene changed after the authorized observation')
        if kind == 'clear_occlusion':
            if task.get('manual_approved') is not True or not isinstance(task.get('note'), str) or not task['note'].strip():
                raise ValueError('Removing a cover requires explicit human approval and a note')
            if not _covered(before, source):
                raise ValueError('The approved cover is no longer present')
            clear_locations.add(source)
        else:
            color = task.get('color')
            if color not in COLORS:
                raise ValueError('Repair action must identify a known observed/approved color')
            if source is not None:
                if source in source_locations or _slot(before, source) != color:
                    raise ValueError('Duplicate source or source color changed')
                source_locations[source] = task
                if by_location[source].get('expected') == color:
                    raise ValueError('A correctly placed source cannot be silently removed')
            if target is not None:
                if target in target_locations or by_location[target].get('expected') != color:
                    raise ValueError('Duplicate destination or unapproved target color')
                target_locations[target] = task
        records.append({'task_id': identity, 'type': kind, 'status': 'prepared',
                        'work_order_ids': deepcopy(work_orders),
                        **{key: deepcopy(task[key]) for key in ('source', 'target', 'color', 'note') if key in task}})
    if len(batches) > 1 or len(hashes) > 1:
        raise ValueError('Repair tasks must share one batch and frozen plan')
    if before.get('plan_sha256') and hashes and before['plan_sha256'] not in hashes:
        raise ValueError('Repair task plan differs from the scene round plan')
    # Clear every authorized source first. Each target must be empty afterward.
    for cabinet, cell in source_locations:
        after['cabinets'][cabinet]['cells'][cell] = 'empty'
        task = source_locations[(cabinet, cell)]
        if task['type'] == 'quarantine':
            after.setdefault('staging_area', []).append({'color': task['color'],
                'source': {'cabinet_id': cabinet, 'cell': cell},
                'task_id': task.get('task_id', task.get('id')),
                'work_order_ids': deepcopy(task['work_order_ids'])})
    for location, task in target_locations.items():
        cabinet, cell = location
        if after['cabinets'][cabinet]['cells'][cell] != 'empty':
            raise ValueError('Destination occupied without an authorized outgoing task')
        after['cabinets'][cabinet]['cells'][cell] = task['color']
    for cabinet, cell in clear_locations:
        after['cabinets'][cabinet]['occluded_cells'].remove(cell)
    result = {'started_at': now(), 'completed': False, 'actions': records,
              'layout': after, 'before_sha256': layout_digest(before), 'after_sha256': layout_digest(after)}
    if before == after:
        result.update(completed=True, scene_changed=False, finished_at=now())
        return result
    # Physical changes happen only here, after the entire batch has passed.
    execution = apply_layout(after, root=root, guard=guard, evidence_dir=evidence_dir, service_call=service_call)
    for action in records:
        if action['status'] == 'prepared':
            action['status'] = 'simulated_action_applied_pending_visual_recheck'
            action['success'] = True
            action['execution_kind'] = 'software_simulation_in_Gazebo'
    result.update(completed=True, scene_changed=True, finished_at=now(),
                  scene_execution=execution, evidence_dir=execution['evidence_dir'])
    (Path(execution['evidence_dir'])/'repair_actions.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    return result
