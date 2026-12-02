#!/usr/bin/env python3
"""Pure warehouse cycle rules: observations -> orders -> tasks -> visual closure.

This module has no file, ROS, network, or simulator access.  Action generation
uses only camera observations and the independent plan.  The scene executor
must validate one before-snapshot, then apply the whole task batch atomically:
clear every relocation/quarantine source before filling relocation/restock
targets.  In particular, two opposite relocations are a swap, not overwrites.
"""
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import math


COLORS = ('red', 'yellow', 'blue', 'green')
CELLS = tuple(f'r{row}c{column}' for row in (1, 2) for column in (1, 2, 3, 4))
KNOWN = (*COLORS, 'empty')
REAL_SOURCES = ('real_robot_camera', 'actual_ros_robot_camera')


def _id(prefix, *parts):
    raw = json.dumps(parts, ensure_ascii=False, sort_keys=True, separators=(',', ':'))
    return prefix+'-'+hashlib.sha256(raw.encode()).hexdigest()[:14]


def _plan(plan):
    cabinets = plan.get('cabinets', {}) if isinstance(plan, dict) else {}
    if set(cabinets) != {'A', 'B'}:
        raise ValueError('Independent plan must define cabinets A and B')
    for name, cabinet in cabinets.items():
        cells = cabinet.get('cells', {})
        if (cabinet.get('qr', 'CAB:'+name) != 'CAB:'+name or set(cells) != set(CELLS)
                or any(value not in KNOWN for value in cells.values())):
            raise ValueError('Independent plan must contain eight valid cells per cabinet')
    return cabinets


def _hash(plan):
    return plan.get('_plan_sha256') or plan.get('plan_sha256') or plan.get('_sha256')


def _source(record):
    return {key:record.get(key) for key in
            ('round_id', 'raw_image', 'sensor_stamp', 'plan_sha256', 'source', 'timestamp')}


def _valid_record(record):
    if not isinstance(record, dict) or record.get('source') not in REAL_SOURCES:
        raise ValueError('Real camera provenance is required; fixture truth is not an observation')
    stamp = record.get('sensor_stamp')
    if isinstance(stamp, bool) or not isinstance(stamp, (float, int)) or not math.isfinite(stamp) or stamp < 0:
        raise ValueError('Finite camera sensor timestamp required')
    if not all(isinstance(record.get(key), str) and record[key] for key in
               ('round_id', 'raw_image', 'plan_sha256', 'timestamp')):
        raise ValueError('Saved image, round, plan digest and wall timestamp are required')
    if record.get('cabinet_id') not in ('A', 'B') or not isinstance(record.get('vision'), dict):
        raise ValueError('Camera cabinet and structured vision result required')


def _latest(observations, *, required=True):
    if not isinstance(observations, (list, tuple)) or (required and not observations):
        raise ValueError('No real camera observations; inventory cannot be inferred from the plan')
    latest = {}
    for record in observations:
        _valid_record(record)
        cabinet = record['cabinet_id']
        previous = latest.get(cabinet)
        # Camera stamps are monotonic in a supported round. A clock reset is
        # explicitly rejected by the later fresh-evidence closure check.
        if previous is None or (record['sensor_stamp'], record['timestamp']) >= (
                previous['sensor_stamp'], previous['timestamp']):
            latest[cabinet] = record
    return latest


def _batch_hash(plan, records):
    expected = _hash(plan)
    hashes = {record['plan_sha256'] for record in records.values()}
    if len(hashes) > 1:
        raise ValueError('Camera observations refer to different frozen plans')
    return expected or next(iter(hashes), None)


def _identity_ok(record, cabinet):
    vision = record['vision']
    return (vision.get('decoded_qr') == 'CAB:'+cabinet and
            vision.get('status') not in ('identity_mismatch', 'ambiguous') and
            vision.get('label_count', 1) == 1)


def _observed(cell):
    value = cell.get('observed', 'unknown') if isinstance(cell, dict) else 'unknown'
    return value if value in KNOWN else 'unknown'


def _make_order(cycle_id, cabinet, cell, kind, expected, observed, record, reason, plan_hash, baseline):
    identity = _id('WO', cycle_id, cabinet, cell, kind)
    return {'id':identity, 'work_order_id':identity, 'cycle_id':cycle_id,
        'cabinet_id':cabinet, 'cell':cell, 'type':kind,
        'expected':expected, 'observed':observed,
        'status':'pending_manual' if kind in ('unknown','unobserved','identity_mismatch','unlocalized','plan_mismatch') else 'open',
        'reason':reason, 'source_evidence':_source(record) if record else None,
        'plan_sha256':plan_hash, 'baseline_sensor_stamp':record['sensor_stamp'] if record else baseline,
        'closure_evidence':None, 'related_action_ids':[]}


def propose_identity_work_orders(record, cycle_id, existing_orders=()):
    """Identity observations use the SAME order schema and stable ID generator.

    UNKNOWN is saved for review in the observation, not turned into shortage or
    wrong-material orders. MISSING additionally requires positive shelf evidence.
    """
    if (record.get('source') != 'native_Gazebo_robot_RGB' or record.get('inspection_id') != cycle_id
            or not record.get('raw_image') or not record.get('plan_sha256')
            or not record.get('observation_id') or not record.get('timestamp')
            or not isinstance(record.get('sensor_stamp'), (int, float))
            or not math.isfinite(record['sensor_stamp']) or record['sensor_stamp'] < 0):
        raise ValueError('身份工单必须关联本轮已保存的真实相机证据')
    orders = []
    for row in record['identity']['results']:
        if row['status'] not in ('WRONG_MATERIAL','MISSING'):continue
        missing=row['status']=='MISSING'
        if missing:
            evidence=row.get('occupancy_evidence',{})
            if not (row.get('occupancy')=='EMPTY' and evidence.get('empty_positive_evidence')
                    and evidence.get('source')=='camera_pixels' and evidence.get('profile') in ('A_blue_bin_shelf_v1','A_configured_bin_shelf_v2')
                    and row.get('observed_location')==row['location_code']
                    and not row.get('actual_material') and not row.get('actual_sku')):
                raise ValueError('缺货工单缺少明确空位像素证据与唯一LOC')
        elif not (row.get('actual_material') and row.get('actual_sku') and row.get('observed_location') == row['location_code']):
            raise ValueError('错料工单缺少唯一位置与物料身份')
        kind='missing' if missing else 'wrong_material'
        order = _make_order(cycle_id, 'A', row['slot_id'], kind, row['expected_sku'],
            'EMPTY' if missing else row['actual_sku'], record, row['reason'], record['plan_sha256'], record['sensor_stamp'])
        order.update(scope='slot_identity', inspection_id=cycle_id, location_code=row['location_code'],
            expected_material=row['expected_material'], actual_material=row['actual_material'],
            expected_sku=row['expected_sku'], actual_sku=row['actual_sku'])
        # A new anomaly after a verified closure is a new episode, not an
        # edit/reopening of the original evidence. Active episodes still dedup.
        closed = [x for x in existing_orders if x.get('scope')=='slot_identity'
                  and x.get('cell')==row['slot_id'] and x.get('type')==kind and x.get('status')=='closed']
        if closed:
            order['id'] = order['work_order_id'] = _id('WO', cycle_id, 'A', row['slot_id'],
                                                       kind, 'episode', len(closed)+1)
            order['previous_order_id'] = closed[-1]['id']
        order['source_evidence'].update({key:record[key] for key in
            ('inspection_id', 'observation_id', 'png_sha256', 'raw_message_sha256')})
        orders.append(order)
    return orders


def reconcile_identity_rechecks(orders, tasks, record):
    """Pure per-order closure rules. Caller has verified native RGB/PNG bytes.

    A new sensor message may have identical pixels in a static scene. Reusing
    a message/observation is forbidden; PNG hash inequality is not freshness.
    """
    result, updated_tasks = deepcopy(orders), deepcopy(tasks)
    ids = record.get('recheck_request_ids', [])
    if (record.get('purpose')!='recheck' or record.get('source')!='native_Gazebo_robot_RGB'
            or not ids or len(set(ids))!=len(ids)):
        raise ValueError('复查必须关联明确的人工申请和真实相机新消息')
    indexed_orders = {x['id']:x for x in result}
    indexed_tasks = {x['id']:x for x in updated_tasks}
    rows = {x['slot_id']:x for x in record['identity']['results']}
    decisions = []
    for request_id in ids:
        task = indexed_tasks.get(request_id)
        if not task or task['status']!='awaiting_camera' or task['work_order_id'] not in indexed_orders:
            raise ValueError('复查申请不存在、已处理或已失效')
        order = indexed_orders[task['work_order_id']]
        if (order['status']=='closed' or record['inspection_id']!=task['inspection_id']
                or record['inspection_id']!=order['inspection_id']):
            raise ValueError('已销项工单或其他轮次不能再次应用本次复查')
        original = order.get('source_evidence') or {}
        boundary = task['camera_boundary']
        stamp, started, received = (record.get(k) for k in
            ('sensor_stamp','acquisition_started_steady_s','received_steady_s'))
        if (any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x)
                for x in (stamp,started,received))
                or stamp <= max(boundary['sensor_floor'], order['baseline_sensor_stamp'])
                or started <= boundary['requested_steady_s'] or received < started
                or not record.get('camera_session_id')
                or record['camera_session_id']!=boundary['camera_session_id']
                or datetime.fromisoformat(record['timestamp']) <= datetime.fromisoformat(task['requested_at'])
                or record['observation_id']==original.get('observation_id')
                or record['raw_image']==original.get('raw_image')
                or record['raw_message_sha256']==original.get('raw_message_sha256')
                or record['plan_sha256']!=task['plan_sha256']
                or record['plan_sha256']!=order['plan_sha256']):
            raise ValueError('未取得申请之后的有效新帧；旧图、时钟回退或采集会话变化不能销项')
        row = rows.get(order['cell'], {})
        comparable = (row.get('observed_location')==task['location_code']==order['location_code']
            and row.get('expected_material')==task['expected_material']==order['expected_material']
            and row.get('expected_sku')==task['expected_sku']==order['expected_sku'])
        verdict = row.get('status') if comparable else 'UNKNOWN'
        if verdict=='MATCH' and (row.get('actual_material')!=task['expected_material']
                                 or row.get('actual_sku')!=task['expected_sku']):
            verdict = 'UNKNOWN'
        if verdict=='MATCH' and order.get('type')=='missing' and row.get('occupancy')!='PRESENT':
            verdict='UNKNOWN'  # Replenishment needs visible occupancy, not identity alone.
        if verdict=='MISSING' and not (row.get('occupancy')=='EMPTY'
                and row.get('occupancy_evidence',{}).get('empty_positive_evidence')):
            verdict='UNKNOWN'
        if verdict not in ('MATCH','WRONG_MATERIAL','MISSING'):
            verdict = 'UNKNOWN'
        evidence = {**_source(record), 'work_order_id':order['id'],
            'original_observation_id':original.get('observation_id'), 'request_id':request_id,
            'recheck_observation_id':record['observation_id'], 'observation_id':record['observation_id'],
            'location_code':task['location_code'], 'expected_material':task['expected_material'],
            'expected_sku':task['expected_sku'], 'actual_material':row.get('actual_material'),
            'actual_sku':row.get('actual_sku'), 'result':verdict,
            'png_sha256':record['png_sha256'], 'raw_message_sha256':record['raw_message_sha256'],
            'requested_at':task['requested_at'], 'rechecked_at':record['timestamp'],
            'evaluated_at':record['evaluated_at'], 'camera_boundary':deepcopy(boundary)}
        order['last_recheck_evidence'] = evidence
        order['recheck_status'] = {'MATCH':'verified','WRONG_MATERIAL':'failed','MISSING':'failed','UNKNOWN':'unknown'}[verdict]
        if verdict=='MATCH':
            order.update(status='closed', closed_at=record['evaluated_at'],
                closure_evidence={**deepcopy(evidence), 'closed_at':record['evaluated_at']},
                recheck_reason='人工申请之后的新原生相机消息，唯一 LOC/MAT 及原计划 SKU 均核验通过。')
        else:
            order.update(status='recheck_failed' if verdict in ('WRONG_MATERIAL','MISSING') else 'recheck_unknown',
                recheck_reason=('复查仍为缺货，保留打开。' if verdict=='MISSING' else
                    '复查仍为错料，保留打开。' if verdict=='WRONG_MATERIAL' else '复查身份未知或证据不足，保留打开；不判缺货。'))
        task.update(status={'MATCH':'passed','WRONG_MATERIAL':'failed','MISSING':'failed','UNKNOWN':'unknown'}[verdict],
                    observation_id=record['observation_id'], evaluated_at=record['evaluated_at'], result=verdict)
        decisions.append({'work_order_id':order['id'],'request_id':request_id,'result':verdict,'status':order['status']})
    return result, updated_tasks, decisions


def propose_work_orders(observations, plan, cycle_id):
    """Create per-slot anomalies from the latest saved actual camera evidence.

    A missing cabinet produces a visibility/manual order, never eight made-up
    shortages. A wrong cabinet QR likewise prevents all slot inventory claims.
    Model choices are deliberately not consulted.
    """
    if not isinstance(cycle_id, str) or not cycle_id:
        raise ValueError('cycle_id is required')
    cabinets = _plan(plan)
    records = _latest(observations)
    plan_hash = _batch_hash(plan, records)
    baseline = max(record['sensor_stamp'] for record in records.values())
    orders = []
    for cabinet in sorted(cabinets):
        record = records.get(cabinet)
        if record is None:
            orders.append(_make_order(cycle_id,cabinet,None,'unobserved',None,'unknown',None,
                '尚无该柜真实观测，不据计划推断缺货；待巡检确认。',plan_hash,baseline))
            continue
        if record['plan_sha256'] != plan_hash:
            orders.append(_make_order(cycle_id,cabinet,None,'plan_mismatch',None,'unknown',record,
                '观测所用台账与本轮批准计划不同，禁止自动整理。',plan_hash,baseline))
            continue
        if not _identity_ok(record,cabinet):
            kind = 'identity_mismatch' if record['vision'].get('decoded_qr') else 'unlocalized'
            orders.append(_make_order(cycle_id,cabinet,None,kind,None,'unknown',record,
                '货柜二维码未唯一匹配，货格身份尚未确认。',plan_hash,baseline))
            continue
        cells = record['vision'].get('cells',{})
        if not any(_observed(cells.get(name)) != 'unknown' for name in CELLS):
            orders.append(_make_order(cycle_id,cabinet,None,'unobserved',None,'unknown',record,
                '整柜货格未观察清楚，不能认定为空或缺货。',plan_hash,baseline))
            continue
        if any(cells.get(name,{}).get('expected',cabinets[cabinet]['cells'][name]) !=
               cabinets[cabinet]['cells'][name] for name in CELLS):
            orders.append(_make_order(cycle_id,cabinet,None,'plan_mismatch',None,'unknown',record,
                '保存观测中的格子期望与独立计划冲突，待核查。',plan_hash,baseline))
            continue
        for name in CELLS:
            expected = cabinets[cabinet]['cells'][name]
            actual = _observed(cells.get(name))
            if actual == expected:
                continue
            if actual == 'unknown':
                kind, reason = 'unknown','货格不可读；未知不能当空，不生成自动补货或搬移。'
            elif actual == 'empty':
                kind, reason = 'missing','明确观察到空背景，但计划要求有货。'
            elif expected == 'empty':
                kind, reason = 'unexpected','计划为空，实际有已识别彩色货物。'
            else:
                kind, reason = 'misplaced','实际颜色与该货格批准类别不符。'
            orders.append(_make_order(cycle_id,cabinet,name,kind,expected,actual,record,
                                      reason,plan_hash,baseline))
    return orders


def build_repair_tasks(work_orders, observations, plan):
    """Build one atomic action batch from known, source-linked slot anomalies.

    Prefer relocating an observed misplaced color into an observed shortage of
    that color. Only unfilled confirmed target slots become restock tasks;
    unused observed sources become quarantine tasks. Unknown/identity cases
    are manual_review and never automatic action sources or destinations.
    """
    cabinets = _plan(plan)
    records = _latest(observations)
    plan_hash = _batch_hash(plan,records)
    if not isinstance(work_orders,list):
        raise ValueError('work_orders must be a list')
    active = [order for order in work_orders if order.get('status') != 'closed']
    by_location, manual = {}, []
    # A visible empty destination alone does not prove a global color deficit:
    # an unread slot elsewhere might contain a misplaced item of that color.
    # Known relocations may proceed, but automatic replenishment requires the
    # entire two-cabinet inventory to have been observed completely.
    inventory_complete = all(
        cabinet in records and _identity_ok(records[cabinet],cabinet)
        and records[cabinet]['plan_sha256']==plan_hash
        and records[cabinet]['vision'].get('complete') is True
        and set(records[cabinet]['vision'].get('cells',{}))==set(CELLS)
        and all(_observed(records[cabinet]['vision']['cells'][name])!='unknown' for name in CELLS)
        for cabinet in cabinets)
    for order in active:
        cabinet, cell = order.get('cabinet_id'),order.get('cell')
        record = records.get(cabinet)
        valid = (order.get('type') in ('misplaced','missing','unexpected') and
            cabinet in cabinets and cell in CELLS and record is not None and
            _identity_ok(record,cabinet) and record['plan_sha256']==plan_hash and
            order.get('source_evidence') == _source(record) and
            _observed(record['vision'].get('cells',{}).get(cell)) == order.get('observed') and
            cabinets[cabinet]['cells'][cell] == order.get('expected') and
            order.get('observed') in KNOWN and order.get('observed') != order.get('expected'))
        if not valid:
            manual.append(order)
        else:
            location = (cabinet,cell)
            if location in by_location:
                raise ValueError('Multiple work orders target the same slot; refusing ambiguous batch')
            by_location[location] = order
    # A stable work-order ID may reopen in the same cycle. New camera evidence
    # must produce a new action batch rather than reuse the old execution ID.
    batch = _id('BATCH', sorted((order.get('id',order.get('work_order_id')),
        (order.get('source_evidence') or {}).get('round_id'),
        (order.get('source_evidence') or {}).get('raw_image'),
        (order.get('source_evidence') or {}).get('sensor_stamp')) for order in active))
    tasks = []
    def location(key):
        return {'cabinet_id':key[0],'cell':key[1]}
    def condition(key):
        order = by_location[key]
        return {**location(key),'observed':order['observed'],'expected':order['expected'],
                'source_evidence':deepcopy(order['source_evidence'])}
    def task(kind, source=None, target=None, color=None, orders=(), preconditions=(),reason=''):
        order_ids = sorted({order.get('id',order.get('work_order_id')) for order in orders})
        identity = _id('TASK',batch,kind,source,target,color,order_ids)
        result = {'id':identity,'task_id':identity,'batch_id':batch,'type':kind,'status':'pending',
            'work_order_ids':order_ids,'preconditions':list(preconditions),'reason':reason,
            'plan_sha256':plan_hash,'execution_semantics':'atomic_batch_before_snapshot'}
        if source is not None: result['source'] = source
        if target is not None: result['target'] = target
        if color is not None: result['color'] = color
        tasks.append(result)
    sources = {color:sorted(key for key,order in by_location.items() if order['observed']==color) for color in COLORS}
    targets = {color:sorted(key for key,order in by_location.items() if order['expected']==color) for color in COLORS}
    consumed_sources, filled_targets = set(),set()
    for color in COLORS:
        for source,target in zip(sources[color],targets[color]):
            consumed_sources.add(source);filled_targets.add(target)
            task('relocate',location(source),location(target),color,
                (by_location[source],by_location[target]),(condition(source),condition(target)),
                '优先使用巡检实际发现的同色错位货物归位，避免不必要补货。')
    # Every wrong occupied source is cleared before ANY destination is filled.
    # Executor must use execution_semantics, not blindly process this list one
    # item at a time; a swap intentionally contains opposite relocations.
    for source in sorted(by_location):
        order = by_location[source]
        if order['observed'] in COLORS and source not in consumed_sources:
            task('quarantine',location(source),None,order['observed'],(order,),(condition(source),),
                 '已观察的多余或无法匹配缺位的货物移入软件暂存清单，不静默删除。')
    for target in sorted(by_location):
        order = by_location[target]
        if order['expected'] in COLORS and target not in filled_targets:
            if inventory_complete:
                task('restock',None,location(target),order['expected'],(order,),(condition(target),),
                     '仅补齐完整盘点后确认、无法由本批错位货物满足的目标格。')
            else:
                task('manual_review',None,location(target),None,(order,),(condition(target),),
                     '该格已确认为空，但其他货格尚未知，不能确定全仓短缺；先复查，不自动补货。')
    for order in sorted(manual,key=lambda x:x.get('id',x.get('work_order_id',''))):
        task('manual_review',None,None,None,(order,),(),
             order.get('reason') or '缺少可执行的真实观测前置条件，保留人工处理。')
    return tasks


def reconcile_work_orders(orders, recheck_observations, plan, repair_actions):
    """Only this function closes orders, using new complete camera evidence.

    A successful simulated action, model continue, or repeated old frame is
    never enough. Manual correction may also be closed by a proper fresh visual
    recheck; it does not need a fabricated automatic repair action.
    """
    cabinets = _plan(plan)
    records = _latest(recheck_observations,required=False)
    result = deepcopy(orders)
    actions = repair_actions or []
    for order in result:
        if order.get('status') == 'closed':
            continue
        cabinet = order.get('cabinet_id')
        record = records.get(cabinet)
        rejection = None
        original = order.get('source_evidence') or {}
        expected_hash = order.get('plan_sha256') or original.get('plan_sha256')
        if cabinet not in cabinets or record is None:
            rejection = '没有该柜新的真实复查观测。'
        elif expected_hash != record['plan_sha256'] or (_hash(plan) and _hash(plan)!=record['plan_sha256']):
            rejection = '复查使用不同计划，不能关闭原计划异常。'
        elif order.get('type') == 'plan_mismatch':
            rejection = '原始计划冲突需人工核实，不能通过自动整理销项。'
        elif not _identity_ok(record,cabinet):
            rejection = '复查未唯一确认正确货柜码。'
        elif record['sensor_stamp'] <= order.get('baseline_sensor_stamp',original.get('sensor_stamp',-1)):
            rejection = '复查传感器时间未晚于首次观察，旧帧不能销项。'
        elif (record['round_id'],record['raw_image']) == (original.get('round_id'),original.get('raw_image')):
            rejection = '复查仍引用首次图像，不能作为新证据。'
        else:
            cells = record['vision'].get('cells',{})
            if (not record['vision'].get('complete') or set(cells)!=set(CELLS)
                    or any(_observed(cells[name])=='unknown' for name in CELLS)):
                rejection = '复查仍有未知或不完整货格，保留未销项。'
            elif any(cells[name].get('expected')!=cabinets[cabinet]['cells'][name] for name in CELLS):
                rejection = '复查格子期望与独立计划不一致。'
            else:
                names = (order['cell'],) if order.get('cell') in CELLS else CELLS
                if any(_observed(cells[name])!=cabinets[cabinet]['cells'][name] for name in names):
                    rejection = '对应货格仍不符合原计划，模拟动作成功不等于整改通过。'
        if rejection:
            order['recheck_status'] = 'not_closed'
            order['recheck_reason'] = rejection
            if record is not None:
                order['last_recheck_evidence'] = _source(record)
            continue
        identity = order.get('id',order.get('work_order_id'))
        related = [action.get('task_id',action.get('id')) for action in actions
                   if identity in action.get('work_order_ids',[]) and
                   (action.get('success') is True or action.get('status') in ('succeeded','completed','applied'))]
        order.update(status='closed',closed_at=record['timestamp'],closure_evidence=_source(record),
            related_action_ids=[value for value in related if value],recheck_status='verified',
            recheck_reason='正确货柜、同一计划、新传感器帧及完整视觉复查证实对应货格已恢复。')
    return result
