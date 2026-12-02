"""Pixel-geometry association and independent demo ledger comparison.

Input is the existing decoder's global image quads, never Gazebo Scene or the
scene editor's slot/box dictionary. No occupancy or quantity claim is made.
The mounting contract is MAT above LOC in the same column at inspection_a.
It is intentionally conservative: ambiguous or missing evidence stays UNKNOWN.
"""
from collections import Counter
from copy import deepcopy
import math


ASSOCIATION = {
    'version': 'loc_axes_v1',
    'description': 'MAT above its LOC in the same image column; QR edge-normalized distances',
    'max_horizontal_edges': .8,
    'vertical_edges': [-3.2, -.55],
    'edge_ratio': [.55, 1.8],
    'scope': 'A-01/A-02 front view only; not a general rack calibration',
}


def validate_ledger(ledger):
    if (ledger.get('schema_version') != 1 or ledger.get('scope') != 'demonstration_only_not_actual_inventory'
            or not ledger.get('plan_id') or not isinstance(ledger.get('materials'), dict)
            or not isinstance(ledger.get('slots'), list) or not ledger['slots']):
        raise ValueError('需要独立的演示 SKU 台账')
    materials = ledger['materials']
    for code, material in materials.items():
        if not code.startswith('MAT:') or not material.get('sku', '').startswith('SKU-'):
            raise ValueError('台账物料身份无效')
    names, locs = set(), set()
    for slot in ledger['slots']:
        name, loc, mat = slot['slot_id'], slot['location_code'], slot['expected_material']
        if (name in names or loc in locs or loc != 'LOC:'+name or mat not in materials
                or materials[mat]['sku'] != slot['expected_sku']):
            raise ValueError('货位或预期 MAT / SKU 不一致')
        names.add(name);locs.add(loc)
    if names != {'A-01', 'A-02'}:
        raise ValueError('当前身份核验只支持 A-01/A-02')
    return ledger


def _geometry(item, resolution):
    points = item.get('corners')
    if not isinstance(points, (list, tuple)) or len(points) != 4:
        return None
    try:
        p = [[float(x), float(y)] for x, y in points]
    except (TypeError, ValueError):
        return None
    width, height = resolution
    if any(not math.isfinite(v) for xy in p for v in xy) or any(
            not (0 <= x < width and 0 <= y < height) for x, y in p):
        return None
    # OpenCV returns TL, TR, BR, BL. Preserve the observed marker's own axes.
    u = [(p[1][i]-p[0][i]+p[2][i]-p[3][i])/2 for i in (0, 1)]
    v = [(p[3][i]-p[0][i]+p[2][i]-p[1][i])/2 for i in (0, 1)]
    area = u[0]*v[1]-u[1]*v[0]
    if area < 25 or math.hypot(*u) < 5 or math.hypot(*v) < 5:
        return None
    return {'center': [sum(x[i] for x in p)/4 for i in (0, 1)],
            'u': u, 'v': v, 'area': area,
            'edge_px': (math.hypot(*u)+math.hypot(*v))/2, 'corners': p}


def evaluate_identity(decoded, ledger, resolution=(960, 540)):
    """Return conservative two-slot observations; list ordering has no meaning."""
    validate_ledger(ledger)
    records = [deepcopy(x) for x in decoded if isinstance(x, dict) and isinstance(x.get('text'), str)]
    # Canonical diagnostics too: changing decoder enumeration must not change
    # either the decision or its saved association record.
    records.sort(key=lambda x: (x['text'], repr(x.get('corners'))))
    frequencies = Counter(x['text'] for x in records)
    geometry = [_geometry(x, resolution) for x in records]
    loc_indices = [i for i, x in enumerate(records) if x['text'].startswith('LOC:')]
    mat_indices = [i for i, x in enumerate(records) if x['text'].startswith('MAT:')]
    results, candidate_uses = [], Counter()
    for slot in ledger['slots']:
        row = {**deepcopy(slot), 'actual_material': None, 'actual_sku': None,
               'observed_location': None, 'status': 'UNKNOWN', 'reason': '',
               'occupancy': 'UNKNOWN', 'quantity': None, 'decoder_confidence': None,
               'geometry': {'rule': ASSOCIATION['version'], 'candidates': []},
               'work_order_ids': []}
        locations = [i for i in loc_indices if records[i]['text'] == slot['location_code']]
        if len(locations) != 1 or geometry[locations[0]] is None:
            row['reason'] = 'LOC 未唯一解码或角点无效；不按计划补齐位置身份'
            results.append(row);continue
        index = locations[0];anchor = geometry[index]
        row['observed_location'] = records[index]['text']
        row['geometry']['loc'] = deepcopy(anchor)
        # Two LOCs must have distinct, non-overlapping image columns. A wrong
        # or unreadable location code cannot be silently replaced by a plan slot.
        if any(i != index and geometry[i] and
               abs(geometry[i]['center'][0]-anchor['center'][0]) <
               .8*(geometry[i]['edge_px']+anchor['edge_px']) for i in loc_indices):
            row['reason'] = 'LOC 列边界重叠，货位归属不确定'
            results.append(row);continue
        eligible = []
        for i in mat_indices:
            other = geometry[i]
            if other is None:continue
            dx, dy = [other['center'][k]-anchor['center'][k] for k in (0, 1)]
            u, v, det = anchor['u'], anchor['v'], anchor['area']
            across = (dx*v[1]-dy*v[0])/det
            down = (u[0]*dy-u[1]*dx)/det
            ratio = other['edge_px']/anchor['edge_px']
            accepted = (abs(across) <= ASSOCIATION['max_horizontal_edges']
                        and ASSOCIATION['vertical_edges'][0] <= down <= ASSOCIATION['vertical_edges'][1]
                        and ASSOCIATION['edge_ratio'][0] <= ratio <= ASSOCIATION['edge_ratio'][1])
            row['geometry']['candidates'].append({'text': records[i]['text'], 'index': i,
                'across_edges': across, 'down_edges': down, 'edge_ratio': ratio, 'accepted': accepted})
            if accepted:eligible.append(i)
        if len(eligible) != 1:
            row['reason'] = 'MAT 未读到或同列候选不唯一；缺少空位视觉证据，不能判 MISSING'
        else:
            i = eligible[0];code = records[i]['text']
            row['geometry']['material'] = deepcopy(geometry[i])
            row['geometry']['material_index'] = i
            candidate_uses[i] += 1
            row['actual_material'] = code
            if frequencies[code] != 1:
                row['reason'] = 'MAT 身份重复，不能确定唯一周转箱'
            elif code not in ledger['materials']:
                row['reason'] = '已扫码，但物料尚未登记于独立台账'
            else:
                row['actual_sku'] = ledger['materials'][code]['sku']
                row['status'] = 'MATCH' if (code == slot['expected_material'] and
                    row['actual_sku'] == slot['expected_sku']) else 'WRONG_MATERIAL'
                row['reason'] = '像素角点归属唯一，MAT / SKU 与独立台账'+('一致' if row['status']=='MATCH' else '不符')
        results.append(row)
    for row in results:
        if candidate_uses[row['geometry'].get('material_index')] > 1:
            row.update(status='UNKNOWN', actual_sku=None, reason='同一 MAT 几何候选落入多个货位')
    return {'schema_version': 1, 'association_rule': deepcopy(ASSOCIATION), 'results': results,
            'decoded': records, 'empty_detection': 'NOT_IMPLEMENTED', 'quantity': None,
            'confidence_note': 'OpenCV QR decoder provides no calibrated identity probability',
            'truth_used_for_recognition': False}
