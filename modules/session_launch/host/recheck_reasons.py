"""Bind complete anomaly reasons to one task's observation snapshot.

Unusable inventory leaves the snapshot unchanged: callers can still request
generic rechecks, but may not infer a negative result for an exact anomaly.
"""
import re


def _code(value):
    if not isinstance(value, str) or not value.strip():
        return None
    result = re.sub(r'[^A-Za-z0-9]+', '_', value).strip('_').upper()
    return result or None


def merge(snapshot, inventory):
    """Enrich a snapshot only when identity, coverage and all entries validate.

    ``target_slots`` defines the task's coverage, not every slot in a map.
    An explicit empty anomalies list means no anomalies; a missing list does
    not. Unknown, malformed, duplicate or out-of-coverage entries invalidate
    the complete source rather than silently disappearing.
    """
    if not isinstance(snapshot, dict) or not isinstance(inventory, dict):
        return snapshot
    if (not snapshot.get('run_id') or not snapshot.get('task_id')
            or (snapshot.get('run_id'), snapshot.get('task_id'), snapshot.get('source'))
            != (inventory.get('run_id'), inventory.get('task_id'), inventory.get('source'))
            or snapshot.get('source') not in ('LIVE_ARUCO', 'MOCK')):
        return snapshot
    rows, slots, coverage, anomalies = (snapshot.get('slots'), inventory.get('slots'),
                                         inventory.get('target_slots'), inventory.get('anomalies'))
    if not isinstance(rows, list) or not rows or not isinstance(slots, list) or not slots:
        return snapshot
    if not isinstance(coverage, list) or not coverage or not isinstance(anomalies, list):
        return snapshot

    def ids(items):
        if any(not isinstance(x, str) or not x.strip() for x in items):
            return None
        result = [x.strip() for x in items]
        if len({x.casefold() for x in result}) != len(result):
            return None
        return result

    if any(not isinstance(row, dict) for row in rows + slots):
        return snapshot
    row_ids = ids([row.get('slot_id') for row in rows])
    inv_ids = ids([row.get('slot_id') for row in slots])
    covered_ids = ids(coverage)
    if row_ids is None or inv_ids is None or covered_ids is None:
        return snapshot
    row_map = {x.casefold(): x for x in row_ids}
    inv_set = {x.casefold() for x in inv_ids}
    covered = {x.casefold() for x in covered_ids}
    if not covered <= inv_set or not covered <= set(row_map):
        return snapshot

    found = {slot: set() for slot in covered}
    for item in anomalies:
        if not isinstance(item, dict):
            return snapshot
        state = item.get('status')
        if state is not None and not isinstance(state, str):
            return snapshot
        slot = next((item.get(k) for k in ('observed_slot', 'slot_id', 'plan_slot', 'slot')
                     if item.get(k) is not None), None)
        reason = _code(item.get('reason') or item.get('type') or item.get('code') or item.get('kind'))
        if not isinstance(slot, str) or slot.strip().casefold() not in covered or not reason:
            return snapshot
        if isinstance(state, str) and state.strip().upper() in ('RESOLVED', 'OK', 'NONE'):
            continue
        found[slot.strip().casefold()].add(reason)

    result = []
    for row in rows:
        primary = row.get('reason')
        if primary is not None and not isinstance(primary, str):
            return snapshot
        previous = row.get('reasons', [])
        if not isinstance(previous, list) or any(not isinstance(x, str) or not _code(x) for x in previous):
            return snapshot
        key = row['slot_id'].strip().casefold()
        reasons = {_code(x) for x in previous}
        if _code(primary):
            reasons.add(_code(primary))
        reasons.update(found.get(key, ()))
        result.append({**row, 'reasons': sorted(reasons)})
    return {**snapshot, 'slots': result, 'reason_source': 'INVENTORY_ANOMALIES',
            'reason_coverage': sorted(row_map[x] for x in covered)}
