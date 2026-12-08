"""W2.67-22 rule-based recheck intent resolver.

Pure Python standard library only: no DOM, HTTP, ROS or LLM calls.

The resolver only parses and validates an operator recheck request against a
provided inventory context and status snapshot.  The lead owns run/source-task
binding, map/mode/backend one-use preview, PATROL preview/start by internal id,
Nav2 costs/legs, and result/photo matching.
"""

import re

_SCHEMA = "w26722.recheck_intent.v1"
_PARSER = "RULES"

_UNRESOLVED = frozenset(("UNOBSERVED", "PENDING", "REVIEW_REQUIRED"))
_SOURCES = frozenset(("LIVE_ARUCO", "MOCK"))

_SLOT_RE = re.compile(
    r"(?<![A-Za-z0-9_-])([A-Za-z0-9]+(?:-[A-Za-z0-9]+){2,})(?![A-Za-z0-9_-])"
)
_RACK_RE = re.compile(
    r"(?<![A-Za-z0-9_-])([A-Za-z]{1,8}[0-9]{1,6})(?![A-Za-z0-9_-])"
)
_COUNT_RE = re.compile(r"([0-9]+|[一二两三四五六七八九十])\s*个")
_RACK_WORD_RE = re.compile(r"\s*(?:货架|架)")

_NO_HOME_RES = (
    re.compile(r"不(?:需要|要|需|用|必)?(?:返回|回到|回)\s*(?:HOME|home|Home|家|原点)"),
    re.compile(r"(?:留在|停在|呆在)\s*原地"),
    re.compile(r"(?:无需|不必)(?:返回|回)"),
)

_UNSUPPORTED_ACTIONS = ("搬", "移动", "移箱", "取货", "卸货", "装货", "清扫", "开门")

_UNRESOLVED_WORDS = (
    "尚未确认",
    "尚未解决",
    "未解决",
    "未确认",
    "待确认",
    "待复核",
    "未复核",
    "漏检",
    "待检",
    "未检",
    "异常",
    "问题",
    "不符",
)
_REASON_WORDS = (
    ("标记缺失", "NO_MARKER"), ("没有标记", "NO_MARKER"), ("无标记", "NO_MARKER"),
    ("识别不到", "NO_MARKER"), ("未识别", "NO_MARKER"),
    ("遮挡", "OCCLUDED"), ("被挡", "OCCLUDED"), ("挡住", "OCCLUDED"),
    ("未观察", "NOT_OBSERVED"), ("未观测", "NOT_OBSERVED"), ("没观察到", "NOT_OBSERVED"),
    ("占用不一致", "OCCUPANCY_MISMATCH"), ("占用不符", "OCCUPANCY_MISMATCH"),
    ("错位", "WRONG_LOCATION"), ("找不到", "MISSING_ITEM"),
    ("不见了", "MISSING_ITEM"), ("缺失", "MISSING_ITEM"),
)
_ANOMALY_CODES = frozenset(('WRONG_LOCATION', 'OCCUPANCY_MISMATCH', 'MISSING_ITEM'))

_CN_NUM = {
    "一": 1,
    "二": 2,
    "两": 2,
    "三": 3,
    "四": 4,
    "五": 5,
    "六": 6,
    "七": 7,
    "八": 8,
    "九": 9,
    "十": 10,
}


def _fail(message):
    raise ValueError(message)


def _require_dict(value, label):
    if not isinstance(value, dict):
        _fail("%s格式无效" % label)
    return value


def _require_list(value, label):
    if not isinstance(value, list):
        _fail("%s格式无效" % label)
    return value


def _require_text(value, label):
    if not isinstance(value, str) or not value.strip():
        _fail("%s不能为空" % label)
    return value.strip()


def _load_catalog(context):
    raw_slots = _require_list(context.get("slots"), "上下文货位")
    if not raw_slots:
        _fail("上下文货位为空")

    catalog = []
    seen = set()
    for raw in raw_slots:
        row = _require_dict(raw, "上下文货位")
        slot_id = _require_text(row.get("slot_id"), "货位ID")
        rack_id = _require_text(row.get("rack_id"), "货架ID")
        key = slot_id.casefold()
        if key in seen:
            _fail("货位ID重复")
        seen.add(key)
        catalog.append({"slot_id": slot_id, "rack_id": rack_id})
    return catalog


def _load_snapshot(snapshot, catalog_keys):
    raw_slots = _require_list(snapshot.get("slots"), "快照货位")
    rows = {}
    for raw in raw_slots:
        row = _require_dict(raw, "快照货位")
        slot_id = _require_text(row.get("slot_id"), "快照货位ID")
        status = _require_text(row.get("status"), "货位状态")
        reason = row.get("reason", "")
        if reason is None:
            reason = ""
        if not isinstance(reason, str):
            _fail("货位原因格式无效")
        key = slot_id.casefold()
        if key in rows:
            _fail("快照货位重复")
        if key not in catalog_keys:
            _fail("快照包含未知货位")
        reasons = row.get("reasons", [])
        if not isinstance(reasons, list) or any(not isinstance(value, str) or not value.strip() for value in reasons):
            _fail("货位原因集合格式无效")
        rows[key] = {"status": status, "reason": reason,
                     "reasons": sorted({value.strip().upper() for value in reasons} |
                                       ({reason.strip().upper()} if reason.strip() else set()))}
    return rows


def _load_stations(context, catalog_keys):
    raw_stations = _require_list(context.get("stations"), "站点")
    stations = []
    seen_ids = set()
    for raw in raw_stations:
        row = _require_dict(raw, "站点")
        station_id = _require_text(row.get("id"), "站点ID")
        internal_id = _require_text(row.get("internal_id"), "站点内部ID")
        raw_slot_ids = _require_list(row.get("slot_ids"), "站点货位")

        slot_ids = []
        local = set()
        for raw_slot_id in raw_slot_ids:
            slot_id = _require_text(raw_slot_id, "站点货位ID")
            key = slot_id.casefold()
            if key in local:
                _fail("站点货位重复")
            if key not in catalog_keys:
                _fail("站点包含未知货位")
            local.add(key)
            slot_ids.append(catalog_keys[key])

        station_key = station_id.casefold()
        if station_key in seen_ids:
            _fail("站点ID重复")
        seen_ids.add(station_key)
        stations.append({"id": station_id, "internal_id": internal_id, "slot_ids": slot_ids})
    return stations


def _check_text_guards(text):
    for pattern in _NO_HOME_RES:
        if pattern.search(text):
            _fail("不支持不返回HOME")
    for action in _UNSUPPORTED_ACTIONS:
        if action in text:
            _fail("不支持该动作")
    if not any(word in text for word in ("复核", "补检", "重检", "检查")):
        _fail("仅支持复核或补检")


def _detect_reason_filter(text):
    found = set()
    masked = text
    for word, reason in sorted(_REASON_WORDS, key=lambda item: -len(item[0])):
        if word in masked:
            found.add(reason)
            masked = masked.replace(word, ' ' * len(word))
    if found and any(word in text for word in ('不要', '不是', '排除', '不包括', '无需')):
        _fail("不支持否定原因筛选")
    return found


def _has_unresolved_filter(text):
    return any(word in text for word in _UNRESOLVED_WORDS)


def _reason_matches(reason_filter, row):
    values = set(row['reasons'])
    if 'UNOBSERVED' in values:
        values.add('NOT_OBSERVED')
    if 'OCCLUSION' in values:
        values.add('OCCLUDED')
    return bool(reason_filter & values)


def _parse_count(text, max_count=4):
    values = set()
    for match in _COUNT_RE.finditer(text):
        token = match.group(1)
        if token.isdigit():
            count = int(token)
        else:
            count = _CN_NUM[token]
        values.add(count)
    if not values:
        return None
    if len(values) > 1:
        _fail("数量不明确")
    count = values.pop()
    if count < 1 or count > max_count:
        _fail("数量不支持")
    return count


def _mask(text, spans):
    chars = list(text)
    for start, end in spans:
        for index in range(start, end):
            chars[index] = " "
    return "".join(chars)


def _extract_explicit_slots(text, catalog_keys):
    slots = []
    seen = set()
    spans = []
    for match in _SLOT_RE.finditer(text):
        token = match.group(1)
        key = token.casefold()
        spans.append((match.start(), match.end()))
        if key not in catalog_keys:
            _fail("未知货位")
        if key in seen:
            _fail("货位ID重复")
        seen.add(key)
        slots.append(catalog_keys[key])
    return slots, spans


def _extract_rack(text, catalog):
    rack_map = {}
    for row in catalog:
        rack_map.setdefault(row["rack_id"].casefold(), row["rack_id"])

    hits = []
    seen = set()
    for match in _RACK_RE.finditer(text):
        token = match.group(1)
        key = token.casefold()
        if key in rack_map:
            rack_id = rack_map[key]
            if key not in seen:
                seen.add(key)
                hits.append(rack_id)
            continue
        if _RACK_WORD_RE.match(text, match.end()):
            _fail("未知货架")
    if len(hits) > 1:
        _fail("货架选择不明确")
    if not hits:
        return None
    return hits[0]


def _select_stations(stations, selected):
    slot_sets = [frozenset(slot_id.casefold() for slot_id in station["slot_ids"]) for station in stations]
    remaining = set(slot_id.casefold() for slot_id in selected)
    assigned = {}

    for slot_id in selected:
        key = slot_id.casefold()
        candidates = [index for index, slots in enumerate(slot_sets) if key in slots]
        if not candidates:
            _fail("货位未被站点覆盖")
        candidates.sort(key=lambda index: (-len(remaining & slot_sets[index]), index))
        assigned[key] = candidates[0]
        remaining.discard(key)

    groups = [[] for _ in stations]
    for slot_id in selected:
        groups[assigned[slot_id.casefold()]].append(slot_id)

    result = []
    for index, station in enumerate(stations):
        if groups[index]:
            result.append(
                {
                    "id": station["id"],
                    "internal_id": station["internal_id"],
                    "slot_ids": groups[index],
                }
            )
    return result


class NoRecheckTargets(ValueError):
    def __init__(self, intent):
        super().__init__("没有需要复核的货位")
        self.intent = intent


def resolve_intent(text, context, snapshot):
    """Resolve a Chinese recheck request into a deterministic intent object.

    Raises ValueError with a short Chinese message for unsupported, ambiguous,
    inconsistent, or uncovered requests.
    """

    if not isinstance(text, str) or not text.strip():
        _fail("请求文本为空")

    ctx = _require_dict(context, "上下文")
    snap = _require_dict(snapshot, "快照")

    run_id = _require_text(ctx.get("run_id"), "run_id")
    snapshot_run_id = _require_text(snap.get("run_id"), "快照run_id")
    if run_id != snapshot_run_id:
        _fail("run_id 不匹配")

    task_id = _require_text(snap.get("task_id"), "task_id")
    source = _require_text(snap.get("source"), "快照来源").upper()
    if source not in _SOURCES:
        _fail("不支持的快照来源")

    catalog = _load_catalog(ctx)
    catalog_keys = {row["slot_id"].casefold(): row["slot_id"] for row in catalog}
    snapshot_rows = _load_snapshot(snap, catalog_keys)
    stations = _load_stations(ctx, catalog_keys)

    _check_text_guards(text)

    reason_filter = _detect_reason_filter(text)
    explicit_slots, explicit_spans = _extract_explicit_slots(text, catalog_keys)
    masked = _mask(text, explicit_spans)
    rack_id = _extract_rack(masked, catalog)
    if rack_id is not None and explicit_slots:
        _fail("请使用明确货位或单个货架筛选，不要混合两种条件")

    all_scope = (not explicit_slots and rack_id is None
                 and (_has_unresolved_filter(text) or bool(reason_filter)))
    count = (_parse_count(text, max_count=max(4, len(catalog)) if all_scope else 4)
             if (rack_id is not None or explicit_slots or all_scope) else None)
    if explicit_slots and rack_id is None and count is not None:
        if count != len(explicit_slots):
            _fail("匹配货位数量不符")

    # A negative exact match is meaningful only for slots covered by this
    # task's verified inventory.  Never treat absent data as "no anomaly".
    if explicit_slots:
        scope = explicit_slots
    elif rack_id is not None:
        scope = [row['slot_id'] for row in catalog
                 if row['rack_id'].casefold() == rack_id.casefold()]
    elif all_scope:
        scope = [row['slot_id'] for row in catalog if row['slot_id'].casefold() in snapshot_rows]
    else:
        scope = []
    relevant = [slot for slot in scope if slot.casefold() in snapshot_rows
                and snapshot_rows[slot.casefold()]['status'].strip().upper() in _UNRESOLVED]
    if reason_filter and any(not snapshot_rows[slot.casefold()]['reasons'] for slot in relevant):
        _fail('货位原因数据不完整，无法精确筛选')
    if reason_filter & _ANOMALY_CODES:
        coverage = snap.get('reason_coverage')
        if (snap.get('reason_source') != 'INVENTORY_ANOMALIES' or not isinstance(coverage, list)
                or any(not isinstance(value, str) for value in coverage)
                or not {slot.casefold() for slot in relevant} <= {value.casefold() for value in coverage}):
            _fail('异常原因来源缺失或覆盖不完整，无法精确筛选')

    target_results = []

    for slot_id in explicit_slots:
        row = snapshot_rows.get(slot_id.casefold())
        if row is None:
            _fail("缺少观察记录")
        status = row["status"].strip().upper()
        target = {"slot_id": slot_id, **row, "disposition": "PLANNED"}
        if status in ("OCCUPIED", "EMPTY"):
            target.update(disposition="SKIPPED", skip_reason="ALREADY_CONFIRMED")
        elif status not in _UNRESOLVED:
            _fail("货位状态无效：%s" % slot_id)
        elif reason_filter and not _reason_matches(reason_filter, row):
            target.update(disposition="SKIPPED", skip_reason="REASON_MISMATCH")
        target_results.append(target)

    if rack_id is not None:
        if not _has_unresolved_filter(text) and not reason_filter:
            _fail("货架选择不明确")

        rack_candidates = []
        rack_key = rack_id.casefold()
        for row in catalog:
            if row["rack_id"].casefold() != rack_key:
                continue
            key = row["slot_id"].casefold()
            snapshot_row = snapshot_rows.get(key)
            if snapshot_row is None:
                _fail("缺少观察记录")
            if snapshot_row["status"].strip().upper() not in _UNRESOLVED:
                continue
            if reason_filter and not _reason_matches(reason_filter, snapshot_row):
                continue
            rack_candidates.append(row["slot_id"])

        if count is not None:
            if len(rack_candidates) != count:
                _fail("匹配货位数量不符")
        elif not rack_candidates:
            _fail("没有需要复核的货位")

        target_results = [
            {"slot_id": slot_id, **snapshot_rows[slot_id.casefold()], "disposition": "PLANNED"}
            for slot_id in rack_candidates
        ]

    if not explicit_slots and rack_id is None:
        if not all_scope:
            if "货位" in text or "货架" in text:
                _fail("不支持的货位选择")
            _fail("缺少货位选择")
        all_candidates = []
        for slot_id in scope:
            snapshot_row = snapshot_rows[slot_id.casefold()]
            if snapshot_row["status"].strip().upper() not in _UNRESOLVED:
                continue
            if reason_filter and not _reason_matches(reason_filter, snapshot_row):
                continue
            all_candidates.append(slot_id)
        if count is not None and len(all_candidates) != count:
            _fail("匹配货位数量不符")
        target_results = [
            {"slot_id": slot_id, **snapshot_rows[slot_id.casefold()], "disposition": "PLANNED"}
            for slot_id in all_candidates
        ]

    targets = [
        {key: row[key] for key in ("slot_id", "status", "reason", "reasons")}
        for row in target_results if row["disposition"] == "PLANNED"
    ]
    station_entries = _select_stations(stations, [row["slot_id"] for row in targets])

    intent = {
        "schema": _SCHEMA,
        "parser": _PARSER,
        "run_id": run_id,
        "source_task_id": task_id,
        "return_home": True,
        "reason_filters": sorted(reason_filter),
        "requested_count": count if count is not None else len(target_results),
        "target_results": target_results,
        "targets": targets,
        "stations": station_entries,
    }
    if not targets:
        raise NoRecheckTargets(intent)
    return intent
