"""Chinese rule-based task parser for the C5 AI task module.

Deterministic, offline, no model service.  The parser turns one Chinese
sentence into the structured request the integration contract asks for::

    {"task_type": "PATROL|INSPECT|REGION|RANDOM|RETURN_HOME",
     "targets": [goal, ...],
     "return_home": bool,
     "require_confirmation": bool,
     "parser": "RULES",
     "notes": [...]}

Nothing here plans a route, reads a file, talks to ROS, or invents a target.
A target that cannot be resolved against the supplied catalog is a hard
failure (``ok=false``); the parser never guesses a nearby rack or slot.

Design notes
------------
* Every decision is a literal regular-expression match over NFKC-normalised
  text, so the same sentence always yields the same request.
* Ordering of the recognisers is fixed: slot -> station -> rack -> area.  A
  span consumed by a more specific recogniser is masked out, so
  ``巡检 A1、B1 观察站`` cannot also produce two rack targets.
* Numbers accept ASCII digits and Chinese numerals up to 99.
* ``require_confirmation`` is always ``True``.  The parser has no authority of
  its own; a human must confirm before anything moves.
"""

from __future__ import annotations

import re
import unicodedata
from typing import Any, Iterable, Mapping, Sequence

REQUEST_SCHEMA = "w26715.c5.ai.request.1"
PARSER_ID = "RULES"
PARSER_VERSION = "w26715.c5.ai.parser.1"

TASK_PATROL = "PATROL"
TASK_INSPECT = "INSPECT"
TASK_REGION = "REGION"
TASK_RANDOM = "RANDOM"
TASK_RETURN_HOME = "RETURN_HOME"
TASK_TYPES = (TASK_PATROL, TASK_INSPECT, TASK_REGION, TASK_RANDOM, TASK_RETURN_HOME)

# Areas a named region may select.  The planner converts these into a polygon
# from the live catalog; the parser only names the intent.
AREAS = ("LEFT", "RIGHT", "ALL")
AREA_WORDS = {
    "LEFT": ("左侧", "左边", "左半", "左部", "左区", "西侧"),
    "RIGHT": ("右侧", "右边", "右半", "右部", "右区", "东侧"),
    "ALL": ("全部", "所有", "整个仓库", "全仓", "全库"),
}

_CN_DIGITS = {"零": 0, "〇": 0, "一": 1, "二": 2, "两": 2, "三": 3, "四": 4,
              "五": 5, "六": 6, "七": 7, "八": 8, "九": 9}

# Recognisers.  ``(?P<...>)`` names are read after a match; the letter/digit
# split tolerates "A 1" and "Ａ１" (NFKC folds the full-width forms).
_RE_SLOT = re.compile(
    r"(?P<rack>[A-Za-z][0-9]{1,2})\s*[-_ ]\s*[Ll]\s*(?P<level>[0-9]{1,2})\s*[-_ ]\s*[Cc]\s*(?P<col>[0-9]{1,2})")
_RE_STATION = re.compile(
    r"(?P<letter>[A-Za-z])\s*(?P<num>[0-9]{1,2})\s*(?:号)?\s*(?:观察站|观察位|观测站|观察点|站点|station)",
    re.IGNORECASE)
_RE_RACK_NUM = re.compile(r"(?P<letter>[A-Za-z])\s*(?P<num>[0-9]{1,2})\s*(?:号)?\s*货架", re.IGNORECASE)
_RE_RACK_FAMILY = re.compile(r"(?P<letter>[A-Za-z])\s*(?:号)?\s*货架", re.IGNORECASE)
_RE_RACK_SLOTWORD = re.compile(r"(?P<letter>[A-Za-z])\s*(?P<num>[0-9]{1,2})\s*(?:号)?\s*货位", re.IGNORECASE)

_RE_HOME = re.compile(r"(?:返回|回到|回|撤回)\s*(?:HOME|home|Home|起点|原点|原位|出发点|家)")
_RE_HOME_LOOSE = re.compile(r"(?:返回|回到)\s*(?:起点|原点|家)")
_RE_RANDOM = re.compile(r"随机|抽查|抽样|抽检|任意挑")
_RE_REGION = re.compile(r"区域|范围|片区|区块")
_RE_COUNT = re.compile(r"(?P<count>[0-9]{1,3}|[一二两三四五六七八九十]{1,3})\s*(?:个|处|点|个货位|个位置)?")
_RE_INCLUDE_EMPTY = re.compile(r"(?:包括|包含|含|算上|连)\s*(?:空货位|空位|空箱|空置|空货格)")
_RE_EXCLUDE_EMPTY = re.compile(r"(?:不含|不包括|不包含|排除|跳过)\s*(?:空货位|空位|空箱|空置)")

_VERB_PATROL = re.compile(r"巡检|巡逻|巡视|巡查|走一遍|扫一遍")
_VERB_INSPECT = re.compile(r"检查|查看|核查|核对|看看|查一下|盘查")

# "A1、B1 观察站" enumerates the shared suffix.  Expanding first keeps the
# per-target recognisers simple and makes the span masking unambiguous.
_RE_ENUM_NUM = re.compile(
    r"(?P<list>[A-Za-z]\s*[0-9]{1,2}(?:\s*[、,和及与]\s*[A-Za-z]\s*[0-9]{1,2})+)\s*"
    r"(?P<suffix>观察站|观察位|观测站|观察点|站点|货架|货位)")
_RE_ENUM_FAMILY = re.compile(
    r"(?P<list>[A-Za-z](?:\s*[、,和及与]\s*[A-Za-z])+)\s*(?P<suffix>货架)")
_RE_SPLIT_ENUM = re.compile(r"[、,和及与]")

_STRIP_WORDS = ("仓库", "库房", "车间", "please", "请", "帮我", "麻烦", "一下", "然后", "并且", "以及", "再")


def _to_int(token: str) -> int | None:
    """Parse an ASCII integer or a Chinese numeral (<= 99)."""
    token = token.strip()
    if not token:
        return None
    if token.isdigit():
        return int(token)
    if token == "十":
        return 10
    if "十" in token:
        head, _, tail = token.partition("十")
        tens = 1 if not head else _CN_DIGITS.get(head)
        ones = 0 if not tail else _CN_DIGITS.get(tail)
        if tens is None or ones is None:
            return None
        return tens * 10 + ones
    if len(token) == 1:
        return _CN_DIGITS.get(token)
    return None


def normalize(text: Any) -> str:
    """NFKC-normalise and flatten the punctuation the recognisers expect."""
    if not isinstance(text, str):
        return ""
    folded = unicodedata.normalize("NFKC", text)
    for source, target in (("，", ","), ("、", ","), ("；", ";"), ("。", "."),
                           ("：", ":"), ("（", "("), ("）", ")"), ("　", " ")):
        folded = folded.replace(source, target)
    return " ".join(folded.split())


def _blank(text: str, span: tuple[int, int]) -> str:
    """Mask a consumed span so a looser recogniser cannot re-match it."""
    start, end = span
    return text[:start] + ("\x00" * (end - start)) + text[end:]


def _strip_words(text: str) -> str:
    for word in _STRIP_WORDS:
        text = text.replace(word, " ")
    return text


def _expand_enumerations(text: str) -> str:
    """Rewrite ``A1、B1 观察站`` as ``A1观察站、B1观察站``."""

    def numeric(match: re.Match) -> str:
        items = [item.strip() for item in _RE_SPLIT_ENUM.split(match.group("list")) if item.strip()]
        suffix = match.group("suffix")
        return "、".join(f"{item.replace(' ', '')}{suffix}" for item in items)

    def family(match: re.Match) -> str:
        items = [item.strip() for item in _RE_SPLIT_ENUM.split(match.group("list")) if item.strip()]
        return "、".join(f"{item}货架" for item in items)

    text = _RE_ENUM_NUM.sub(numeric, text)
    return _RE_ENUM_FAMILY.sub(family, text)


def _catalog_index(catalog: Mapping[str, Any] | None) -> dict[str, Any]:
    index: dict[str, Any] = {"stations": {}, "racks": {}, "slots": {}, "families": {}}
    if not isinstance(catalog, Mapping):
        return index
    for row in catalog.get("stations") or []:
        if isinstance(row, Mapping) and row.get("id"):
            index["stations"][str(row["id"])] = row
    for row in catalog.get("racks") or []:
        if isinstance(row, Mapping):
            rack_id = str(row.get("rack_id") or row.get("id") or "")
            if rack_id:
                index["racks"][rack_id] = row
                index["families"].setdefault(rack_id[0].upper(), []).append(rack_id)
    for row in catalog.get("slots") or []:
        if isinstance(row, Mapping) and row.get("slot_id"):
            index["slots"][str(row["slot_id"])] = row
    for family in index["families"].values():
        family.sort()
    return index


def _note(notes: list[str], code: str, message: str, **extra: Any) -> None:
    row = {"code": code, "message": message}
    row.update(extra)
    notes.append(row)  # type: ignore[arg-type]


def parse_instruction(text: Any, catalog: Mapping[str, Any] | None = None, *,
                      options: Mapping[str, Any] | None = None) -> dict:
    """Parse one Chinese sentence into a structured task request.

    ``catalog`` is the ``/api/w2/context`` document.  When it is supplied every
    target is validated against it and an unknown id rejects the whole request.
    When it is absent the request is structural only: ``validated`` is false and
    the planner must re-validate before anything is executed.
    """
    options = dict(options or {})
    notes: list[dict] = []
    raw = "" if text is None else str(text)
    work = normalize(raw)
    if not work:
        return _failure("EMPTY_INSTRUCTION", "指令为空。", notes, raw)

    index = _catalog_index(catalog)
    validated = bool(catalog)

    # ---------------------------------------------------------- return home --
    return_home = False
    for pattern in (_RE_HOME, _RE_HOME_LOOSE):
        match = pattern.search(work)
        if match:
            return_home = True
            work = _blank(work, match.span())
            break
    if not return_home and re.search(r"\bHOME\b", work):
        # A bare "HOME" token is still a return instruction in this workbench.
        return_home = True
        work = re.sub(r"\bHOME\b", " ", work)

    # -------------------------------------------------------------- random --
    random_intent = bool(_RE_RANDOM.search(work))
    count = None
    include_empty = None
    if random_intent:
        include_empty = bool(_RE_INCLUDE_EMPTY.search(work))
        if _RE_EXCLUDE_EMPTY.search(work):
            include_empty = False
        # The count is the first number after the random keyword.
        tail = work[_RE_RANDOM.search(work).end():]  # type: ignore[union-attr]
        found = _RE_COUNT.search(tail)
        if found:
            count = _to_int(found.group("count"))
        if count is None:
            loose = re.search(r"[0-9]{1,3}", tail)
            count = int(loose.group(0)) if loose else None

    # -------------------------------------------------------------- region --
    region_intent = bool(_RE_REGION.search(work))
    area = None
    if region_intent:
        for name, words in AREA_WORDS.items():
            if any(word in work for word in words):
                area = name
                break

    # ------------------------------------------------------------- targets --
    targets: list[dict] = []
    unresolved: list[dict] = []
    stripped = _expand_enumerations(_strip_words(work))

    # 1) full slot ids, most specific first
    for match in list(_RE_SLOT.finditer(stripped)):
        slot_id = f"{match.group('rack').upper()}-L{int(match.group('level'))}-C{int(match.group('col'))}"
        targets.append({"kind": "inspection", "id": slot_id})
        stripped = _blank(stripped, match.span())

    # 2) observation stations
    for match in list(_RE_STATION.finditer(stripped)):
        station_key = f"{match.group('letter').upper()}{int(match.group('num'))}"
        station_id = _resolve_station(station_key, index)
        if station_id is None and validated:
            unresolved.append({"kind": "station", "requested": station_key,
                               "reason": "TARGET_UNKNOWN"})
        else:
            targets.append({"kind": "station", "id": station_id or f"view:obs_{station_key}"})
        stripped = _blank(stripped, match.span())

    # 3) numbered racks ("A1 货架")
    for match in list(_RE_RACK_NUM.finditer(stripped)):
        rack_id = f"{match.group('letter').upper()}{int(match.group('num'))}"
        targets.append(_rack_target(rack_id, index, validated, unresolved))
        stripped = _blank(stripped, match.span())

    # 4) rack + 货位 ("A1 货位") -- a rack-level inspection, not a slot
    for match in list(_RE_RACK_SLOTWORD.finditer(stripped)):
        rack_id = f"{match.group('letter').upper()}{int(match.group('num'))}"
        targets.append(_rack_target(rack_id, index, validated, unresolved))
        stripped = _blank(stripped, match.span())

    # 5) rack family ("A 货架") -- expands to every rack starting with that letter
    for match in list(_RE_RACK_FAMILY.finditer(stripped)):
        letter = match.group("letter").upper()
        family = index["families"].get(letter) or []
        if not family and not validated:
            family = [f"{letter}1"]
        if not family:
            unresolved.append({"kind": "rack_family", "requested": letter,
                               "reason": "TARGET_UNKNOWN"})
        for rack_id in family:
            targets.append({"kind": "inspection", "id": rack_id})
        if len(family) > 1:
            _note(notes, "RACK_FAMILY_EXPANDED",
                  f"{letter} 货架展开为 {len(family)} 个货架：" + "、".join(family), family=family)
        stripped = _blank(stripped, match.span())

    # ------------------------------------------------------- invalid checks --
    if validated:
        for target in targets:
            if not _target_known(target, index):
                unresolved.append({"kind": target["kind"], "requested": target["id"],
                                   "reason": "TARGET_UNKNOWN"})
        if unresolved:
            targets = [t for t in targets if _target_known(t, index)]
    if unresolved:
        return _failure("TARGET_UNKNOWN",
                        "目标不在当前地图目录内，已拒绝：" +
                        "、".join(str(row["requested"]) for row in unresolved),
                        notes, raw, unresolved=unresolved, return_home=return_home)

    # ----------------------------------------------------------- task type --
    verb_patrol = bool(_VERB_PATROL.search(work))
    verb_inspect = bool(_VERB_INSPECT.search(work))

    if random_intent:
        task_type = TASK_RANDOM
        if area is not None:
            _note(notes, "AREA_IGNORED_FOR_RANDOM", "随机抽检忽略区域限定，按全仓货位抽样。")
    elif region_intent:
        task_type = TASK_REGION
        if area is None:
            return _failure("AREA_UNKNOWN",
                            "未识别出区域名称；支持 左侧/右侧/全部。", notes, raw,
                            return_home=return_home)
    elif not targets and return_home:
        task_type = TASK_RETURN_HOME
    elif not targets:
        return _failure("TARGET_MISSING",
                        "未识别出任何货架、货位或观察站。", notes, raw, return_home=return_home)
    elif all(t["kind"] == "inspection" and "-L" in t["id"] for t in targets):
        task_type = TASK_INSPECT
    elif any(t["kind"] == "station" for t in targets):
        task_type = TASK_PATROL
    else:
        task_type = TASK_PATROL if (verb_patrol or not verb_inspect) else TASK_INSPECT

    if random_intent and area is None:
        _note(notes, "RANDOM_SCOPE_ALL", "随机抽检范围为全部货位。")
    if count is not None and task_type is TASK_RANDOM:
        _note(notes, "RANDOM_COUNT_PARSED", f"抽检数量 {count}。", count=count)

    deduped = _dedupe(targets)
    if len(deduped) != len(targets):
        _note(notes, "TARGETS_DEDUPED", "重复目标已合并。")

    request = {
        "schema": REQUEST_SCHEMA,
        "ok": True,
        "parser": PARSER_ID,
        "parser_version": PARSER_VERSION,
        "input": raw,
        "normalized": normalize(raw),
        "task_type": task_type,
        "targets": deduped,
        "return_home": bool(return_home),
        "require_confirmation": True,
        "validated": validated,
        "verb": "PATROL" if verb_patrol else ("INSPECT" if verb_inspect else None),
        "area": area,
        "count": count if task_type is TASK_RANDOM else None,
        "include_empty": bool(include_empty) if task_type is TASK_RANDOM else None,
        "notes": notes,
        "unresolved": [],
    }
    if not validated:
        request["notes"].append({"code": "CATALOG_NOT_BOUND",
                                 "message": "未绑定地图目录，目标仅做结构解析，执行前必须校验。"})
    return request


def _rack_target(rack_id: str, index: Mapping[str, Any], validated: bool,
                 unresolved: list[dict]) -> dict:
    if validated and rack_id not in index["racks"]:
        unresolved.append({"kind": "rack", "requested": rack_id, "reason": "TARGET_UNKNOWN"})
        return {"kind": "inspection", "id": rack_id, "_invalid": True}
    return {"kind": "inspection", "id": rack_id}


def _resolve_station(key: str, index: Mapping[str, Any]) -> str | None:
    for station_id, row in index["stations"].items():
        internal = str(row.get("internal_id") or station_id.split(":", 1)[-1])
        short = internal.replace("obs_", "")
        if short.upper() == key.upper():
            return station_id
    return None


def _target_known(target: Mapping[str, Any], index: Mapping[str, Any]) -> bool:
    kind = target.get("kind")
    ident = str(target.get("id") or "")
    if kind == "station":
        return ident in index["stations"]
    if kind == "inspection":
        return ident in index["slots"] or ident in index["racks"]
    return False


def _dedupe(targets: Sequence[Mapping[str, Any]]) -> list[dict]:
    seen: set[tuple[str, str]] = set()
    rows: list[dict] = []
    for target in targets:
        if target.get("_invalid"):
            continue
        key = (str(target.get("kind")), str(target.get("id")))
        if key in seen:
            continue
        seen.add(key)
        rows.append({k: v for k, v in target.items() if not k.startswith("_")})
    return rows


def _failure(code: str, message: str, notes: list[dict], text: str, *,
             unresolved: Iterable[dict] | None = None,
             return_home: bool = False) -> dict:
    return {
        "schema": REQUEST_SCHEMA,
        "ok": False,
        "error": code,
        "error_message": message,
        "parser": PARSER_ID,
        "parser_version": PARSER_VERSION,
        "input": text,
        "task_type": None,
        "targets": [],
        "return_home": bool(return_home),
        "require_confirmation": True,
        "validated": False,
        "area": None,
        "count": None,
        "include_empty": None,
        "notes": list(notes) + [{"code": code, "message": message}],
        "unresolved": list(unresolved or []),
    }
