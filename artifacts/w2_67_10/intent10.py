"""Parse warehouse intent without deriving inventory, coordinates or authority from text."""
from dataclasses import asdict, dataclass
import re
import secrets
import unicodedata

from planning import PlanningError

CHECKS = ("anomaly", "identity", "occupancy")
NUMBER = r"[0-9零一二两三四五六七八九十百]+"
CN = {s: i for i, s in enumerate("零一二三四五六七八九")} | {"两": 2}
SLOT = r"[A-Z]+[0-9]+-L[0-9]+-C[0-9]+"
RACK = r"[A-Z]+[0-9]+"
PRIORITIES = {"shortest", "nearest", "anomaly", "failed", "anomaly_failed"}


def number(text):
    if text.isdecimal():
        return int(text)
    if re.fullmatch(r"[一二两三四五六七八九]?十[零一二两三四五六七八九]?", text):
        a, b = text.split("十")
        return 10 * CN.get(a, 1) + CN.get(b, 0)
    if text in CN:
        return CN[text]
    raise PlanningError("数量或楼层格式无效，请用阿拉伯数字。")


@dataclass(frozen=True)
class Intent:
    areas: tuple
    racks: tuple
    slots: tuple
    levels: tuple
    columns: tuple
    current_area: bool
    quantity: int | None
    minimum: bool
    random_targets: bool
    random_order: bool
    priority: str
    anomaly_only: bool
    skip_completed: bool
    return_home: bool
    full_coverage: bool
    visit_order: tuple
    random_seed: int | None
    checks: tuple

    def wire(self):
        return asdict(self)


def parse(text, options=None):
    if type(text) is not str or not 1 <= len(text.strip()) <= 200:
        raise PlanningError("请输入 1 到 200 字的巡检指令。")
    text = unicodedata.normalize("NFKC", text).upper()
    options = {} if options is None else options
    keys = {"area", "level", "quantity", "random_targets", "random_order", "priority", "random_seed"}
    if type(options) is not dict or options.keys() - keys:
        raise PlanningError("任务选项不受支持。")
    if re.search(r"(?:不|无需|禁止|不要)(?:返回|回到|回)\s*(?:HOME|起点)", text):
        raise PlanningError("当前巡检需要验证并返回 HOME。")
    visit = re.search(r"(?:先\s*)?((?:OBS_)?"+RACK+r")\s*(?:再|→|->)\s*((?:OBS_)?"+RACK+
                      r"(?:\s*(?:再|→|->)\s*(?:OBS_)?"+RACK+r")*)", text)
    order = ()
    if visit:
        order = tuple(re.findall(RACK, visit[0]))
        if len(set(order)) != len(order):
            raise PlanningError("访问顺序中存在重复货架。")
        text = text.replace(visit[0], " ")
    expanded = []
    slot_range = re.compile(r"("+SLOT+r")\s*(?:到|至|~|—)\s*("+SLOT+r")")
    for group in slot_range.finditer(text):
        left, right = group.groups()
        prefix, start_col = left.rsplit("-C", 1)
        last, end_col = right.rsplit("-C", 1)
        a, b = int(start_col), int(end_col)
        if prefix != last or not 1 <= a <= b <= 100:
            raise PlanningError("货位范围需位于同一货架与同一楼层，请按列从小到大填写。")
        expanded.extend(f"{prefix}-C{i}" for i in range(a, b + 1))
    slots = tuple(dict.fromkeys([*re.findall(SLOT, text), *expanded]))
    scope = re.sub(SLOT, " ", slot_range.sub(" ", text))
    level_range = re.compile(r"第?\s*("+NUMBER+r")\s*(?:到|至|~|—|-)\s*(?:第\s*)?("+NUMBER+r")\s*层")
    level_values = []
    for group in level_range.finditer(scope):
        a, b = map(number, group.groups())
        if not 1 <= a <= b <= 100:
            raise PlanningError("楼层范围需从小到大填写。")
        level_values.extend(range(a, b + 1))
    scope = level_range.sub(" ", scope)
    racks = tuple(dict.fromkeys(re.findall(r"(?<![A-Z0-9_])"+RACK+r"(?![A-Z0-9_-])", scope)))
    racks = tuple(x for x in racks if not x.startswith(("L", "C")) or f"{x} 货架" in scope or f"{x}货架" in scope)
    areas = tuple(dict.fromkeys(re.findall(r"(?<![A-Z0-9])([A-Z]+)\s*(?:区域|区)", scope)))
    levels = tuple(dict.fromkeys([*level_values, *[number(x) for x in re.findall(r"第?\s*("+NUMBER+r")\s*层", scope)]]
                                 + [int(x) for x in re.findall(r"(?<![A-Z0-9])L([0-9]+)(?![A-Z0-9])", scope)]))
    columns = tuple(dict.fromkeys(int(x) for x in re.findall(r"(?<![A-Z0-9])C([0-9]+)(?![A-Z0-9])", scope)))
    # Common wording uses anomaly before the quantity, or no anomaly modifier.
    counts = re.findall(r"(?:(至少|不少于|最少)\s*)?("+NUMBER+r")\s*(?:个\s*)?(?:异常)?货位", scope)
    if len(counts) > 1:
        raise PlanningError("请提供一个目标数量。")
    minimum = bool(counts and counts[0][0])
    quantity = number(counts[0][1]) if counts else None
    current_area = bool(re.search("当前(?:区域|区)", scope))
    full = bool(re.search("全量|全部|全覆盖|整个仓库|所有", scope)) and quantity is None
    anomaly_only = bool(re.search(r"异常\s*货位", scope)) and not bool(re.search(r"优先(?:巡检|检查)?\s*(?:库存)?异常和", scope))
    skip = bool(re.search(r"(?:跳过|排除|不重复)(?:已经?|本轮)?完成", scope))
    random_targets = bool(re.search(r"随机(?:抽取|选择|抽查|抽样|巡检)", scope))
    random_order = bool(re.search(r"随机(?:访问|顺序|生成|路线|调整顺序)|访问顺序随机", scope))
    priority = "shortest"
    if re.search("最近|按距离", scope):
        priority = "nearest"
    elif "优先" in scope:
        failed, anomaly = "失败" in scope, "异常" in scope
        if failed or anomaly:
            priority = "anomaly_failed" if failed and anomaly else "failed" if failed else "anomaly"
        else:
            raise PlanningError("请指定优先检查异常、上次失败或最近目标。")
    seed_match = re.search(r"(?:随机种子|种子)\s*(?:为|=|:)?\s*([0-9]+)", scope)
    seed = int(seed_match[1]) if seed_match else None

    remainder = scope
    for pattern in (
        r"(?:随机种子|种子)\s*(?:为|=|:)?\s*[0-9]+",
        r"(?<![A-Z0-9])(?:" + "|".join(map(re.escape, (*racks, "HOME", *(f"L{x}" for x in levels), *(f"C{x}" for x in columns)))) + r")(?![A-Z0-9])",
        r"(?<![A-Z0-9])[A-Z]+\s*(?:区域|区)", r"第?\s*" + NUMBER + r"\s*层",
        r"(?:(?:至少|不少于|最少)\s*)?" + NUMBER + r"\s*(?:个\s*)?(?:异常)?货位",
        r"当前区域|当前区|距离机器人最近的|上次巡检失败|上次失败|巡检失败|已完成|已经完成",
        r"随机|抽取|抽查|抽样|选择|访问顺序|访问|生成|一条|覆盖|全量|全部|全仓|全覆盖|整个仓库|所有|货架|货位|"
        r"库存状态|库存|异常|占用|货物身份|身份|SKU|最近的|最近|按距离|优先|巡检|检查|核查|核验|"
        r"跳过|排除|不重复|完成|返回|回到|回|起点|路线|任务|先|再|并|但|之后|然后|后|和|及|的|请|按|对|在|从|结束|进行|中|内|以",
        r"[\s,，、。.!！;；:：]+",
    ):
        remainder = re.sub(pattern, "", remainder)
    if remainder:
        raise PlanningError("有未识别的巡检约束，请明确货架、楼层、货位数量或访问顺序。")
    if not any((slots, racks, areas, levels, columns, current_area, full, quantity, anomaly_only, random_order, order, skip, priority != "shortest", bool(options))):
        raise PlanningError("请明确巡检范围、筛选条件或目标数量。")

    if "area" in options:
        area = options["area"]
        if type(area) is not str or not re.fullmatch(r"[A-Z]+", area) or areas and area not in areas or current_area:
            raise PlanningError("区域选项与指令冲突。")
        areas = (area,)
    if "level" in options:
        value = options["level"]
        if type(value) is not int or not 1 <= value <= 100 or levels and value not in levels:
            raise PlanningError("楼层选项与指令冲突。")
        levels = (value,)
    if "quantity" in options:
        value = options["quantity"]
        if type(value) is not int or quantity is not None and (value < quantity if minimum else value != quantity) or full:
            raise PlanningError("目标数量与指令冲突。")
        quantity, minimum = value, False
    if quantity is not None and not 1 <= quantity <= 10000:
        raise PlanningError("目标数量需为正整数且在支持范围内。")
    for name in ("random_targets", "random_order"):
        if name in options and type(options[name]) is not bool:
            raise PlanningError("随机选项需为布尔值。")
    random_targets |= options.get("random_targets", False)
    random_order |= options.get("random_order", False)
    if random_targets and quantity is None:
        raise PlanningError("随机抽样需要指定货位数量。")
    if "priority" in options:
        value = options["priority"]
        if type(value) is not str or value not in PRIORITIES or priority != "shortest" and value != priority:
            raise PlanningError("优先级选项与指令冲突。")
        priority = value
    if "random_seed" in options:
        value = options["random_seed"]
        if type(value) is not int or seed is not None and value != seed:
            raise PlanningError("界面种子与指令中的种子冲突。")
        seed = value
    if seed is not None and not 0 <= seed <= 2**53 - 1:
        raise PlanningError("随机种子超出允许范围。")
    if seed is None and (random_order or random_targets):
        seed = secrets.randbits(48)
    checks = tuple(x for x, matcher in (("anomaly", "异常"), ("identity", "货物身份|身份|SKU"),
                                        ("occupancy", "占用")) if re.search(matcher, scope)) or CHECKS
    return Intent(areas, racks, slots, levels, columns, current_area, quantity, minimum, random_targets, random_order,
                  priority, anomaly_only, skip, True, full, order, seed, checks)
