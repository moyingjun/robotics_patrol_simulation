"""SCN-A task resolution and route planning over the frozen map contract."""

import itertools
import json
import math
import re
import unicodedata
from dataclasses import dataclass

import yaml


class PlanningError(ValueError):
    pass


class NoPath(PlanningError):
    """The planner returned a definite failure for this route."""


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float = 0.0

    @classmethod
    def read(cls, value):
        if not isinstance(value, dict):
            raise PlanningError("目标须包含 x、y 和可选 yaw")
        values = [value.get("x"), value.get("y"), value.get("yaw", 0)]
        if any(type(v) not in (int, float) or not -1e5 <= v <= 1e5 for v in values):
            raise PlanningError("坐标必须是有限数字")
        return cls(*values)

    def xy(self):
        return self.x, self.y


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def headings(points):
    result = []
    for i, point in enumerate(points):
        a, b = (point, points[i + 1]) if i + 1 < len(points) else (points[i - 1], point)
        result.append(Pose(point.x, point.y, math.atan2(b.y - a.y, b.x - a.x)))
    return result


def resample(points, spacing=0.40, limit=24):
    """Sample at fixed arc-length intervals, preserving the stroke endpoint."""
    total = length([p.xy() for p in points])
    if total < 0.10:
        raise PlanningError("手绘路线至少需要两个不同点，且长度不小于 0.10 米")
    if total > spacing * (limit - 1):
        raise PlanningError(f"手绘路线过长，请分段规划（最多 {spacing * (limit - 1):.1f} 米）")
    result = [points[0]]
    accumulated, next_sample = 0.0, spacing
    for start, end in zip(points, points[1:]):
        segment = math.dist(start.xy(), end.xy())
        while segment > 0 and next_sample < accumulated + segment:
            t = (next_sample - accumulated) / segment
            result.append(Pose(start.x + (end.x - start.x) * t, start.y + (end.y - start.y) * t))
            next_sample += spacing
        accumulated += segment
    if len(result) > 1 and math.dist(result[-1].xy(), points[-1].xy()) < 0.08:
        result[-1] = points[-1]
    else:
        result.append(points[-1])
    return headings(result)


class Grid:
    def __init__(self, contract, payload):
        self.contract = contract
        try:
            if payload["frame_id"] != "map" or len(payload["origin"]) != 3:
                raise PlanningError("需要 map 坐标系且包含完整原点的 OccupancyGrid")
            self.info = contract.MapInfo(payload["width"], payload["height"], payload["resolution"], *payload["origin"])
            self.data = contract.validate_occupancy_data(self.info, payload["data"])
            self.map_id = contract.compute_map_id(self.info, self.data)
            if payload["map_id"] != self.map_id:
                raise PlanningError("地图版本与 OccupancyGrid 内容不一致")
        except (contract.MapContractError, KeyError, TypeError) as error:
            raise PlanningError("真实地图栅格无效") from error

    def require_free(self, pose):
        try:
            i, j = self.contract.map_to_cell(pose.x, pose.y, self.info)
        except self.contract.MapOutOfBounds as error:
            raise PlanningError("目标超出地图范围") from error
        value = self.contract.classify_occupancy(self.data[j * self.info.width + i])
        if value != self.contract.FREE:
            raise PlanningError("目标位于障碍物或未知区域")

    def targets(self, mode, raw):
        if mode not in {"single", "through", "draw"}:
            raise PlanningError("未知导航方式")
        limit = 600 if mode == "draw" else 24
        if not isinstance(raw, list) or not 1 <= len(raw) <= limit:
            raise PlanningError("请在地图上选点，且点数不得超出范围")
        points = [Pose.read(item) for item in raw]
        if mode == "single" and len(points) != 1:
            raise PlanningError("单点导航只接受一个目标")
        if mode == "through":
            if len(points) < 2 or len({p.xy() for p in points}) != len(points):
                raise PlanningError("多途经点需要至少两个不同的目标")
            points = headings(points)
        if mode == "draw":
            sampled = resample(points)
            # Validate the stroke independently of its navigation waypoints.
            for start, end in zip(points, points[1:]):
                steps = max(1, math.ceil(math.dist(start.xy(), end.xy()) / (self.info.resolution / 2)))
                if steps > 4000:
                    raise PlanningError("笔迹采样超出地图预览范围")
                for step in range(steps):
                    t = step / steps
                    self.require_free(Pose(start.x + (end.x - start.x) * t, start.y + (end.y - start.y) * t))
            self.require_free(points[-1])
            points = sampled
        for point in points:
            self.require_free(point)
        return points


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


class Warehouse:
    def __init__(self, root):
        base = root / "modules/inventory_mapping"
        self.route = read_json(base / "routes/w257_patrol_slam.json")
        scene = read_json(base / "config/scene_resolved.json")
        manifest = read_json(base / "config/scene_manifest_scn_a.json")
        catalog = yaml.safe_load((base / "design/sku_catalog.yaml").read_text(encoding="utf-8"))
        self.sku_names = {sku["sku_id"]: sku["display_name"] for sku in catalog["skus"]}
        self.sku_colors = {sku["color"]["name"]: sku["sku_id"] for sku in catalog["skus"]}
        by_slot = {slot: s["name"] for s in self.route["stations"] for slot in s["slots"]}
        assignments = {obj["plan_slot"]: obj["sku_id"] for obj in manifest["bins"]}
        sides = {}
        for zone in ("A", "B"):
            racks = sorted((r for r in manifest["racks"] if r["rack_id"].startswith(zone)), key=lambda r: r["pose"][0])
            sides[racks[0]["rack_id"]] = "west"
            sides[racks[-1]["rack_id"]] = "east"
        self.slots = []
        for slot in scene["slots"]:
            sid, rack = slot["slot_id"], slot["rack_id"]
            x, y, _ = slot["front_normal_world"]
            faces = {"east": x, "west": -x, "north": y, "south": -y}
            self.slots.append({"slot_id": sid, "rack": rack, "zone": rack[0], "side": sides[rack],
                               "face": max(faces, key=faces.get), "level": int(slot["level"][1:]),
                               "sku": assignments.get(sid), "station": by_slot[sid]})

    def interpret(self, instruction):
        """A limited rule parser used when the model is unconfigured."""
        text = re.sub(r"\s+", "", unicodedata.normalize("NFKC", instruction).upper())

        def take(pattern, callback=lambda match: match[0]):
            nonlocal text
            values = [callback(match) for match in re.finditer(pattern, text)]
            text = re.sub(pattern, "", text)
            return list(dict.fromkeys(values))

        slot_ids = take(r"[AB][12]-L[12]-C[12]")
        skus = take(r"SKU-[A-Z]-\d+")
        racks = take(r"[AB][12](?:号?货架)?", lambda m: m[0][:2])
        zones = take(r"([AB])区", lambda m: m[1])
        levels = take(r"第?([一二12])层", lambda m: 1 if m[1] in "一1" else 2)
        faces = take(r"([东西南北])(?:侧立面|立面|面)", lambda m: DIRECTIONS[m[1]])
        sides = take(r"([东西])侧", lambda m: DIRECTIONS[m[1]])
        colors = take(r"(?:中号)?(蓝色|橙色|绿色)(?:周转箱|货箱)|牛皮纸箱",
                      lambda m: COLORS[m[1] or m[0]])
        skus += [self.sku_colors[color] for color in colors]
        home = bool(take(r"(?:然后|最后|完成后)?返回(?:到)?(?:HOME|基地|起点)"))
        nearest = bool(take(r"优先(?:检查|巡检)?(?:距离)?(?:机器人)?(?:当前)?位置最近的(?:货位)?|从近到远"))
        action = take(r"检查|巡检|核验")
        remainder = re.sub(r"所有|全部|待检|货位|观察位|货架|去|到|的|和|及|、|，|,|。|\.|；|;|然后", "", text)
        if not action or remainder:
            raise PlanningError("这条任务超出规则解析范围，请指定区域、货架、货位或 SKU")
        terms = {}
        for key, items in {"level": levels, "face": faces, "side": sides, "sku": skus}.items():
            if len(set(items)) > 1:
                raise PlanningError("检测到多个同类条件，请分别指定目标")
            if items:
                terms[key] = items[0]
        if sum(bool(items) for items in (slot_ids, racks, zones)) > 1:
            raise PlanningError("区域、货架和具体货位混用，请分别指定目标")
        scopes = [{"slot_id": item} for item in slot_ids] or [{"rack": item} for item in racks]
        scopes = scopes or [{"zone": item} for item in zones] or ([{}] if terms else [])
        return {"task_type": "inspect_inventory", "targets": [{**scope, **terms} for scope in scopes],
                "return_home": home, "require_confirmation": True,
                "order": "nearest" if nearest else "shortest"}

    def resolve(self, task):
        required = {"task_type", "targets", "return_home", "require_confirmation"}
        if (not isinstance(task, dict) or not required <= set(task) or set(task) - required - {"order"}
                or task["task_type"] != "inspect_inventory" or type(task["return_home"]) is not bool
                or task["require_confirmation"] is not True or task.get("order", "shortest") not in ("nearest", "shortest")):
            raise PlanningError("任务须使用 inspect_inventory、targets、return_home 和强制确认")
        targets = task["targets"]
        filters = {"slot_id", "zone", "rack", "face", "side", "level", "sku"}
        if not isinstance(targets, list) or not 1 <= len(targets) <= len(self.slots):
            raise PlanningError("任务须包含有效目标，且目标数不得超过货位总数")
        selected = {}
        for target in targets:
            if not isinstance(target, dict) or not target or set(target) - filters:
                raise PlanningError("目标需包含有效的货位条件")
            if any(type(value) is not (int if key == "level" else str) for key, value in target.items()):
                raise PlanningError("货位条件的字段类型无效")
            matches = [slot for slot in self.slots if all(slot[key] == value for key, value in target.items())]
            if not matches:
                raise PlanningError("正式 SCN-A 配置中没有符合全部条件的货位")
            selected.update((slot["slot_id"], slot) for slot in matches)
        names = {slot["station"] for slot in selected.values()}
        return {"task": task, "inventory_source": "SCN-A_EXPECTED_CONFIGURATION",
                "slots": [{**slot, "sku_name": self.sku_names.get(slot["sku"])} for slot in selected.values()],
                "stations": [s["name"] for s in self.route["stations"] if s["name"] in names],
                "return_home": task["return_home"]}


DIRECTIONS = dict(zip("东西南北", ("east", "west", "south", "north")))
COLORS = {"蓝色": "blue", "橙色": "orange", "绿色": "green", "牛皮纸箱": "brown"}


def order_stations(start, stations, home, compute, policy):
    """Compare directed Nav2 costs across at most four observation stations."""
    if not 1 <= len(stations) <= 4:
        raise PlanningError("观察位数量超出正式路线范围")
    costs = {}
    destinations = {**stations, **({"HOME": home} if home is not None else {})}
    origins = {"START": start, **stations}

    def leg(a, b):
        if (a, b) not in costs:
            try:
                costs[a, b] = length(compute(origins[a], [destinations[b]]))
            except NoPath:
                costs[a, b] = math.inf
        return costs[a, b]

    def score(order):
        legs = tuple(leg(a, b) for a, b in zip(("START", *order), order))
        total = sum(legs)
        return (not math.isfinite(total), legs, total) if policy == "nearest" else (total,)

    tail = ("HOME",) if home is not None else ()
    order = min(((*order, *tail) for order in itertools.permutations(sorted(stations))), key=score)
    distance = sum(leg(a, b) for a, b in zip(("START", *order), order))
    if not math.isfinite(distance):
        raise NoPath("没有可访问全部目标的 Nav2 路线")
    return list(order), distance

