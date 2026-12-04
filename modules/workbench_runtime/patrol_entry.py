"""Attach pre-dispatch and observation checks to the frozen W2.60 ROS driver."""
import json
from math import dist, pi
import os
from pathlib import Path
import runpy
import sys
from time import monotonic, monotonic_ns
from uuid import uuid4

from runtime12 import runtime10
from planner import Catalog, Pose, Snapshot, frozen
from viewpoints import Geometry
from authorization import permitted
from motion_recovery import navigate as guarded_navigation
from w257_inventory import build as assess, load_plan
from planning import NoPath, PlanningError, length
from w266_stop_control import write_record

FORMAL = runtime10.CLOSEOUT / "formal_patrol.py"
SOURCE = runtime10.W260 / "src/w260_patrol_node.py"
RUN = Path(os.environ["CLOSEOUT_FORMAL_RUN"])
MISSION = json.loads(Path(os.environ["W211_MISSION"]).read_text(encoding="utf-8"))
ROWS = {row["name"]: row for row in MISSION["target_observation_poses"]}
AUTHORITY = MISSION["navigation_authority"]
if (MISSION["run_id"] != RUN.name or frozen.plan_hash(MISSION) != MISSION["plan_hash"]
        or json.loads((Path(os.environ["W211_MISSION"]).parent / "confirmed.json").read_text())["plan_hash"] != MISSION["plan_hash"]):
    raise RuntimeError("Signed mission or confirmation mismatch")
LATCH = RUN / "control/stop_state.json"
run_path = runpy.run_path


def event(driver, name, **fields):
    with (driver.node.run_dir / "viewpoint-events.jsonl").open("a", encoding="utf-8") as out:
        out.write(json.dumps({"event": name, "monotonic": monotonic(), "sim": driver.now(), **fields},
                             ensure_ascii=False) + "\n")


def install(core):
    raw_driver = core["RosDriver"]
    manager = core["M"]

    class ViewpointDriver(raw_driver):
        def __init__(self, *args):
            super().__init__(*args)
            self.active = {}
            self.excluded = {name: set() for name in ROWS}
            self.verified = {name: {} for name in ROWS}
            self.in_flight = None
            self.retired = {name: [] for name in ROWS}
            self.recovery_pending = {}
            self.adjustments = {name: 0 for name in ROWS}
            self.catalog = Catalog(RUN)
            self.geometry = Geometry(self.catalog.scene, self.catalog.scenario)

        def stopped(self):
            return LATCH.exists() or self.node.stop_requested()

        def notice(self, uid):
            try:
                data = json.loads((self.node.run_dir / "viewpoint-blocked.json").read_text(encoding="utf-8"))
            except FileNotFoundError:
                return None
            if (data["dispatch"] == self.in_flight and data["uuid"] == uid and data["run_id"] == RUN.name
                    and data["plan_hash"] == MISSION["plan_hash"]):
                return data
            return None

        def mark_active(self, candidate, dispatch, uid=None, moving=True):
            write_record(self.node.run_dir / "viewpoint-active.json",
                         {"dispatch": dispatch, "station": self.logical_station, "candidate": candidate["name"],
                          "map": candidate["map"], "yaw": candidate["yaw"],
                          "action_uuid": uid, "in_flight": moving})

        def has_budget(self, station):
            return (self.adjustments[station] < AUTHORITY["stations"][station]["max_adjustments"]
                    and sum(self.adjustments.values()) < AUTHORITY["max_mission_adjustments"])

        def regenerate(self, station):
            signed = ROWS[station]
            pending = set(signed["slots"]) - self.verified[station].keys()
            old = self.active[station]
            if not self.has_budget(station) or not pending:
                event(self, "regeneration_denied", station=station, reason="authorization_or_budget")
                return None
            first = Pose.read(self._pose_map())
            fixed = {row["target"]: row for row in self.catalog.stations.values()}
            with Snapshot() as nav:
                if nav.version != MISSION["map_version"] or self.catalog.version != MISSION["catalog_version"]:
                    raise PlanningError("Confirmed map or geometry changed")
                groups, decisions = self.geometry.generate(nav, sorted(pending), fixed)
                rows = groups.get(signed["target"], [])
                normalized = [row for row in rows if pending <= row["coverage"].keys()
                              and permitted(AUTHORITY, station, row, pending)
                              and all(dist(row["map"], excluded) >= .29 for excluded in self.retired[station])]
                rated = sorted(normalized, key=lambda row: (
                    dist(row["map"], first.xy()) + .65 * (1 - min(row["coverage"][sid]["quality"] for sid in pending)),
                    row["name"]))
                valid, checked, considered = [], set(), 0
                for row in rated:
                    if self.stopped() or self.node.pause_requested():
                        return None
                    key = tuple(row["map"])
                    if key in checked:
                        continue
                    checked.add(key)
                    considered += 1
                    goal = self.catalog.pose(row)
                    try:
                        path, home = nav.leg(first, goal), nav.leg(goal, self.catalog.home)
                    except NoPath:
                        continue
                    quality = min(row["coverage"][sid]["quality"] for sid in pending)
                    valid.append((length(path) + .65 * (1 - quality), row, path, home))
                    if len(valid) >= 8 or considered >= 20:
                        break
                selected = min(valid, key=lambda item: (item[0], item[1]["name"])) if valid else None
                token = uuid4().hex
                path = self.node.run_dir / f"recovery-candidates-{token}.json"
                write_record(path, {"run_id": RUN.name, "plan_hash": MISSION["plan_hash"], "station": station,
                                    "remaining_slots": sorted(pending), "retired": self.retired[station],
                                    "candidates": decisions, "authorized": len(normalized),
                                    "fresh_costmap": nav.document(), "paths": valid})
            event(self, "viewpoints_regenerated", station=station, old_candidate=old["name"],
                  candidates=len(decisions), authorized=len(normalized), reachable=len(valid),
                  remaining=sorted(pending), evidence=path.name)
            if not selected:
                return None
            _, source, points, home = selected
            row = {**source, "generated_id": source["name"], "name": f"{station}_r2_{self.adjustments[station] + 1}",
                   "slots": sorted(pending)}
            event(self, "replacement_selected", station=station, original=old, replacement=row,
                  path=points, home_path=home, evidence=path.name)
            return row, points, home

        def select(self, station, reason):
            row = ROWS[station]
            pose = Pose.read(self._pose_map())
            missing = set(row["slots"]) - self.verified[station].keys()
            possible = []
            rejected = []
            primary = self.active.get(station, row)
            with Snapshot() as nav:
                if nav.version != MISSION["map_version"] or self.catalog.version != MISSION["catalog_version"]:
                    raise PlanningError("Confirmed map or geometry changed")
                alternatives = (row, *row.get("alternates", [])) if self.has_budget(station) else ()
                for candidate in (primary, *(choice for choice in alternatives if choice["name"] != primary["name"])):
                    if self.stopped() or self.node.pause_requested():
                        return None
                    key = candidate["name"]
                    if key in self.excluded[station] or any(dist(candidate["map"], p) < .29 for p in self.retired[station]):
                        continue
                    if candidate is not row and not permitted(AUTHORITY, station, candidate, missing):
                        continue
                    goal = self.catalog.pose(candidate)
                    unsafe = nav.check(goal)
                    coverage = self.geometry.coverage(nav, goal, missing) if not unsafe else {}
                    if not unsafe and AUTHORITY["strategy"] == "dynamic" and coverage.keys() != missing:
                        unsafe = "live_camera_sightline"
                    if unsafe:
                        rejected.append({"name": key, "reason": unsafe})
                        continue
                    try:
                        points = nav.leg(pose, goal)
                        home = nav.leg(goal, self.catalog.home)
                    except NoPath:
                        rejected.append({"name": key, "reason": "nav2_no_path"})
                        continue
                    possible.append((length(points) + .65 * (1 - min((v["quality"] for v in coverage.values()), default=0.0)),
                                     key, candidate, points, home))
                    if key == primary["name"] and reason == "scheduled":
                        break
            event(self, "endpoint_revalidated", station=station, reason=reason, rejected=rejected,
                  eligible=[p[1] for p in possible])
            if not possible:
                return None
            def recovery_rank(entry):
                candidate = entry[2]
                if reason == "scheduled":
                    return int(entry[1] != primary["name"]), entry[0], entry[1]
                heading_change = abs((candidate["yaw"] - pose.yaw + pi) % (2 * pi) - pi)
                moved = dist(candidate["map"], pose.xy()) >= .45
                turned = heading_change >= .12
                # Prefer a physically distinct angle and distance within the signed envelope.
                return (int(not moved) + int(not turned) if reason == "vision_retry" else 0), entry[0], entry[1]

            _, _, picked, points, home = min(possible, key=recovery_rank)
            if picked["name"] != primary["name"]:
                event(self, "viewpoint_changed", station=station, reason=reason, before=primary["name"],
                      after=picked["name"], old_map=primary["map"], new_map=picked["map"],
                      old_yaw=primary["yaw"], new_yaw=picked["yaw"], uncovered=sorted(missing))
            return picked, points, home

        def navigate_view(self, station, reason, **kwargs):
            self.logical_station = station
            while True:
                if self.stopped():
                    return manager.NavOutcome(stopped=True)
                if self.node.pause_requested():
                    return manager.NavOutcome(paused=True)
                pending_recovery = self.recovery_pending.get(station)
                try:
                    selected = self.regenerate(station) if pending_recovery else self.select(station, reason)
                except (PlanningError, OSError) as error:
                    event(self, "revalidation_error", station=station, detail=str(error))
                    selected = None
                if self.stopped():
                    return manager.NavOutcome(stopped=True)
                if self.node.pause_requested():
                    return manager.NavOutcome(paused=True)
                if selected is None:
                    return manager.NavOutcome(rejected=True, status=-3, detail={"reason": "no_safe_authorized_view"})
                candidate, points, home = selected
                prior = self.active.get(station, ROWS[station])
                if candidate["name"] != prior["name"]:
                    self.adjustments[station] += 1
                self.recovery_pending.pop(station, None)
                dispatch = uuid4().hex
                self.active[station] = candidate
                self.in_flight = dispatch
                self.mark_active(candidate, dispatch)
                phase = "target_invalidation_recovery" if pending_recovery else reason
                event(self, "nav_dispatch", station=station, reason=phase, dispatch=dispatch,
                      candidate=candidate["name"], map=candidate["map"], yaw=candidate["yaw"],
                      preflight_path=points, home_path=home, old_uuid=pending_recovery,
                      adjustments=self.adjustments[station])
                try:
                    out = guarded_navigation(self, manager, RUN, candidate, dispatch, self.notice,
                                             lambda name, **fields: event(self, name, **fields),
                                             kwargs.get("timeout_s"))
                finally:
                    self.in_flight = None
                    self.mark_active(candidate, dispatch, moving=False)
                event(self, "nav_result", station=station, candidate=candidate["name"], phase=phase,
                      dispatch=dispatch, status=out.status, ok=out.ok, stopped=out.stopped, paused=out.paused,
                      cancel_ack=out.cancel_ack, cancel_return_code=out.cancel_return_code, arrival=out.pose)
                if out.stopped:
                    return out
                if out.detail.get("target_invalidated"):
                    self.retired[station].append(candidate["map"])
                    self.recovery_pending[station] = out.detail["old_uuid"]
                    if out.paused or self.node.pause_requested():
                        return manager.NavOutcome(paused=True)
                    continue
                if not (out.ok or out.paused):
                    self.excluded[station].add(candidate["name"])
                return out

        def navigate(self, goal, **kwargs):
            name = goal["name"]
            if name in ROWS:
                return self.navigate_view(name, "navigation_retry" if self.excluded[name] else "scheduled", **kwargs)
            return super().navigate(goal, **kwargs)

        def request_vision_restart(self, station=None):
            receipt = super().request_vision_restart(station)
            if self.stopped():
                return {"ok": False, "reason": "STOP already requested"}
            mailbox = runtime10.DATA / RUN.name / "manager/vision_restart.request"
            write_record(mailbox, {**receipt["request"], "seq": monotonic_ns(), "run_id": RUN.name,
                                   "plan_hash": MISSION["plan_hash"], "source": "ai_mission"})
            event(self, "vision_restart_delegated", station=station, mailbox=str(mailbox))
            return receipt

        def observe(self, station, *, watch=None, attempt=1):
            name = station["name"]
            if name not in ROWS:
                return super().observe(station, watch=watch, attempt=attempt)
            if self.stopped():
                return manager.ObsOutcome(stopped=True)
            active = self.active[name]
            observed = self.verified[name]
            missing = set(station["slots"]) - observed.keys()
            if attempt > 1 and self.has_budget(name):
                self.excluded[name].add(active["name"])
                changed = self.navigate_view(name, "vision_retry", watch=watch, timeout_s=100.0)
                if not changed.ok:
                    return manager.ObsOutcome(stopped=changed.stopped, paused=changed.paused)
                self.settle(watch=watch)
                active = self.active[name]
            variant = f"{active['name']}_a{attempt}_{uuid4().hex[:6]}"
            recorder = runtime10.DATA / RUN.name / "vision/records.jsonl"
            offset = recorder.stat().st_size if recorder.is_file() else 0
            out = super().observe({**station, "name": variant}, watch=watch, attempt=attempt)
            if out.stopped or out.paused:
                return out
            folder = self.node.run_dir / "patrol"
            records = folder / f"{variant}.jsonl"
            windows = json.loads((folder / f"window_{variant}.json").read_text(encoding="utf-8"))
            chosen = []
            if out.ok:
                # Use only temporally fresh frames captured by the unchanged observation window.
                begin, end = out.window["t0_sim"], out.window["t1_sim"]
                # The ROS perception summary intentionally omits ROI and visibility.
                # Join its window identities to the full same-run vision recorder.
                window_ids = {(frame["seq"], frame["sim_stamp"]) for frame in windows}
                fresh = []
                with recorder.open("rb") as source:
                    source.seek(offset)
                    for line in source:
                        if not line.endswith(b"\n"):
                            break
                        try:
                            frame = json.loads(line)
                        except (ValueError, UnicodeError):
                            continue
                        stamp = frame.get("sim_stamp", -1)
                        if (begin <= stamp <= end and (frame.get("seq"), stamp) in window_ids
                                and frame.get("tf", {}).get("ok")):
                            fresh.append(frame)
                with records.open("w", encoding="utf-8") as stream:
                    for frame in fresh:
                        stream.write(json.dumps(frame) + "\n")
                if any(f.get("decidable_slots") for f in fresh):
                    inventory = assess(records, folder / f"{variant}_inventory.json", self.catalog.scenario,
                                       rc=self.catalog.scene, plan=load_plan())
                    for row in inventory["slots"]:
                        if row["slot_id"] in missing and row["state"] != "UNKNOWN":
                            annotated = {**row, "station": name, "viewpoint": active["name"],
                                         "candidate_map": active["map"], "candidate_yaw": active["yaw"],
                                         "evidence": f"patrol/{variant}.jsonl", "attempt": attempt}
                            observed[row["slot_id"]] = annotated
                            chosen.append(row["slot_id"])
                    write_record(folder / f"verified_{name}.json", observed)
            out.ok = bool(out.ok and set(station["slots"]) <= observed.keys())
            event(self, "visual_evaluation", station=name, candidate=active["name"], attempt=attempt,
                  window=out.window, newly_verified=sorted(chosen), missing=sorted(set(station["slots"]) - observed.keys()),
                  ok=out.ok)
            return out

    # The frozen main and class methods resolve globals in the live runpy namespace.
    core["main"].__globals__["RosDriver"] = ViewpointDriver


def load_frozen(path, *args, **kwargs):
    if Path(path).resolve() == SOURCE:
        core = run_path(str(SOURCE), run_name="w211_frozen_patrol")
        install(core)
        return core["main"]()
    return run_path(path, *args, **kwargs)


runpy.run_path = load_frozen
sys.argv[0] = str(FORMAL)
run_path(str(FORMAL), run_name="__main__")
