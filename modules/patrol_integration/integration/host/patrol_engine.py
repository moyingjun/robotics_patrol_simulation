"""Mission-engine variant used by the W2.67-17-B adapter.

W2.60 treats a degraded observation exactly like a navigation failure: after
the per-station observation retries are exhausted the engine registers a
failure, and the adapter's `max_consecutive = 1` turns that single failure into
a circuit-breaker abort of the whole patrol.  An observation failure means
"this station's evidence is insufficient" (camera frame quality, the robot no
longer standing on the anchor, a transient vision outage) -- it says nothing
about whether the next station can be reached.  This variant separates the two:

  * observation degraded  -> station not completed, mission continues, final
                             state INCOMPLETE + safe HOME;
  * navigation failure    -> skip the station after bounded retries, then
                             attempt the next station and HOME.

Both paths are bounded.  Re-driving to the observation anchor is capped at
REACQUIRE_MAX_ATTEMPTS per station, and consecutive degraded observations are
capped at MAX_CONSECUTIVE_OBSERVATION_FAILURES: once the cap is reached the
remaining stations are not observed (no more 18 s windows), the patrol still
returns HOME, and the mission ends INCOMPLETE.  Nothing is ever recorded as a
successful observation unless a window actually produced decidable frames.

No behaviour of the W2.60 file changes; this is a subclass imported by the B
adapter.
"""

import json

try:
    from modules.mission_manager.src import w260_manager as manager
except ImportError:
    import w260_manager as manager

REACQUIRE_MAX_ATTEMPTS = 2
MAX_CONSECUTIVE_OBSERVATION_FAILURES = 2
STATION_PHASE_NAV_FAILED = "NAV_FAILED"
# W2.69.2 F6.1-E: a station may change its starting pose via a nearby-aisle
# retreat at most twice.  After that the attempt ladder continues (original
# goal, alternate pose, via-HOME) but no further retreat is searched, so the
# robot cannot cycle around the same aisle indefinitely.
NEARBY_RECOVERY_LIMIT = 2


class ObservationTolerantEngine(manager.MissionEngine):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.observation_failures = 0
        self.consecutive_observation_failures = 0
        self.observation_budget_exhausted = False
        self.reacquire_attempts = {}
        self.terminal_reason = None
        self.anchor_gate = {}
        self.nav_failed_after_reacquire = set()

    # ------------------------------------------------------------ failures --
    def _register_failure(self, name):
        rec = self.stations_state.get(name) or {}
        if name in self.nav_failed_after_reacquire:
            # The re-drive to the observation anchor failed: this is a
            # navigation failure and must be reported as one, never as an
            # observation success or a mere evidence gap.
            rec["state"] = manager.ST_FAILED_NAV
            rec["last_fault"] = {"kind": manager.FAULT_NAV,
                                 "reason": "NAV_RECOVERY_FAILED",
                                 "station": name,
                                 "attempts": self.reacquire_attempts.get(name),
                                 "t_sim": self._t_sim()}
            if name not in self.failed:
                self.failed.append(name)
            self._journal("STATION_NAV_FAILED", station=name,
                          attempts=self.reacquire_attempts.get(name))
            self._persist()
            return
        observation_only = rec.get("state") == manager.ST_OBS_DEGRADED
        if name not in self.failed:
            self.failed.append(name)
        if observation_only:
            self.observation_failures = int(self.observation_failures) + 1
            self.consecutive_observation_failures = (
                int(self.consecutive_observation_failures) + 1)
            self._journal("OBSERVATION_DEGRADED_NOT_BREAKER", station=name,
                          observation_failures=self.observation_failures,
                          consecutive=self.consecutive_observation_failures)
            if (self.consecutive_observation_failures
                    >= MAX_CONSECUTIVE_OBSERVATION_FAILURES
                    and not self.observation_budget_exhausted):
                # Bounded, not a breaker: stop opening more windows, finish as
                # INCOMPLETE with a safe HOME leg once the remaining stations
                # have been passed over.
                self.observation_budget_exhausted = True
                self._journal("OBSERVATION_BUDGET_EXHAUSTED",
                              station=name,
                              consecutive=self.consecutive_observation_failures,
                              limit=MAX_CONSECUTIVE_OBSERVATION_FAILURES)
        else:
            self._set_recovery("NONE", None, "")
            self._journal("STATION_NAV_FAILED", station=name,
                          reason=(rec.get("last_fault") or {}).get("reason"),
                          attempts=rec.get("nav_attempts"))
        self._persist()

    def _finish(self, state, reason=None, **extra):
        self.terminal_reason = reason
        return super()._finish(state, reason=reason, **extra)

    # --------------------------------------------------------- observation --
    def _observe_station(self, st, rec):
        """Re-acquire the anchor (bounded), then observe only if it holds.

        A pause hands control to the operator and cancels the in-flight goal.
        If the robot was moved while paused, every frame of the next window
        fails the anchor gate.  Re-driving first recovers the station; when the
        re-drive itself fails, the station is a *navigation* failure; when the
        operator still holds the controller, nothing is driven and the station
        is reported as an evidence gap.
        """
        name = st["name"]
        if self.observation_budget_exhausted:
            # A run-level budget already spent: do not open more windows.
            rec["state"] = manager.ST_OBS_DEGRADED
            rec["anchor_gate"] = {"phase": "OBSERVATION_BUDGET_EXHAUSTED"}
            self._persist()
            return manager.ObsOutcome(
                ok=False, frames=0, vision_ok=True,
                detail={"reason": "OBSERVATION_BUDGET_EXHAUSTED"})

        reacquire = getattr(self.driver, "reacquire_station", None)
        if reacquire is not None:
            ok, detail, attempts = self._reacquire(st, rec, reacquire)
            self.anchor_gate[name] = detail
            self.reacquire_attempts[name] = attempts
            rec["anchor_gate"] = detail
            if detail.get("phase") == "STOP_REQUESTED":
                return manager.ObsOutcome(stopped=True)
            if not ok:
                if detail.get("phase") == "OPERATOR_ACTIVE":
                    self._fault(manager.FAULT_OBSERVATION, name, "OPERATOR_ACTIVE",
                                attempt=rec["obs_attempts"] + 1, attempts=attempts)
                    rec["state"] = manager.ST_OBS_DEGRADED
                    self._set_recovery("POSE_CHECK", name,
                                       "操作员仍在接管 %s，未开始采集" % name)
                    self._persist()
                    return manager.ObsOutcome(
                        ok=False, frames=0, vision_ok=True,
                        detail={"reason": "OPERATOR_ACTIVE", "attempts": attempts})
                # The anchor could not be reached: navigation failure.
                self.nav_failed_after_reacquire.add(name)
                self._fault(manager.FAULT_NAV, name, "NAV_RECOVERY_FAILED",
                            attempt=rec["obs_attempts"] + 1, attempts=attempts,
                            nav_status=detail.get("nav_status"))
                self._set_recovery("REACQUIRE_FAILED", name,
                                   "重新导航到 %s 观察位失败（%d 次）" % (name, attempts))
                rec["state"] = manager.ST_FAILED_NAV
                self._persist()
                return manager.ObsOutcome(
                    ok=False, frames=0, vision_ok=True,
                    detail={"reason": "NAV_RECOVERY_FAILED", "attempts": attempts})
            if detail.get("phase") == "REACQUIRED":
                self._journal("ANCHOR_REACQUIRED", station=name, attempts=attempts)
                self._set_recovery("NONE", None, "")

        out = super()._observe_station(st, rec)
        if out.ok:
            self.consecutive_observation_failures = 0
        return out

    def _reacquire(self, st, rec, reacquire):
        """Call the driver's re-drive at most REACQUIRE_MAX_ATTEMPTS times."""
        name = st["name"]
        attempts = 0
        detail = {}
        ok = False
        while attempts < REACQUIRE_MAX_ATTEMPTS:
            attempts += 1
            try:
                ok, detail = reacquire(st)
            except Exception as exc:                     # never hide a driver bug
                ok, detail = False, {"phase": "REACQUIRE_ERROR", "error": repr(exc)}
            detail = dict(detail or {})
            detail["attempts"] = attempts
            self._journal("ANCHOR_REACQUIRE_ATTEMPT", station=name, attempt=attempts,
                          phase=detail.get("phase"),
                          nav_ok=bool(detail.get("nav_ok")),
                          nav_status=detail.get("nav_status"))
            self._persist()
            if ok:
                return True, detail, attempts
            if detail.get("phase") in ("OPERATOR_ACTIVE", "STOP_REQUESTED"):
                return False, detail, attempts
            if self.stop_requested():
                return False, {"phase": "STOP_REQUESTED", "attempts": attempts}, attempts
        return False, detail, attempts


def terminal_note(state, *, nav_failed=False, missing=None, budget_exhausted=False,
                  reason=None):
    """One plain-language line for the three outcomes the operator must tell apart."""
    if state == manager.COMPLETED:
        return "完整巡检完成"
    if state == manager.INCOMPLETE:
        if budget_exhausted:
            return "连续多个观察位没有取得证据，已停止后续采集并安全返航（未完成）"
        if missing:
            return "部分观察位未取得证据，已安全返航（未完成）"
        return "巡检未完整完成，已安全返航"
    if state == manager.ABORTED_SAFE_HOME:
        text = str(reason or "")
        if nav_failed or "consecutive_nav_failures" in text:
            return "导航失败，已安全中止并返回 HOME"
        return "连续失败触发熔断，已安全中止并返回 HOME"
    if state == manager.FAILED:
        return "无法安全结束任务"
    if state == manager.STOPPED:
        return "操作员停止"
    return None


def station_notes(stations_state, gate_by_station=None):
    """Human-readable per-station explanation for failed/degraded stations."""
    gate_by_station = gate_by_station or {}
    notes = {}
    for name, rec in (stations_state or {}).items():
        state = rec.get("state")
        if state not in (manager.ST_OBS_DEGRADED, manager.ST_FAILED_NAV):
            continue
        gate = gate_by_station.get(name) or {}
        phase = gate.get("phase")
        attempts = gate.get("attempts")
        if state == manager.ST_FAILED_NAV:
            text = "重新导航到观察位失败%s，判为导航失败" % (
                "（%d 次）" % attempts if isinstance(attempts, int) else "")
        elif phase == "OBSERVATION_BUDGET_EXHAUSTED":
            text = "连续多个观察位没有取得证据，已停止后续采集并安全返航"
        elif phase == "OPERATOR_ACTIVE":
            text = "恢复时机器人不在观察位，操作员仍在接管，本观察位未取得证据"
        elif phase == "ON_ANCHOR":
            text = "机器人位于观察位，但窗口内没有可判定的相机帧"
        elif phase == "OFF_ANCHOR":
            text = "恢复时机器人不在观察位，已尝试重新到站，本观察位未取得证据"
        else:
            fault = (rec.get("last_fault") or {}).get("reason") or "OBS_EVIDENCE_INSUFFICIENT"
            text = manager.human_reason(fault) or "观察证据不足"
        notes[name] = text
    return notes


# 任务层决定观察站顺序、有限重试和返航。路径规划和速度计算交给 Nav2。
class RecoveryPatrolEngine(ObservationTolerantEngine):
    """Bounded recovery for the live patrol adapter."""

    def __init__(self, *args, home_approach=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.home_approach = home_approach
        self.arrival_targets = {}
        # W2.69.2 F6.1-E: nearby-aisle recoveries used per station, read from
        # the run's own manager journal so the count survives an engine restart
        # (pause/resume builds a new engine).  A station that keeps stalling
        # must not cycle between the same retreat points forever.
        self._nearby_used_cache = {}

    def _journal(self, event, **fields):
        super()._journal(event, run_id=self.driver.run.name,
                         task_id=self.driver.task_id, **fields)

    def _activity(self, phase, **fields):
        """Phase telemetry for the operator panel; a driver without the hook
        (the offline simulator, an older adapter) simply reports nothing."""
        setter = getattr(self.driver, "set_activity", None)
        if setter is not None:
            try:
                setter(phase, **fields)
            except Exception:
                pass

    def _nearby_used(self, name):
        """Retreat points already used at `name`, from manager_events.jsonl.

        The engine writes NAV_RECOVERY / NEARBY_AISLE before each retreat, so
        the journal is the durable record (a resumed engine reads the same
        file).  Only for reporting the count and passing `trace` to the driver;
        if the journal is unreadable the engine falls back to its in-memory
        cache instead of failing.
        """
        points = []
        path = self.events_path
        try:
            for line in path.read_text(encoding='utf-8', errors='replace').splitlines()[-2000:]:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if (row.get('event') == 'NAV_RECOVERY'
                        and row.get('strategy') == 'NEARBY_AISLE'
                        and row.get('station') == name):
                    target = row.get('target')
                    if (isinstance(target, list) and len(target) == 2
                            and all(type(v) in (int, float) for v in target)):
                        points.append([float(target[0]), float(target[1])])
        except OSError:
            points = list(self._nearby_used_cache.get(name, []))
        self._nearby_used_cache[name] = list(points)
        return points

    def _navigate_station(self, st, rec):
        out = super()._navigate_station(st, rec)
        if not (out.ok or out.stopped or out.paused):
            self._journal("STATION_SKIPPED", station=st["name"], reason=out.reason(),
                          attempts=rec["nav_attempts"], detail=out.detail)
        return out

    def _nav_once(self, name, goal, attempt, via_home):
        station = next(st for st in self.stations if st["name"] == name)
        targets = [goal, goal, *self.driver.station_alternates(station)]
        if attempt > len(targets):
            return manager.NavOutcome(detail={"reason": "NO_ALTERNATE_OBSERVATION_POSE"})
        target = targets[attempt - 1]
        fault = self.stations_state[name].get("last_fault") or {}
        used_nearby = self._nearby_used(name)
        limit = NEARBY_RECOVERY_LIMIT
        if attempt == 2 and fault.get("reason") in {
                "STALLED_STATIONARY", "STALLED_NO_DISPLACEMENT", "COLLISION_MONITOR_STOP",
                "NAV_ABORTED"}:
            if len(used_nearby) >= limit:
                # This station already used its nearby-aisle recoveries and did
                # not reach the goal (typically a resumed engine): do not search
                # a third retreat.  The normal attempt ladder continues — the
                # original goal is still retried here — so this is a recorded
                # limit, not a skip by itself.  If the ladder later exhausts,
                # the usual STATION_SKIPPED records the final reason.
                self._journal("NAV_RECOVERY_EXHAUSTED", station=name,
                              attempt=attempt, used=list(used_nearby),
                              limit=limit)
            else:
                # Phase telemetry only: lets an operator/test time a STOP or
                # PAUSE against the recovery step; never read back by control.
                self._activity("RECOVERY_SEARCH", station=name,
                               attempt=attempt)
                nearby = self.driver.aisle_recovery_goal(self.home, trace=list(used_nearby))
                if nearby:
                    self._journal("NAV_RECOVERY", station=name, attempt=attempt,
                                  strategy="NEARBY_AISLE", target=nearby["map"],
                                  count=len(used_nearby) + 1)
                    self._activity("NEARBY_ESCAPE", station=name,
                                   attempt=attempt, map=nearby["map"])
                    transit = self.driver.navigate(nearby, watch=self.watch, timeout_s=18,
                                                   obstacle_retry=False)
                    self._journal("NAV_NEARBY_LEG", station=name, attempt=attempt,
                                  ok=bool(transit.ok), reason=None if transit.ok else transit.reason())
                    if transit.stopped or transit.paused:
                        return transit
        if via_home and attempt == self.policy.nav.via_home_from_attempt:
            # Change the starting pose once before retrying the original observation point.
            home = {"name": "HOME", "map": self.home["map"], "yaw": self.home.get("yaw")}
            if not self.driver._at_station((*home["map"], home["yaw"])):
                self._journal("NAV_RECOVERY", station=name, attempt=attempt,
                              strategy="VIA_HOME", target=home["map"])
                transit = self.driver.navigate(home, watch=self.watch, timeout_s=50,
                                               via_home=True, obstacle_retry=False)
                self._journal("NAV_VIA_HOME_LEG", station=name, attempt=attempt,
                              ok=bool(transit.ok), reason=None if transit.ok else transit.reason())
                if transit.stopped or transit.paused:
                    return transit
                if transit.ok:
                    target = goal
        if attempt > 1:
            self._journal("NAV_RECOVERY", station=name, attempt=attempt,
                          reason=fault.get("reason"), strategy=target.get("alternate", "REPLAN"),
                          target=target["map"])
        self._journal("NAV_ATTEMPT", station=name, attempt=attempt,
                      strategy=target.get("alternate", "REPLAN" if attempt > 1 else "SAME_GOAL"),
                      target=target["map"])
        self._activity("STATION_NAVIGATION", station=name,
                       attempt=attempt, map=target["map"])
        out = self.driver.navigate(target, watch=self.watch,
                                   timeout_s=goal.get("nav_timeout_s") or 75,
                                   obstacle_retry=attempt == 1)
        if out.ok and target.get("alternate"):
            self.arrival_targets[name] = target
        return out

    def _observe_station(self, st, rec):
        return super()._observe_station(self.arrival_targets.get(st["name"], st), rec)

    def _navigate_home_attempt(self, goal, attempt):
        if attempt > 1:
            prev = (self.home_leg or {}).get("nav", {})
            self._journal("NAV_RECOVERY", station="HOME", attempt=attempt,
                          reason=prev.get("reason"),
                          strategy="APPROACH_THEN_HOME" if attempt == 3 and self.home_approach
                          else "REPLAN")
        if attempt == 3 and self.home_approach:
            approach = self.driver.navigate({**self.home_approach, "name": "HOME_APPROACH"},
                                            watch=self.watch, timeout_s=50, obstacle_retry=False)
            self._journal("HOME_APPROACH_RESULT", station="HOME", attempt=attempt,
                          ok=approach.ok, reason=None if approach.ok else approach.reason())
            if approach.stopped or approach.paused:
                return approach
        return self.driver.navigate(goal, watch=self.watch, timeout_s=goal.get("nav_timeout_s") or 75,
                                    obstacle_retry=False)

    def _go_home(self, reason):
        out = super()._go_home(reason)
        result = "HOME_REACHED" if out.ok else "HOME_UNREACHED"
        interrupted = bool(out.nav.get("stopped"))
        stop = None
        if not out.ok and not interrupted:
            try:
                stop = self.driver.finish_unreached_home()
            except Exception as error:
                stop = "STOP_FAILED"
                self._journal("HOME_STOP_ERROR", error=str(error))
        if self.home_leg is not None:
            self.home_leg.update(result=result, safe_stop=stop)
        self._journal("HOME_RESULT", station="HOME", result=result, attempts=out.attempts,
                      reason=(self.home_leg or {}).get("nav", {}).get("reason"), pose=out.pose,
                      interrupted=interrupted, safe_stop=stop)
        return out
