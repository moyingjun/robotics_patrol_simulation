"""Bounded ROS Action STOP orchestration, independent of the transport."""

from time import monotonic


TERMINAL = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}


class StopAll:
    def __init__(self, transport, emit, clock=monotonic):
        self.io, self.emit, self.clock = transport, emit, clock
        self.cancels = []
        self.results = {}
        self.errors = {}
        self.pending = {}
        self.requests = set()
        self.acknowledged = set()
        self.goals = set()
        self.bulk_done = set()
        self.phase = "STOP_REQUESTED"

    def _phase(self, phase):
        self.phase = phase
        self.emit("stop_phase", phase=phase)

    def _error(self, key, reason):
        if key not in self.errors:
            self.errors[key] = reason
            self.emit("stop_error", request=key, reason=reason)

    def _start(self, kind, action, goal=None):
        request = (kind, action, goal)
        if request in self.requests:
            return
        self.requests.add(request)
        try:
            if kind == "cancel":
                self.emit("cancel_request", action=action, uuid=goal)
                future = self.io.cancel(action, goal)
            else:
                future = self.io.get_result(action, goal)
            self.pending[request] = future
        except Exception as exc:
            self._error(request, f"submission_failed:{exc}")

    def _collect(self):
        for request, future in tuple(self.pending.items()):
            if not future.done():
                continue
            del self.pending[request]
            kind, action, goal = request
            try:
                reply = future.result()
                if kind == "cancel":
                    self._ack(request, reply)
                else:
                    status = int(reply.status)
                    self.results[action, goal] = status
                    self.emit("action_result", action=action, uuid=goal, status=status,
                              outcome=TERMINAL.get(status, "UNCONFIRMED"),
                              nav2_error_code=getattr(reply.result, "error_code", None))
                    if status not in TERMINAL:
                        self._error(request, "non_terminal_action_result")
            except Exception as exc:
                self._error(request, f"response_failed:{exc}")

    def _ack(self, request, reply):
        _, action, goal = request
        code = int(reply.return_code)
        ids = [bytes(item.goal_id.uuid).hex() for item in reply.goals_canceling]
        ack = {"action": action, "uuid": goal, "return_code": code, "goals_canceling": ids}
        self.cancels.append(ack)
        self.emit("cancel_response", **ack)
        self.goals.update((action, item) for item in ids)
        if goal is None:
            self.bulk_done.add(action)
        if code == 0:
            self.acknowledged.update((action, item) for item in ids)
            if goal is not None and goal not in ids:
                self._error(request, "target_uuid_missing_from_ack")
        elif code != 3 or goal is None:
            self._error(request, f"cancel_rejected:{code}")
        # A goal already terminal at CancelGoal is still subject to GetResult.

    def _step(self):
        ready = {action for action in self.io.actions if self.io.ready(action)}
        self.goals.update(self.io.seen_active)
        for action in sorted(ready):
            self._start("cancel", action)
        self._collect()
        for action, goal in sorted(self.goals):
            if action not in ready:
                continue
            key = (action, goal)
            if (action in self.bulk_done and key not in self.acknowledged
                    and self.results.get(key) not in TERMINAL):
                self._start("cancel", action, goal)
            self._start("result", action, goal)
        return ready

    def _drained(self, ready):
        return (ready == set(self.io.actions) and self.bulk_done == ready
                and not self.pending and not self.io.active_goals() and not self.io.pending_submissions()
                and all(self.results.get(key) in TERMINAL for key in self.goals))

    def _report(self, ok, *, error=None, quiet=None):
        self._phase("STOPPED_SETTLED" if ok else "STOP_FAILED")
        active = sorted(self.io.active_goals())
        result = {
            "ok": ok, "phase": self.phase, "active_before": sorted({goal for _, goal in self.goals}),
            "cancels": self.cancels, "actions_checked": sorted(self.io.actions),
            "action_results": {goal: status for (_, goal), status in self.results.items()},
            "action_outcomes": [{"action": action, "uuid": goal, "status": status,
                                 "outcome": TERMINAL.get(status, "UNCONFIRMED")}
                                for (action, goal), status in sorted(self.results.items())],
            "pending": sorted([list(item) for item in self.pending], key=str),
            "remaining_active": active, "issues": [{"request": key, "reason": reason}
                                                    for key, reason in self.errors.items()],
            "pending_goal_submissions": sorted(self.io.pending_submissions()),
            "unverified_motion_risk": not ok,
        }
        if quiet is not None:
            result.update(quiet)
        if error:
            result["error"] = error
        return result

    def run(self, cancel_timeout, settle_timeout=8.0):
        self._phase("STOP_REQUESTED")
        self._phase("CANCELING")
        started = self.clock()
        deadline = started + cancel_timeout
        ready = set()
        cancel_reported = False
        while self.clock() < deadline:
            ready = self._step()
            if (not cancel_reported and self.bulk_done == set(self.io.actions)
                    and not any(request[0] == "cancel" for request in self.pending) and not self.errors):
                self._phase("CANCEL_CONFIRMED")
                cancel_reported = True
            if self.clock() - started >= 0.3 and self._drained(ready):
                break
            self.io.poll(deadline)
        else:
            for action in sorted(set(self.io.actions) - ready):
                self._error(("discovery", action, None), "action_endpoint_unavailable")
            for request in self.pending:
                self._error(request, "cancel_ack_timeout" if request[0] == "cancel"
                            else "action_result_timeout")
            for action, goal in sorted(self.io.pending_submissions()):
                self._error(("goal_submission", action, goal), "goal_acceptance_unconfirmed")
            return self._report(False, error="action_cancel_or_terminal_timeout")

        if self.errors:
            return self._report(False, error="action_cancel_or_terminal_failed")
        self._phase("ACTION_TERMINAL")
        self._phase("STOPPING")
        goal_set = self.goals.copy()
        self.io.begin_quiet(self.clock())
        deadline = self.clock() + settle_timeout
        while self.clock() < deadline:
            ready = self._step()
            for action, goal in sorted(self.goals - goal_set):
                self._error(("late_goal", action, goal), "goal_became_active_during_STOP")
            drained = self._drained(ready)
            if self.errors and drained:
                return self._report(False, error="new_or_unconfirmed_action_during_stop")
            if drained:
                quiet = self.io.quiet_evidence(self.clock())
                if quiet:
                    if len(self.goals) != len({goal for _, goal in self.goals}):
                        return self._report(False, error="ambiguous_uuid_across_action_endpoints")
                    return self._report(True, quiet=quiet)
            else:
                self.io.begin_quiet(self.clock())
            self.io.poll(deadline)
        for request in self.pending:
            self._error(request, "late_cancel_ack_timeout" if request[0] == "cancel" else "late_result_timeout")
        return self._report(False, error="continuous_zero_speed_or_action_drain_unconfirmed")
