"""Task workflow shared by point, station, slot and rule-generated drafts.

No ROS imports. All route computation and navigation remain on the operator
socket. The workbench lock protects admission/receipt consumption, never a
blocking RPC, so an urgent STOP is not queued behind a long computation.
"""
from math import isfinite
from threading import Thread
from time import monotonic

from task_contract import PreviewError


class TaskWorkflow:
    def invalidate_preview(self, mode, preview_id=None):
        with self.lock:
            self.previews.invalidate(mode, preview_id)
            if mode == "AI":
                self.ai["preview"] = None
        return {"ok": True}

    def _task_busy(self, mode):
        if self.switch.get("busy"):
            return "模式正在切换，请等待交接完成。"
        if self.stop_latched():
            return "安全停止已请求或锁存。"
        if self.mode != mode:
            return "请先切换到对应的任务模式。"
        if self.preview_inflight:
            return "上一份路线仍在计算或收尾，请稍候。"
        if self.ai_thread and self.ai_thread.is_alive():
            return "上一份 AI 任务仍在收尾，请稍候。"
        patrol = self.patrol_status()
        if patrol.get("capture_active") or getattr(self, "active_capture", None):
            return "实际观测仍在采集或收尾，请等待退出。"
        if (self.patrol_engine_alive() and (mode == "PATROL" or not patrol.get("pause_ready"))) or self.patrol_pending:
            return "巡检任务仍在运行或等待执行器接收。"
        return None

    def task_preview(self, mode, goals, return_home, payload):
        try:
            cleaned = self._clean_goals(goals)
            with self.lock:
                problem = self._task_busy(mode)
                if problem:
                    raise PreviewError(problem)
                state = self.operator_state()
                if not state.get("map_version"):
                    raise PreviewError("地图尚未就绪。")
                ticket = self.previews.begin(mode, cleaned, return_home,
                    payload.get("draft_id"), payload.get("revision"),
                    self.generation, state["map_version"])
                self.preview_inflight += 1
            legs, first_plan, error = [], None, None
            sequence = list(cleaned)
            start = None
            try:
                if return_home:
                    home = self.catalog.home_pose()
                    sequence.append({"kind": "point", "x_mm": home["x_mm"],
                                     "y_mm": home["y_mm"], "yaw_urad": home["yaw_urad"]})
                for index, goal in enumerate(sequence):
                    with self.lock:
                        if (self.stop_latched() or self.mode != mode
                                or self.generation != ticket["generation"]
                                or self.previews.current.get(mode) is not ticket):
                            raise PreviewError("草稿或模式已经变化，本次预览已作废。")
                    body = {"op": "route_only", "run_id": self.run.name,
                            "target": self._ai_target(goal),
                            "map_version": ticket["map_version"],
                            "prepare_first": index == 0}
                    if start:
                        body["start"] = start
                    answer = self.operator.call(body, timeout=55)
                    if not answer.get("ok"):
                        raise PreviewError(answer.get("error") or "路线无法计算")
                    leg = dict(answer["leg"])
                    leg.update({"index": index + 1, "goal": goal,
                                "role": "HOME" if index == len(cleaned) else "VISIT"})
                    legs.append(leg)
                    start = leg["goal_pose"]
                    if index == 0:
                        first_plan = answer.get("first_plan")
            except (OSError, ValueError, RuntimeError) as exc:
                error = f"第 {len(legs) + 1} 段未计算：{exc}"
                legs.append({"index": len(legs) + 1, "status": "NOT_CALCULATED", "error": str(exc)})
            finally:
                with self.lock:
                    self.preview_inflight -= 1
            with self.lock:
                if self.operator_state().get("map_version") != ticket["map_version"]:
                    error = "地图已变化，请重新预览。"
                public = self.previews.finish(ticket, legs, first_plan, error=error)
                if mode == "AI":
                    self.ai["preview"] = public
            self._event("task_preview", task_id=ticket["task_id"], mode=mode,
                        complete=error is None, legs=len(legs), run_id=self.run.name,
                        error=error, motion_dispatched=False)
            return {"ok": error is None, "error": error, "preview": public}
        except (OSError, ValueError, RuntimeError) as exc:
            return {"ok": False, "error": str(exc)}

    def ai_preview_only(self, goals, return_home=False, *, payload=None, **unused):
        return self.task_preview("AI", goals, return_home, payload or {})

    def ai_start(self, goals, return_home=False, *, payload=None, **unused):
        try:
            cleaned = self._clean_goals(goals)
            with self.lock:
                problem = self._task_busy("AI")
                if problem:
                    raise PreviewError(problem)
                ticket = self.previews.validate("AI", payload or {}, cleaned, return_home,
                    self.generation, self.operator_state().get("map_version"))
                if self.operator_state().get("phase") not in (
                        "ready", "arrived", "review_required", "draft", "preview"):
                    raise PreviewError("现场状态忙碌，请等待停稳后重新预览。")
                self.previews.consume(ticket)
                self.ai_cancel.clear()
                self._ai_generation = self.generation
                self._ai_first_plan = ticket.get("first_plan")
                self._ai_first_leg = ticket["legs"][0]
                self.ai.update({"phase": "RUNNING", "error": None, "report_error": None, "goals": cleaned,
                    "index": -1, "legs": [], "observations": [], "stage": None,
                    "started_at": monotonic(), "finished_at": None,
                    "return_home": return_home, "preview": None, "task_id": ticket["task_id"],
                    "preview_id": ticket["preview_id"], "source": str((payload or {}).get("source") or "MAP")})
                self.ai_thread = Thread(target=self._ai_run, args=(cleaned, return_home),
                                        name="b-ai-task", daemon=True)
                self.ai_thread.start()
            self._event("ai_start", count=len(cleaned), task_id=ticket["task_id"])
            return {"ok": True, "accepted": True, "task_id": ticket["task_id"]}
        except (OSError, ValueError, RuntimeError) as exc:
            return {"ok": False, "error": str(exc)}

    def patrol_goals(self, stations=None):
        names = stations if stations is not None else [row["internal_id"] for row in self.catalog.stations]
        if (not isinstance(names, list) or not names or not all(isinstance(name, str) for name in names)
                or len(names) != len(set(names))):
            raise PreviewError("请选择至少一个观察站，且不能重复。")
        available = {row["internal_id"] for row in self.catalog.stations}
        if any(name not in available for name in names):
            raise PreviewError("观察站不在当前路线中。")
        return [{"kind": "station", "id": "view:" + name} for name in names]

    def task_patrol_start(self, stations=None, label=None, *, payload=None):
        try:
            goals = self.patrol_goals(stations)
            with self.lock:
                problem = self._task_busy("PATROL")
                if problem:
                    raise PreviewError(problem)
                if self.patrol_status().get("home_paused"):
                    raise PreviewError("上一轮仅剩 HOME 返航，请点击继续完成返航。")
                ticket = self.previews.validate("PATROL", payload or {}, goals, True,
                    self.generation, self.operator_state().get("map_version"))
                self.previews.consume(ticket)
                self.patrol_pending = {"task_id": ticket["task_id"], "since": monotonic()}
                seq = self.patrol_command("start", stations=[g["id"].split(":", 1)[1] for g in goals],
                    mode="PATROL", label=label or "自动巡检", task_id=ticket["task_id"],
                    first_plan=ticket.get("first_plan"), preview_id=ticket["preview_id"])
                self.patrol_pending["seq"] = seq
            self._event("patrol_started", stations="、".join(g["id"] for g in goals),
                        task_id=ticket["task_id"])
            return {"ok": True, "task_id": ticket["task_id"]}
        except (OSError, ValueError, RuntimeError) as exc:
            return {"ok": False, "error": str(exc)}

    def _clean_goals(self, goals):
        if not isinstance(goals, list) or not 1 <= len(goals) <= 40:
            raise PreviewError("请选择 1–40 个目标。")
        slots = self.catalog.slot_scene
        racks = {row.get("rack_id") or row.get("id")
                 for row in self.catalog.scene.get("racks", [])}
        stations = {row["id"] for row in self.catalog.stations}
        cleaned = []
        for goal in goals:
            if not isinstance(goal, dict):
                raise PreviewError("目标格式无效。")
            kind = goal.get("kind")
            if kind == "station" and isinstance(goal.get("id"), str) and goal["id"] in stations:
                cleaned.append({"kind": kind, "id": goal["id"]})
            elif kind == "inspection" and isinstance(goal.get("id"), str) and goal["id"] in (slots.keys() | racks):
                cleaned.append({"kind": kind, "id": goal["id"]})
            elif kind == "point":
                values = [goal.get("x_mm"), goal.get("y_mm"), goal.get("yaw_urad", 0)]
                if not all(type(v) in (int, float) and isfinite(v) and v == int(v) for v in values):
                    raise PreviewError("地图目标必须使用有效的整数坐标。")
                if abs(values[0]) > 1_000_000 or abs(values[1]) > 1_000_000 or abs(values[2]) > 6_283_186:
                    raise PreviewError("地图目标超出有效范围。")
                cleaned.append({"kind": kind, "x_mm": int(values[0]), "y_mm": int(values[1]), "yaw_urad": int(values[2])})
            else:
                raise PreviewError("目标不存在，请重新选择观察站、货架或货位。")
        return cleaned
