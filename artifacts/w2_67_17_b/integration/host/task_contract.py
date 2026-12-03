"""Run-scoped, single-use task previews. Pure Python; no motion effects."""
from copy import deepcopy
from hashlib import sha256
import json
from time import monotonic
from uuid import uuid4


class PreviewError(ValueError):
    pass


def fingerprint(goals, return_home):
    return sha256(json.dumps({"goals": goals, "return_home": return_home},
                             sort_keys=True, allow_nan=False,
                             separators=(",", ":")).encode()).hexdigest()


class TaskPreviews:
    """Caller holds the workbench lock for every method.

    A new preview supersedes earlier work immediately, including requests still
    calculating. A receipt is bound to one run, mode grant, map and exact draft.
    """
    def __init__(self, run_id, clock=monotonic):
        self.run_id, self.clock = run_id, clock
        self.current = {}

    def begin(self, mode, goals, return_home, draft_id, revision, generation, map_version):
        if not isinstance(draft_id, str) or not 1 <= len(draft_id) <= 80:
            raise PreviewError("草稿标识无效，请重新生成预览。")
        if type(revision) is not int or revision < 0:
            raise PreviewError("草稿版本无效。")
        if type(return_home) is not bool:
            raise PreviewError("返航设置无效。")
        ticket = {"run_id": self.run_id, "mode": mode, "draft_id": draft_id,
                  "revision": revision, "generation": generation,
                  "map_version": map_version, "task_id": uuid4().hex,
                  "preview_id": uuid4().hex, "phase": "PLANNING",
                  "goals": deepcopy(goals), "return_home": return_home,
                  "fingerprint": fingerprint(goals, return_home),
                  "legs": [], "created_at": self.clock(), "consumed": False}
        self.current[mode] = ticket
        return ticket

    def finish(self, ticket, legs, first_plan, *, error=None):
        if self.current.get(ticket["mode"]) is not ticket:
            raise PreviewError("草稿或模式已经变化，本次预览已作废。")
        ticket.update({"legs": deepcopy(legs), "first_plan": deepcopy(first_plan),
                       "phase": "FAILED" if error else "PREVIEW", "error": error,
                       "expires": min(self.clock() + 90,
                                      (first_plan or {}).get("expires", self.clock() + 90))})
        ticket["length_m"] = round(sum(row.get("length_m", 0) for row in legs), 3)
        ticket["eta_s"] = sum(row.get("eta_s", 0) for row in legs)
        return self.public(ticket)

    def invalidate(self, mode=None, preview_id=None):
        for key in ([mode] if mode else list(self.current)):
            current = self.current.get(key)
            if current and (not preview_id or current["preview_id"] == preview_id):
                self.current.pop(key, None)

    def validate(self, mode, payload, goals, return_home, generation, map_version):
        ticket = self.current.get(mode)
        if not ticket or ticket.get("phase") != "PREVIEW" or ticket["consumed"]:
            raise PreviewError("请先预览完整路线，再确认执行。")
        fields = ("run_id", "draft_id", "revision", "task_id", "preview_id", "generation")
        if any(type(payload.get(key)) is not type(ticket[key]) or payload.get(key) != ticket[key]
               for key in fields):
            raise PreviewError("预览与当前草稿不一致，请重新预览。")
        if ticket["generation"] != generation or ticket["map_version"] != map_version:
            self.invalidate(mode)
            raise PreviewError("地图或模式权限已变化，请重新预览。")
        if self.clock() >= ticket["expires"]:
            self.invalidate(mode)
            raise PreviewError("路线预览已过期，请重新预览。")
        if fingerprint(goals, return_home) != ticket["fingerprint"]:
            raise PreviewError("目标、顺序或返航设置已变化，请重新预览。")
        return ticket

    def consume(self, ticket):
        if ticket["consumed"] or self.current.get(ticket["mode"]) is not ticket:
            raise PreviewError("这份预览已使用或作废。")
        ticket.update({"consumed": True, "phase": "EXECUTING"})

    @staticmethod
    def public(ticket):
        return deepcopy({key: value for key, value in ticket.items()
                         if key not in ("first_plan", "fingerprint")})
