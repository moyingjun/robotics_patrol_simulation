"""Publish per-request STOP progress without replacing the frozen STOP journal."""

from pathlib import Path

from w266_stop_control import utc_now, write_record


def progress_emitter(run_dir, latch, emit):
    request_id = latch.get("request_id")
    state = {"run_id": latch["run_id"], "request_id": request_id, "phase": "STOP_REQUESTED"}
    path = Path(run_dir) / "control" / "stop_progress.json"
    outcomes = {}
    warn = True

    def record(event, **fields):
        nonlocal warn
        emit(event, **fields)
        if not isinstance(request_id, str) or not request_id:
            return
        if event == "stop_phase":
            state["phase"] = fields["phase"]
        elif event == "action_result" and fields["status"] in {4, 5, 6}:
            action, goal = fields["action"], fields["uuid"]
            outcomes[action, goal] = {key: fields[key] for key in ("action", "uuid", "status", "outcome")}
        else:
            return
        try:
            write_record(path, {**state, "updated_utc": utc_now(),
                                "action_outcomes": list(outcomes.values())})
        except OSError as exc:
            if warn:
                emit("stop_progress_write_failed", error=str(exc))
                warn = False

    return record
