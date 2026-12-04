"""Recover a task brief after the launcher has stopped its workers."""
import argparse
from pathlib import Path

from backend.round_session import TASK, TERMINAL, brief, read


def recover(archive):
    patrol = read(archive / "control/patrol_status.json")
    task = patrol.get("task_id") or ""
    if not TASK.fullmatch(task):
        return False
    root = archive / "tasks" / task
    prior = read(root / "acceptance_brief.json")
    if (prior.get("run_id"), prior.get("task_id")) == (archive.name, task):
        return False
    stop = read(archive / "control/cancel_result.json")
    safety = ("STOPPED_SETTLED" if stop.get("ok") is True and stop.get("phase") == "STOPPED_SETTLED"
              else "STOP_OR_SETTLE_UNCONFIRMED")
    state = patrol.get("state")
    if state not in TERMINAL or patrol.get("engine_alive") is True or patrol.get("home_paused") is True:
        state = "FAILED"
    message = patrol.get("report_error") or "工作进程在保存任务简报前退出"
    brief(archive, root, safety, message, fallback_state=state, fallback_stations=patrol.get("stations"))
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    if recover(args.archive):
        print("已补写中断任务验收简报", flush=True)

