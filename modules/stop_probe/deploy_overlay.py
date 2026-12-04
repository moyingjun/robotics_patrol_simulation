"""Prepare a hash-pinned 8848 candidate copy. Does not start services."""

import argparse
import ast
from difflib import unified_diff
from hashlib import sha256
from pathlib import Path
from shutil import copy2, copytree, ignore_patterns
from tempfile import TemporaryDirectory


HERE = Path(__file__).resolve().parent
EXPECTED = {
    "backend/tools/w266_stop_stack.py": "5e90086976d036b176ef0b60bbee3e9fb4e8f747f77c2c18abace6ce5d288459",
    "backend/tools/w266_send_goal.py": "4ea6da2d22c50b0a3007f2799aa655683ff856eeda0504e1a2d0632bf8e2aadb",
    "backend/src/w266_map_gateway.py": "c358e2e94f37d308517ca5220625fc06cb10470da07eff4af878bba44c7b4886",
    "backend/src/w266_stop_control.py": "cc967225ce0d8e71d16b929f39475ec9d05474ca6a87b602e2d037f70a9eb8c7",
}


def once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"overlay anchor missing or repeated: {old!r}")
    return text.replace(old, new, 1)


def change_stop(text):
    func = next(node for node in ast.parse(text).body
                if isinstance(node, ast.FunctionDef) and node.name == "verify_navigation_stop")
    lines = text.splitlines(keepends=True)
    text = "".join(lines[:func.lineno - 1] + lines[func.end_lineno:])
    text = once(text, "from w266_read_gt import read_gt", "from ros_stop_all import verify_navigation_stop")
    text = once(text, "verify_navigation_stop(args.cancel_timeout, emit)",
                "verify_navigation_stop(args.cancel_timeout, emit, run_dir)")
    text = once(text, "def goal_hex(goal_id):\n    return bytes(goal_id.uuid).hex()\n\n\n", "")
    text = once(text, '\nACTION = "/navigate_to_pose"\nGT_TOPIC = "/world/default/dynamic_pose/info"\nSETTLE_TIMEOUT = 8.0\n', "")
    for name in ("math", "queue", "threading"):
        text = once(text, f"import {name}\n", "")
    return once(text, "ACTIVE, CANCELED, QuietWindow, cancel_reply_error, stop_outcome, utc_now, write_record,",
                "stop_outcome, utc_now, write_record,")


def change_gateway(text):
    text = once(text, "def execute_operator_stop(run_dir):",
                "from stop_submission import submission_lock\n\n\ndef execute_operator_stop(run_dir):")
    return once(text, '                        state = stop_control.request(meta["run_id"])',
                '                        with submission_lock(run_dir):\n'
                '                            state = stop_control.request(meta["run_id"])')


def change_sender(text):
    start = text.index("        if args.run_dir and not args.plan_only:")
    end = text.index("        rclpy.spin_until_future_complete(node, send_future", start)
    block = """        record = None
        if args.plan_only:
            send_future = client.send_goal_async(goal)
        else:
            from unique_identifier_msgs.msg import UUID

            sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
            from stop_submission import start_goal, update_goal

            try:
                if not args.run_dir:
                    raise RuntimeError("motion requires an isolated run directory")
                record, send_future = start_goal(
                    args.run_dir, "/" + action_name,
                    lambda value: client.send_goal_async(goal, goal_uuid=UUID(uuid=list(value.bytes))),
                )
            except (OSError, RuntimeError, ValueError) as exc:
                payload.update(error=str(exc), ended_at=utc_now())
                write_payload(args.result_json, payload)
                return 4
"""
    text = text[:start] + block + text[end:]
    text = once(text, '        payload["goal_accepted"] = bool(handle.accepted)',
                '        if record is not None:\n'
                '            update_goal(record, "ACCEPTED" if handle.accepted else "REJECTED")\n'
                '        payload["goal_accepted"] = bool(handle.accepted)')
    return once(text, "        status = int(wrapped.status)",
                '        status = int(wrapped.status)\n'
                '        if record is not None and status in {4, 5, 6}:\n'
                '            update_goal(record, "FINISHED")')


def overlay(source, out):
    source, out = source.resolve(), out.resolve()
    if out == source or source in out.parents or out.exists():
        raise ValueError("output must be a new directory outside the current candidate")
    changes = {
        "backend/tools/w266_stop_stack.py": change_stop,
        "backend/src/w266_map_gateway.py": change_gateway,
        "backend/tools/w266_send_goal.py": change_sender,
    }
    edited = {}
    for name, expected in EXPECTED.items():
        raw = (source / name).read_bytes()
        if sha256(raw).hexdigest() != expected:
            raise ValueError(f"unexpected base hash: {name}")
        if name in changes:
            before = raw.decode("utf-8").replace("\r\n", "\n")
            after = changes[name](before)
            ast.parse(after, filename=name)
            edited[name] = before, after

    with TemporaryDirectory(dir=out.parent, prefix=".w26708r1-") as temp:
        stage = Path(temp) / "candidate"
        for name in ("ready", "backend/src", "backend/tools", "backend/config", "backend/web", "ui_prototype"):
            copytree(source / name, stage / name, ignore=ignore_patterns("__pycache__", "*.pyc"))
        (stage / "backend" / "runs").mkdir()
        diff = []
        for name, (before, after) in edited.items():
            (stage / name).write_text(after, encoding="utf-8", newline="\n")
            diff.extend(unified_diff(before.splitlines(keepends=True), after.splitlines(keepends=True),
                                     f"base/{name}", f"candidate/{name}"))
        for name in ("ros_stop_all.py", "stop_all.py"):
            copy2(HERE / name, stage / "backend/tools" / name)
        copy2(HERE / "stop_submission.py", stage / "backend/src/stop_submission.py")
        (stage / "W2_67_08R1.diff").write_text("".join(diff), encoding="utf-8", newline="\n")
        stage.rename(out)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(overlay(args.base, args.output))
