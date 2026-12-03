"""W2.67-15-S2-C2 real-route driver.

Speaks the frozen Phase A operator UNIX-socket protocol outside the namespace:
draft -> preview -> confirm for HOME->A1->A2->B1->B2->HOME, then one controlled
STOP-cancel while moving.  Records the independent Gazebo GT trajectory, the
official Phase A settle receipt, the Nav2 command chain and the STOP receipt.

Nothing here fabricates a result: a leg passes only when the Action really
succeeded, the robot really settled, and Gazebo GT shows real displacement.
"""
import json
import math
from pathlib import Path
import socket
import sys
from time import monotonic, sleep
import traceback

LEGS = [
    ("HOME", "A1", 1.25, -0.60, 1.5707963267948966),
    ("A1", "A2", 3.95, -0.60, 1.5707963267948966),
    ("A2", "B1", 3.95, 0.60, -1.5707963267948966),
    ("B1", "B2", 1.25, 0.60, -1.5707963267948966),
    ("B2", "HOME", 0.0, 0.0, 0.0),
]
STOP_LEG = ("HOME", "A1", 1.25, -0.60, 1.5707963267948966)


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name("." + path.name + ".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=1) + "\n",
                    encoding="utf-8")
    temp.replace(path)


def qyaw(q):
    return math.atan2(2 * (q.get("w", 0.0) * q.get("z", 0.0) + q.get("x", 0.0) * q.get("y", 0.0)),
                      1 - 2 * (q.get("y", 0.0) ** 2 + q.get("z", 0.0) ** 2))


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Operator:
    def __init__(self, run):
        self.run = Path(run)
        self.socket = self.run / "operator.sock"

    def call(self, body, timeout=45):
        with socket.socket(socket.AF_UNIX) as wire:
            wire.settimeout(timeout)
            wire.connect(str(self.socket))
            wire.sendall((json.dumps(body, ensure_ascii=False, allow_nan=False) + "\n").encode())
            with wire.makefile("rb") as response:
                line = response.readline(1 << 20)
        return json.loads(line)


def read_state(run):
    return read_json(Path(run) / "state.json", {}) or {}


def wait_state(run, predicate, timeout, interval=0.12):
    end = monotonic() + timeout
    last = {}
    while monotonic() < end:
        last = read_state(run)
        if last and predicate(last):
            return last
        sleep(interval)
    raise TimeoutError(f"state condition not reached: {last.get('phase')}")


def gt_rows(run):
    rows = []
    try:
        with (Path(run) / "gt.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                rows.append(row)
    except OSError:
        pass
    return rows


def gt_map(row, offset):
    xyz = row.get("xyz", {})
    return (xyz.get("x", 0.0) - offset[0], xyz.get("y", 0.0) - offset[1])


def gt_yaw(row):
    return qyaw(row.get("q", {}))


def gt_path(rows, start, end, offset, max_gap=1.2):
    picked = [row for row in rows if start - 0.2 <= row.get("monotonic", -1e9) <= end + 0.4]
    points = [(row.get("monotonic", 0.0), gt_map(row, offset), gt_yaw(row)) for row in picked]
    length = 0.0
    for (t0, a, _), (t1, b, _) in zip(points, points[1:]):
        if t1 - t0 <= max_gap:
            length += dist(a, b)
    return points, length


def watch_rows(run):
    rows = []
    try:
        with (Path(run) / "c2-watch.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
    except OSError:
        pass
    return rows


def watch_graph(run):
    for row in watch_rows(run):
        if row.get("event") == "graph":
            return row
    return {}


def nonzero(value):
    return value is not None and (abs(value.get("linear", 0)) > 0.01 or abs(value.get("angular", 0)) > 0.01)


def events_for(run, plan_id):
    rows = []
    try:
        with (Path(run) / "operator-events.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if row.get("plan_id") == plan_id or (
                        plan_id and row.get("event") == "physical_settle"
                        and row.get("uuid") and row.get("uuid") == plan_id):
                    rows.append(row)
    except OSError:
        pass
    return rows


def load_events(run):
    rows = []
    try:
        with (Path(run) / "operator-events.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
    except OSError:
        pass
    return rows


def leg_events(rows, plan_id):
    result = {"dispatch": None, "terminal": None, "settle": None, "bound": None, "rejections": []}
    uuid = None
    for row in rows:
        event = row.get("event")
        if event == "dispatch" and row.get("plan_id") == plan_id:
            uuid = row.get("uuid")
            result["dispatch"] = row
        elif event == "action_terminal" and (uuid is None or row.get("uuid") == uuid):
            if uuid is not None and row.get("uuid") == uuid:
                result["terminal"] = row
        elif event == "physical_settle" and uuid is not None and row.get("uuid") == uuid:
            result["settle"] = row
        elif event == "executed_path_bound" and uuid is not None and row.get("uuid") == uuid:
            result["bound"] = row
        elif event in ("request_rejected", "navigation_error", "route_invalidated",
                       "live_input_invalidated", "review_invalidated") and (
                row.get("plan_id") == plan_id or row.get("uuid") == uuid):
            result["rejections"].append({"event": event, "detail": row.get("detail") or row.get("reason")})
    result["uuid"] = uuid
    return result


def wait_rest(run, timeout=30):
    return wait_state(run, lambda s: s.get("phase") in ("ready", "arrived")
                      and s.get("restful") is True and s.get("owner") is None
                      and s.get("arbiter_ready") is True, timeout)


def plan_leg(op, run, target, log):
    state = wait_rest(run)
    body = {"op": "draft", "run_id": run.name, "map_version": state["map_version"],
            "target": {"kind": "point", "x": target[0], "y": target[1], "yaw": target[2]}}
    answer = op.call(body)
    if not answer.get("ok"):
        raise RuntimeError(f"draft rejected: {answer}")
    revision = answer["revision"]
    answer = op.call({"op": "preview", "run_id": run.name, "revision": revision}, timeout=50)
    if not answer.get("ok"):
        raise RuntimeError(f"preview rejected: {answer}")
    plan = answer["plan"]
    log.write(json.dumps({"event": "preview", "monotonic": monotonic(), "plan_id": plan["plan_id"],
                          "length_m": plan["length_m"], "eta_s": plan["eta_s"],
                          "goal": plan["goal_pose"]}) + "\n")
    return plan


def confirm_leg(op, run, plan, log):
    body = {"op": "confirm", "run_id": run.name, "plan_id": plan["plan_id"],
            "plan_hash": plan["plan_hash"], "map_version": plan["map_version"],
            "start_pose": plan["start_pose"], "goal_pose": plan["goal_pose"],
            "revision": plan["revision"], "confirmed": True}
    sent = monotonic()
    answer = op.call(body, timeout=50)
    log.write(json.dumps({"event": "confirm", "monotonic": monotonic(), "accepted": bool(answer.get("ok")),
                          "error": answer.get("error"), "plan_id": plan["plan_id"]}) + "\n")
    if not answer.get("ok"):
        raise RuntimeError(f"confirm rejected: {answer}")
    return sent


def wait_terminal(run, timeout=110):
    end = monotonic() + timeout
    last = {}
    while monotonic() < end:
        last = read_state(run)
        phase = last.get("phase")
        if phase in {"arrived", "review_required", "stopped", "stop_failed", "stopping"}:
            return last
        sleep(0.12)
    return {**last, "phase": last.get("phase") or "timeout"}


def analyse_leg(run, plan, events, state, t_send, t_end, offset, target, from_name, to_name):
    found = leg_events(events, plan["plan_id"])
    uuid = found.get("uuid")
    dispatch = found.get("dispatch") or {}
    terminal = found.get("terminal") or {}
    settle_event = found.get("settle") or {}
    settle = state.get("settle") or {}
    start_gt = dispatch.get("monotonic", t_send)
    end_gt = (settle_event.get("monotonic") or terminal.get("monotonic") or t_end)
    points, gt_length = gt_path(gt_rows(run), start_gt, end_gt, offset)
    gt_start = points[0][1] if points else None
    gt_end = points[-1][1] if points else None
    gt_yaw_end = points[-1][2] if points else None
    straight = dist((plan["start_pose"]["x"], plan["start_pose"]["y"]),
                    (plan["goal_pose"]["x"], plan["goal_pose"]["y"]))
    actual = state.get("actual_path") or []
    actual_length = sum(dist(a, b) for a, b in zip(actual, actual[1:]))
    trajectory = state.get("trajectory") or []
    traj_length = sum(dist(a, b) for a, b in zip(trajectory, trajectory[1:]))
    samples = [row for row in watch_rows(run)
               if row.get("event") == "sample" and start_gt - 0.3 <= row.get("monotonic", 0) <= end_gt + 0.6]
    chain = {"cmd_vel_nav": any(nonzero((row.get("cmd") or {}).get("/cmd_vel_nav")) for row in samples),
             "cmd_vel_arbitrated": any(nonzero((row.get("cmd") or {}).get("/cmd_vel_arbitrated")) for row in samples),
             "cmd_vel_smoothed": any(nonzero((row.get("cmd") or {}).get("/cmd_vel_smoothed")) for row in samples),
             "cmd_vel_final": any(nonzero((row.get("cmd") or {}).get("/cmd_vel")) for row in samples),
             "collision_states": sorted({(row.get("collision") or {}).get("state") for row in samples
                                         if row.get("collision")})}
    goal = plan["goal_pose"]
    checks = {
        "action_succeeded": terminal.get("status") == 4,
        "operator_arrived": state.get("phase") == "arrived",
        "goal_matches_target": dist((goal["x"], goal["y"]), target[:2]) <= 0.02
        and abs(wrap(goal["yaw"] - target[2])) <= 0.02,
        "settle_error_within": settle.get("pose_error_m") is not None
        and settle.get("pose_error_m") <= 0.10 and settle.get("yaw_error_rad") is not None
        and settle.get("yaw_error_rad") <= 0.15,
        "gt_real_displacement": gt_length >= max(0.35, 0.5 * straight),
        "gt_goal_reached": bool(gt_end) and dist(gt_end, target[:2]) <= 0.30,
        "gt_yaw_reached": gt_yaw_end is not None and abs(wrap(gt_yaw_end - target[2])) <= 0.35,
        "executed_path_bound": len(actual) >= 2 and actual_length >= 0.5 * straight,
        "chain_all_stages": all(chain[key] for key in ("cmd_vel_nav", "cmd_vel_arbitrated",
                                                      "cmd_vel_smoothed", "cmd_vel_final")),
        "control_released": (state.get("owner") is None and state.get("restful") is True),
        "no_rejection": not found["rejections"],
    }
    return {
        "from": from_name, "to": to_name,
        "target_map": {"x": target[0], "y": target[1], "yaw": target[2]},
        "plan": {"plan_id": plan["plan_id"], "plan_hash": plan["plan_hash"],
                 "map_version": plan["map_version"], "path_length_m": plan["length_m"],
                 "eta_s": plan["eta_s"], "path": plan["path"],
                 "start_pose": plan["start_pose"], "goal_pose": plan["goal_pose"]},
        "action": {"uuid": uuid, "accepted": bool(found.get("dispatch")),
                   "terminal_status": terminal.get("status"),
                   "dispatch_monotonic": dispatch.get("monotonic"),
                   "terminal_monotonic": terminal.get("monotonic"),
                   "duration_s": (terminal.get("monotonic") - dispatch.get("monotonic"))
                   if terminal.get("monotonic") and dispatch.get("monotonic") else None},
        "settle_official": settle,
        "executed_path": actual,
        "executed_path_length_m": actual_length,
        "trajectory": trajectory,
        "trajectory_length_m": traj_length,
        "gt": {"samples": len(points),
               "path_length_m": gt_length,
               "displacement_m": dist(gt_start, gt_end) if gt_start and gt_end else None,
               "start_map": gt_start, "end_map": gt_end,
               "goal_error_m": dist(gt_end, target[:2]) if gt_end else None,
               "yaw_error_rad": abs(wrap(gt_yaw_end - target[2])) if gt_yaw_end is not None else None,
               "straight_line_m": straight,
               "first_monotonic": start_gt, "last_monotonic": end_gt},
        "command_chain": chain,
        "checks": checks,
        "ok": all(checks.values()),
        "state_phase": state.get("phase"),
    }


def execute_leg(op, run, log, offset, leg):
    from_name, to_name, x, y, yaw = leg
    target = (x, y, yaw)
    plan = plan_leg(op, run, target, log)
    sent = confirm_leg(op, run, plan, log)
    state = wait_terminal(run)
    ended = monotonic()
    record = analyse_leg(run, plan, load_events(run), state, sent, ended, offset, target,
                         from_name, to_name)
    return record


def execute_stop_probe(op, run, log, offset):
    from_name, to_name, x, y, yaw = STOP_LEG
    target = (x, y, yaw)
    plan = plan_leg(op, run, target, log)
    sent = confirm_leg(op, run, plan, log)
    started = monotonic()
    moved = False
    pre = {}
    while monotonic() - started < 40:
        pre = read_state(run)
        trajectory = pre.get("trajectory") or []
        traj_length = sum(dist(a, b) for a, b in zip(trajectory, trajectory[1:]))
        rows = gt_rows(run)
        points = [gt_map(row, offset) for row in rows if row.get("monotonic", 0) >= sent]
        gt_disp = dist(points[0], points[-1]) if len(points) >= 2 else 0.0
        if traj_length >= 0.35 or gt_disp >= 0.30:
            moved = True
            break
        if pre.get("phase") in {"arrived", "review_required", "stopped", "stop_failed"}:
            break
        sleep(0.1)
    request_at = monotonic()
    answer = op.call({"op": "stop", "run_id": run.name}, timeout=10)
    log.write(json.dumps({"event": "stop_requested", "monotonic": request_at, "moved": moved,
                          "answer": answer, "phase_before": pre.get("phase"),
                          "active_uuid": pre.get("active_uuid"),
                          "velocity_before": pre.get("velocity")}) + "\n")
    receipt_path = Path(run) / "control" / "cancel_result.json"
    receipt = None
    end = monotonic() + 50
    while monotonic() < end:
        receipt = read_json(receipt_path)
        if receipt and receipt.get("ok") is not None:
            break
        sleep(0.2)
    sleep(0.5)
    final_state = read_state(run)
    sleep(2.8)
    rows = gt_rows(run)
    recent = [gt_map(row, offset) for row in rows if row.get("monotonic", 0) >= monotonic() - 4.0]
    gt_after_stop = dist(recent[0], recent[-1]) if len(recent) >= 2 else None
    samples = [row for row in watch_rows(run) if row.get("event") == "sample"
               and row.get("monotonic", 0) >= request_at]
    last = samples[-1] if samples else {}
    last_cmd = (last.get("cmd") or {}).get("/cmd_vel")
    last_odom = last.get("odom") or {}
    active = []
    if receipt:
        for item in receipt.get("active_before") or []:
            if isinstance(item, list):
                active.extend(item)
            else:
                active.append(item)
    active_uuid = pre.get("active_uuid")
    checks = {
        "stop_receipt_ok": bool(receipt and receipt.get("ok") is True),
        "stop_settled": bool(receipt and receipt.get("phase") == "STOPPED_SETTLED"),
        "canceled_active_goal": bool(active_uuid and active_uuid in [str(item) for item in active]),
        "no_remaining_active": not (receipt or {}).get("remaining_active"),
        "velocity_zero_after": last_cmd is not None and abs(last_cmd.get("linear", 1)) <= 1e-6
        and abs(last_cmd.get("angular", 1)) <= 1e-6
        and last_odom.get("v", 1) <= 1e-3 and last_odom.get("w", 1) <= 1e-3,
        "control_released": final_state.get("owner") is None and final_state.get("restful") is True,
        "gt_stationary_after": gt_after_stop is not None and gt_after_stop <= 0.02,
        "moved_before_stop": moved,
    }
    return {
        "kind": "stop_cancel_while_moving",
        "leg": {"from": from_name, "to": to_name, "target_map": {"x": x, "y": y, "yaw": yaw}},
        "plan": {"plan_id": plan["plan_id"], "path_length_m": plan["length_m"]},
        "request": {"monotonic": request_at, "answer": answer, "moved_before_stop": moved,
                    "phase_before": pre.get("phase"), "active_uuid": pre.get("active_uuid"),
                    "velocity_before": pre.get("velocity")},
        "receipt": receipt,
        "final_state": {"phase": final_state.get("phase"), "owner": final_state.get("owner"),
                        "restful": final_state.get("restful"),
                        "velocity": final_state.get("velocity")},
        "last_chain_sample": last,
        "gt_after_stop_m": gt_after_stop,
        "checks": checks,
        "ok": all(checks.values()),
    }


def main(dest_dir):
    dest = Path(dest_dir).resolve()
    run = Path((dest / "live.path").read_text(encoding="utf-8").strip())
    out = dest / "driver"
    out.mkdir(parents=True, exist_ok=True)
    summary = {"schema": "w26715.s2.c2.driver.1", "run_id": run.name,
               "started_monotonic": monotonic(), "legs": [], "stop_probe": None,
               "preflight": None, "error": None, "ok": False}
    log = (out / "driver-events.jsonl").open("w", encoding="utf-8", buffering=1)
    try:
        pre = read_json(run / "c2-preflight.json")
        summary["preflight"] = {"ok": bool(pre and pre.get("ok")),
                                "failed": (pre or {}).get("failed"),
                                "checks": (pre or {}).get("checks")}
        if not summary["preflight"]["ok"]:
            raise RuntimeError("preflight did not pass; refusing to move")
        state = wait_rest(run, timeout=40)
        rows = gt_rows(run)
        while len(rows) < 5 or not state.get("pose"):
            sleep(0.3)
            rows = gt_rows(run)
            state = read_state(run)
        recent = rows[-5:]
        gt_med = (sum(row["xyz"]["x"] for row in recent) / 5, sum(row["xyz"]["y"] for row in recent) / 5)
        pose = state["pose"]
        offset = (gt_med[0] - pose["x"], gt_med[1] - pose["y"])
        map_json = read_json(run / "map.json", {}) or {}
        datum = (map_json.get("catalog") or {}).get("datum") or (map_json.get("datum") or [None, None, None])
        expected = (-datum[0], -datum[1]) if datum and datum[0] is not None else None
        summary["frame"] = {"gt_to_map_offset": offset, "expected_from_datum": expected,
                            "offset_ok": expected is not None and dist(offset, expected) <= 0.10,
                            "initial_map_pose": pose,
                            "map_version": state.get("map_version")}
        log.write(json.dumps({"event": "frame_bound", **summary["frame"]}) + "\n")
        op = Operator(run)
        for index, leg in enumerate(LEGS):
            record = execute_leg(op, run, log, offset, leg)
            record["index"] = index
            summary["legs"].append(record)
            log.write(json.dumps({"event": "leg_result", "index": index, "from": leg[0], "to": leg[1],
                                  "ok": record["ok"], "checks": record["checks"],
                                  "gt": record["gt"], "settle": record["settle_official"]},
                                 ensure_ascii=False) + "\n")
            write_json(out / "summary.json", summary)
            if not record["ok"]:
                raise RuntimeError(f"leg {index} {leg[0]}->{leg[1]} failed: "
                                   f"{[k for k, v in record['checks'].items() if not v]}")
        summary["stop_probe"] = execute_stop_probe(Operator(run), run, log, offset)
        write_json(out / "summary.json", summary)
        if not summary["stop_probe"]["ok"]:
            raise RuntimeError(f"STOP-cancel probe failed: "
                               f"{[k for k, v in summary['stop_probe']['checks'].items() if not v]}")
        summary["ok"] = True
    except Exception as error:  # noqa: BLE001 - failure is recorded, not hidden
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["traceback"] = traceback.format_exc()
        log.write(json.dumps({"event": "driver_error", "error": summary["error"]}) + "\n")
        try:
            Operator(run).call({"op": "stop", "run_id": run.name}, timeout=8)
        except Exception:  # noqa: BLE001
            pass
    finally:
        summary["finished_monotonic"] = monotonic()
        write_json(out / "summary.json", summary)
        (run / "control").mkdir(parents=True, exist_ok=True)
        (run / "control/finalize").write_text(str(monotonic()) + "\n", encoding="utf-8")
        log.close()
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
