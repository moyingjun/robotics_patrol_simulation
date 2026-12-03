"""Stop the owned test instance while Gazebo can still supply physical evidence."""
import argparse
import json
from math import isfinite
from pathlib import Path
from threading import Thread
from time import monotonic

import runtime12
from mission import stop_formal


def watch(run, limit):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    if not isfinite(limit) or limit <= 0:
        raise ValueError("Simulation budget must be positive and finite")
    rclpy.init()
    node = rclpy.create_node("w211r3_stop_budget")
    stamp, logged_at, worker = None, None, None
    errors = []
    log = run / "logs/stop-budget.jsonl"
    latch = run / "control/stop_state.json"

    def record(event, **fields):
        with log.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"event":event,"sim_s":stamp,"monotonic":monotonic(),
                                     "limit_sim_s":limit,**fields})+"\n")

    def clock(msg):
        nonlocal stamp
        stamp = msg.clock.sec + msg.clock.nanosec / 1e9

    def stop():
        try:
            stop_formal(run)
        except (OSError, ValueError) as error:
            errors.append(str(error))

    node.create_subscription(Clock,"/clock",clock,qos_profile_sensor_data)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.15)
            if worker:
                if not worker.is_alive():
                    record("stop_proof_finished",errors=errors)
                    return int(bool(errors))
                continue
            if latch.is_file():
                record("operator_latch_observed")
                return 0
            if stamp is None:
                continue
            if logged_at is None or stamp - logged_at >= 5:
                record("clock_sample")
                logged_at = stamp
            if stamp >= limit:
                record("simulation_budget_reached")
                worker = Thread(target=stop)
                worker.start()
    finally:
        if worker:
            worker.join()
        node.destroy_node()
        rclpy.try_shutdown()
    return 1


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    cli.add_argument("--simulation-limit",type=float)
    args=cli.parse_args()
    if args.simulation_limit is None:
        stop_formal(args.run)
    else:
        raise SystemExit(watch(args.run,args.simulation_limit))
