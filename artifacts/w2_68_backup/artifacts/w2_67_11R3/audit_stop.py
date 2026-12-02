"""Read the frozen records to reconstruct the R2 simulation-budget incident."""
from collections import Counter
import json
from math import dist
from pathlib import Path

HERE=Path(__file__).resolve().parent
OLD=HERE.parent/"w2_67_11R2"
RID="w260_20261127_003255_w211r2_3647"
MID="3c5330e93b79424aaa46cd1e5a00d17b"


def read(p):
    return json.loads(p.read_text(encoding="utf-8"))


def rows(p,tail=None):
    if not p.is_file():
        return []
    with p.open("rb") as src:
        if tail and p.stat().st_size>tail:
            src.seek(-tail,2)
            src.readline()
        return [json.loads(line) for line in src if line.endswith(b"\n")]


def main():
    run=OLD/"runs"/RID
    data=OLD/"runtime-data"/RID
    mission=OLD/"missions"/MID
    latch=read(run/"control/stop_state.json")
    at=latch["request_monotonic"]
    trace=rows(run/"logs/stop_trace.jsonl")
    arbiter=[e for e in rows(run/"logs/snapshot-readings.jsonl",8_000_000)
             if at-40<=e["monotonic"]<=at+25]
    nav=[e for e in arbiter if e["event"]=="nav_arm"]
    output=[e for e in arbiter if e["event"]=="output"]
    last_arm=nav[-1]
    home=read(mission/"results/patrol/summary.json")["home_leg"]
    last=rows(data/"gt/robot.jsonl",2000)[-2:]
    gt_samples=[e for e in trace if e["event"]=="gazebo_gt"]
    relevant={"cmd_vel","odom","gazebo_gt","cancel_response","stop_phase","latch_observed","navigation_stop"}
    result={"run_id":RID,"mission_id":MID,"stop_latch":latch,"arbiter_nav_arm":last_arm,
            "home_action_submission":read(run/"control/submissions"/(last_arm["uuid"]+".json")),
            "home_result":home,"arbiter_output_transitions":output,
            "escalation":[e for e in rows(mission/"adaptive.jsonl") if e["event"]=="escalate_to_formal_stop"],
            "stop_trace_events":dict(Counter(e["event"] for e in trace)),
            "stop_trace":[e for e in trace if e["event"] in relevant],
            "gt_stop_timeouts":sum(e.get("pose") is None for e in gt_samples),
            "last_gazebo_samples":last,
            "last_gt_segment_m":dist((last[0]["x"],last[0]["y"]),(last[1]["x"],last[1]["y"])),
            "last_gt_segment_sim_s":last[1]["t_sim"]-last[0]["t_sim"],
            "arbiter_ticks_post_latch_before_result":sum(e["event"]=="snapshot_tick" and at<=e["monotonic"]<=trace[-1]["monotonic"] for e in arbiter),
            "last_amcl_samples":rows(data/"amcl_path.jsonl",1000)[-2:],
            "diagnostic_limits":{"final_cmd_vel_continuous":"NOT VERIFIED","odom_continuous":"NOT VERIFIED",
                                 "gazebo_stop_window":"FAIL","blocked_thread_causality":"NOT VERIFIED"}}
    (HERE/"raw/stop-failure-timeline.json").write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"request_monotonic":at,"gt_timeouts":result["gt_stop_timeouts"],
                      "terminal_error":trace[-1].get("error"),"home_uuid":last_arm["uuid"],
                      "arbiter_ticks_in_stop":result["arbiter_ticks_post_latch_before_result"]}))


if __name__=="__main__":
    main()
