"""Correlate Chrome transport, Motion Arbiter, the final velocity and Gazebo truth."""
from collections import Counter
import gzip
import json
from math import atan2, dist, remainder, tau
from pathlib import Path
import sys


def rows(file):
    source = file.open(encoding="utf-8") if file.exists() else gzip.open(str(file)+".gz","rt",encoding="utf-8")
    with source:
        return [json.loads(line) for line in source if line.strip()]


def check(condition, text):
    if not condition:
        raise ValueError(text)


def timing(rows_, left, right):
    return [x for x in rows_ if left<=x["monotonic"]<=right]


def max_gap(times):
    return max((b-a for a,b in zip(times,times[1:])),default=0)


def xy(row):
    return tuple(row["xyz"].get(k,0.0) for k in "xy")


def yaw(row):
    x,y,z,w=(row["q"].get(k,0.0) for k in "xyzw")
    return atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def analyze(root):
    wire=rows(root/"browser-transport.jsonl")
    telemetry=rows(root/"telemetry.jsonl")
    gt=rows(root/"gt.jsonl")
    arbiter=rows(root/"logs/snapshot-readings.jsonl")
    velocity=[x for x in telemetry if x["event"]=="velocity" and x["topic"]=="/cmd_vel"]
    odom=[x for x in telemetry if x["event"]=="odom"]
    births={x["data"]["caseId"]:x for x in wire if x.get("data",{}).get("name")=="trial_begin"}
    faults=[x for x in wire if x.get("data",{}).get("name")=="keyup_dropped"]
    trials=[]
    for fault in faults:
        label=fault["data"]["caseId"]
        t=fault["monotonic"]
        start=births[label]["monotonic"]
        target=fault["data"]["v"]
        check(fault["data"]["isTrusted"] and fault["data"]["heldBeforeDrop"],label+" fault was untrusted")
        edges=[x for x in timing(wire,start,t) if x["kind"]=="kb_edge"
               and x["result"]["ok"] and "KeyW" in x["data"]["keys"]]
        check(len(edges)==1,label+" missing real keydown edge")
        down=edges[0]["monotonic"]
        expires=[x for x in timing(arbiter,t,t+1) if x["event"]=="keyboard_intent_expired"]
        check(len(expires)==1,label+" no independent expiry")
        expire=expires[0]["monotonic"]
        heartbeat=[x["monotonic"] for x in timing(wire,t-.15,expire+.25) if x["kind"]=="ping"
                   and x["connection"]==fault["connection"]]
        check(len(heartbeat)>=2 and heartbeat[0]<t<expire<heartbeat[-1] and max_gap(heartbeat)<.19,label+" heartbeat gap")
        frames=timing(wire,t,expire)
        check(any(x["kind"]=="kb_tick" and x["result"]["ok"] for x in frames)
              and not any(x["kind"] in ("kb_edge","release","stop","disconnect") for x in frames),
              label+" input neutralized by the test")
        cmds=timing(velocity,down,expire+.9)
        on=[x for x in cmds if abs(x["linear"][0])>1e-6]
        peak=max(x["linear"][0] for x in on)
        check(abs(peak-target)<.012 and on[-1]["monotonic"]>t,label+" requested final speed not reached")
        first_zero=next(x["monotonic"] for x in cmds if x["monotonic"]>on[-1]["monotonic"]
                        and all(abs(v)<=1e-6 for v in x["linear"]+x["angular"]))
        check(first_zero>expire,label+" early final zero")
        next_claim=next((x["monotonic"] for x in wire if x["monotonic"]>t and x["kind"]=="claim"),t+3.2)
        limit=min(t+3.2,next_claim)
        quiet_odom=timing(odom,t,limit)
        last_motion=max(x["monotonic"] for x in quiet_odom if x["linear_mps"]>=.01 or x["angular_rad_s"]>=.02)
        zero_odom=next(x["monotonic"] for x in quiet_odom if x["monotonic"]>last_motion)
        capture=timing(gt,t-.15,limit)
        fault_pose=min(capture,key=lambda x:abs(x["monotonic"]-t))
        origin_pose=min(gt,key=lambda x:abs(x["monotonic"]-down))
        parked=timing(capture,max(first_zero,zero_odom),limit)
        check(len(parked)>20 and max_gap([x["monotonic"] for x in parked])<.75,label+" GT continuity gap")
        final_pose=xy(parked[-1])
        at_rest=next(x["monotonic"] for i,x in enumerate(parked)
                     if parked[-1]["monotonic"]-x["monotonic"]>=2.0
                     and all(dist(xy(y),xy(x))<.01 and abs(remainder(yaw(y)-yaw(x),tau))<.04
                             for y in parked[i:]))
        settled_at=at_rest+2
        joint_odom=timing(odom,at_rest,settled_at)
        joint_cmd=timing(velocity,at_rest,settled_at)
        check(len(joint_odom)>20 and len(joint_cmd)>20
              and max_gap([x["monotonic"] for x in joint_odom])<=.75
              and max_gap([x["monotonic"] for x in joint_cmd])<=.75
              and all(x["linear_mps"]<.01 and x["angular_rad_s"]<.02 for x in joint_odom)
              and all(max(map(abs,x["linear"]+x["angular"]))<=1e-6 for x in joint_cmd),
              label+" insufficient joint physical observation")
        check(dist(xy(origin_pose),final_pose)>.01,label+" robot movement too small")
        trials.append({"trial":label,"target_mps":target,"observed_peak_mps":peak,"keydown_received":down,
                       "fault_received":t,"intent_expired":expire,"last_nonzero_cmd":on[-1]["monotonic"],
                       "first_zero_cmd":first_zero,"odom_zero_streak_started":zero_odom,
                       "gt_quiet_started":at_rest,"joint_confirmation_after":settled_at,
                       "fault_to_last_nonzero_s":on[-1]["monotonic"]-t,"fault_to_zero_s":first_zero-t,
                       "fault_to_odom_zero_s":zero_odom-t,"fault_to_joint_quiet_s":settled_at-t,
                       "fault_to_final_displacement_m":dist(xy(fault_pose),final_pose),
                       "fault_gt_sample_skew_s":abs(fault_pose["monotonic"]-t),
                       "heartbeat_max_gap_s":max_gap(heartbeat),
                       "fault_to_park_track_m":sum(dist(xy(a),xy(b)) for a,b in zip(
                           timing(gt,fault_pose["monotonic"],parked[-1]["monotonic"]),
                           timing(gt,fault_pose["monotonic"],parked[-1]["monotonic"])[1:]))})
    check(Counter(t["target_mps"] for t in trials)=={.1:5,.2:5,.3:5},"15 valid cases required")
    summaries={}
    for target in (.1,.2,.3):
        subset=[t for t in trials if t["target_mps"]==target]
        summaries[str(target)]={key:max(t[key] for t in subset) for key in (
            "fault_to_last_nonzero_s","fault_to_zero_s","fault_to_odom_zero_s","fault_to_joint_quiet_s",
            "fault_to_final_displacement_m","fault_gt_sample_skew_s","fault_to_park_track_m")}
    return {"run_id":root.name,"clock":"WSL monotonic receive timestamp","qualification":"physical evidence; product limits pending",
            "counts":dict(Counter(t["target_mps"] for t in trials)),"maxima":summaries,"trials":trials}


if __name__=="__main__":
    print(json.dumps(analyze(Path(sys.argv[1])),indent=2))
