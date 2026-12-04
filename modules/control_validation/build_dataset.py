"""Produce the thesis trial table from original mission, simulator and Action records."""
from collections import Counter, defaultdict
import csv
from datetime import datetime
from functools import cache
import gzip
import json
from math import dist, floor, pi, remainder
from pathlib import Path
from statistics import mean

from audit_stop import rows

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / "w2_67_11R2"
FIELDS = ("experiment_id","run_id","random_seed","map_id","scenario_id","planner_type","target_bins",
          "viewpoint_candidates","selected_viewpoints","planned_distance","actual_distance","observation_success",
          "inventory_results","recovery_count","stop_result","return_home_error","duration","final_status")
HOME_M, HOME_YAW, SAMPLE_S = .10, .15, .25
PAIR_M, PAIR_YAW = .05, .10


def load(file, default=None):
    return json.loads(file.read_text(encoding="utf-8")) if file.is_file() else default


def relative(file):
    return file.relative_to(HERE).as_posix() if file.is_relative_to(HERE) else "../"+file.relative_to(HERE.parent).as_posix()


@cache
def truth():
    scene=load(HERE.parent/"inventory_mapping/config/scene_entities_scn_a.json")
    return {**{r["slot_id"]:("EMPTY",None) for r in scene["placards"]},
            **{r["slot_id"]:("OCCUPIED",r["object_id"]) for r in scene["bins"]}}


@cache
def ground(root, rid):
    return rows(root/"runtime-data"/rid/"gt/robot.jsonl")


def xy(sample):
    return sample["x"],sample["y"]


def delta(a,b):
    if a is None or b is None:
        return None
    return {"position_m":dist(xy(a),xy(b)),"yaw_rad":abs(remainder(a["yaw"]-b["yaw"],2*pi))}


def trajectory(samples, started, ended):
    if not samples or started is None or ended is None or ended<started:
        return None,None,None
    first=min(samples,key=lambda p:abs(p["t_sim"]-started))
    last=min(samples,key=lambda p:abs(p["t_sim"]-ended))
    if max(abs(first["t_sim"]-started),abs(last["t_sim"]-ended))>SAMPLE_S:
        return None,None,None
    path=[p for p in samples if first["t_sim"]<=p["t_sim"]<=last["t_sim"]]
    return (sum(dist(xy(a),xy(b)) for a,b in zip(path,path[1:])) if len(path)>=2 else None),first,last


def mission(root, mid, scenario_id, latency=None):
    folder=root/"missions"/mid
    item=load(folder/"mission.json",{})
    end=load(folder/"outcome.json",{})
    lifecycle=load(folder/"worker-termination.json",{})
    summary=end.get("w260") or {}
    rid=item["run_id"]
    events=rows(folder/"results/viewpoint-events.jsonl")
    length,start,finish=trajectory(ground(root,rid),summary.get("started_sim"),summary.get("ended_sim"))
    home=delta(start,finish)
    completed=set(end.get("completed_targets",[]))
    targets=item["selected_targets"]
    return_flag=(summary.get("manager") or {}).get("safe_home")
    if return_flag is None:
        home_leg=summary.get("home_leg") or {}
        if (home_leg.get("nav") or {}).get("status")==4:
            return_flag=home_leg.get("ok")
    inventory=end.get("target_slot_results",[])
    counts=Counter(slot for e in events if e["event"]=="visual_evaluation" for slot in e["newly_verified"])
    stop=(end.get("stop") or {}).get("phase")
    stack_stop=load(root/"runs"/rid/"control/cancel_result.json",{}).get("phase")
    frames=end.get("vision_frames")
    adjusted=[e for e in events if e["event"] in {"replacement_selected","viewpoint_changed"}]
    adaptive=rows(folder/"adaptive.jsonl")
    invalidations=[e for e in adaptive if e["event"]=="active_viewpoint_invalidated"]
    replacement=[e for e in events if e["event"]=="nav_dispatch" and e.get("reason")=="target_invalidation_recovery"]
    replacement_times=[]
    for e in replacement:
        before=next((x for x in reversed(invalidations) if x.get("uuid")==e.get("old_uuid") and x["monotonic"]<=e["monotonic"]),None)
        accepted=next((x for x in events if x["event"]=="action_accepted" and x.get("dispatch")==e.get("dispatch")),None)
        if before and accepted:
            replacement_times.append(accepted["monotonic"]-before["monotonic"])
    return {"experiment_id":mid,"run_id":rid,"random_seed":item.get("random_seed"),"map_id":item["map_version"],
            "scenario_id":scenario_id,"planner_type":item["navigation_authority"]["strategy"],"target_bins":targets,
            "viewpoint_candidates":item["planning_reason"]["candidates"],
            "selected_viewpoints":[{"id":v["name"],"xy":v["map"],"yaw":v["yaw"]} for v in item["target_observation_poses"]],
            "planned_distance":item["route_cost"],"actual_distance":length,
            "planned_legs":[{k:e[k] for k in ("from","to","length_m")} for e in item["route"]["legs"]],
            "observation_success":completed>=set(targets) if end else None,"inventory_results":inventory,
            "recovery_count":len(adjusted),"recovery_duration_s":replacement_times,
            "stop_result":stop,"return_home_error":home,"duration":summary.get("duration_sim_s"),"duration_clock":"simulation",
            "final_status":end.get("status",item.get("status")),"version":"R2" if root==OLD else "R3",
            "planning_seconds":latency,"vision_frames":frames,"ground_start":start,"ground_end":finish,
            "manager_home":return_flag,"home_gt_pass":(home["position_m"]<=HOME_M and home["yaw_rad"]<=HOME_YAW) if return_flag and home else None,
            "duplicated_verified_slots":sorted(k for k,v in counts.items() if v>1),"worker_exit":lifecycle.get("exit_code"),
            "stack_stop_result":stack_stop,"inventory_correct":sum(truth().get(r["slot_id"])==(r["state"],r.get("object_id")) for r in inventory),
            "collision_count":None,"source":relative(folder),"pose_source":relative(root/"runtime-data"/rid/"gt/robot.jsonl") if start else None}


def region_change(before, after):
    resolution=after["resolution"]
    if before["resolution"]!=resolution or before["origin"][2]!=0 or after["origin"][2]!=0:
        return None
    dx,dy=((b-a)/resolution for a,b in zip(before["origin"][:2],after["origin"][:2]))
    old_width,old_height=before["width"],before["height"]
    edge_width=after["width"]
    overlap=0.0
    for index,value in enumerate(after["data"]):
        if value<0:
            continue
        y,x=divmod(index,edge_width)
        x,y=x+dx,y+dy
        for row in range(max(0,floor(y)),min(old_height,floor(y)+2)):
            for col in range(max(0,floor(x)),min(old_width,floor(x)+2)):
                if before["data"][row*old_width+col]>=0:
                    overlap+=(1-abs(x-col))*(1-abs(y-row))
    old_known=sum(value>=0 for value in before["data"])
    new_known=sum(value>=0 for value in after["data"])
    return {"new_known_area_m2":max(0,new_known-overlap)*resolution**2,
            "lost_known_area_m2":max(0,old_known-overlap)*resolution**2,
            "method":"cell_rectangle_overlap_in_map_frame"}


def frontier(root,folder):
    events=rows(folder/"exploration-events.jsonl")
    first=next((e for e in events if e["event"]=="frontier_candidates"),None)
    end=next((e for e in events if e["event"]=="exploration_complete"),None)
    report=load(folder/"stop_verification.json",{})
    release=load(folder/"release.json",{})
    started=load(folder/"run_meta.json",{}).get("started_utc")
    stopped=release.get("ended_at")
    stack_wall=(datetime.fromisoformat(stopped)-datetime.fromisoformat(started)).total_seconds() if started and stopped else None
    admission=load(folder/"gate_map.json",{})
    blocked=(folder/"BLOCKED.json").is_file() and not first
    end_frontier=next((e for e in events if e["event"] in {"exploration_termination","home_path"}),end)
    navigation=[e for e in events if e["event"]=="navigation" and (not end_frontier or e["monotonic"]<end_frontier["monotonic"])]
    key=lambda e:(round(e["goal"]["x"],4),round(e["goal"]["y"],4))
    final=end["map"]["known"] if end else None
    initial=first["map"]["known"] if first else None
    total_candidates=sum(len(e["paths"])+len(e["rejected"]) for e in events if e["event"]=="frontier_candidates")
    path_rejects=sum(len(e["rejected"]) for e in events if e["event"]=="frontier_candidates")
    samples=rows(folder/"gt/robot.jsonl")
    actual=sum(dist(xy(a),xy(b)) for a,b in zip(samples,samples[1:])) if len(samples)>=2 else None
    home=delta(samples[0],samples[-1]) if len(samples)>=2 and end and end.get("home_return") else None
    home_pass=(home["position_m"]<=HOME_M and home["yaw_rad"]<=HOME_YAW) if home else None
    period=end["monotonic"]-first["monotonic"] if first and end else None
    shape=None
    if first and end:
        with gzip.open(folder/"map-before-0.json.gz","rt",encoding="utf-8") as archive:
            before=json.load(archive)["occupancy_grid"]
        with gzip.open(folder/"map-after-home.json.gz","rt",encoding="utf-8") as archive:
            after=json.load(archive)["occupancy_grid"]
        shape=region_change(before,after)
    points=[s[1:3] for e in navigation for s in (e.get("trajectory") or [])]
    return {**dict.fromkeys(FIELDS),"experiment_id":folder.name,"run_id":folder.name,
            "version":"R2" if root==OLD else "R3","map_id":end["map"]["map_id"] if end else None,
            "scenario_id":"frontier_scna","planner_type":"frontier","viewpoint_candidates":total_candidates,
            "selected_viewpoints":[e["goal"] for e in navigation],"initial_known":initial,"final_known":final,
            "actual_distance":actual,"return_home_error":home,
            "home_gt_pass":home_pass,
            "growth_known":final-initial if final is not None and initial is not None else None,
            "duration":period,"duration_clock":"monotonic","science_duration_wall_s":period,"stack_utc_elapsed_s":stack_wall,
            "added_region_cells":shape,"map_coverage_fraction":final/(final+end["map"]["unknown"]) if end else None,
            "known_area_delta_m2":(final-initial)*end["map"]["resolution"]**2 if initial is not None and final is not None else None,
            "exploration_before_home_s":end_frontier["monotonic"]-first["monotonic"] if first and end_frontier else None,
            "max_tf_excursion_from_first_sample_m":max((dist(p,points[0]) for p in points),default=None),
            "map_update_waits":[e for e in events if e["event"]=="map_publication_wait"],
            "frontier_arrivals":end.get("frontier_arrivals") if end else None,
            "path_preflight_rejects":path_rejects,"navigation_failures":sum(e["status"]!=4 for e in navigation),
            "repeated_dispatches":len(navigation)-len({key(e) for e in navigation}),
            "repeated_arrivals":sum(e["status"]==4 for e in navigation)-len({key(e) for e in navigation if e["status"]==4}),
            "manager_home":end.get("home_return") if end else None,"stop_result":"STOPPED_SETTLED" if report.get("ok") else None,
            "released":(release.get("teardown") or {}).get("ok"),"startup_failed_gates":admission.get("failed") if blocked else None,
            "final_status":"COMPLETED" if end and end.get("home_return") else "BLOCKED" if blocked else "INCOMPLETE",
            "evaluation_status":"BLOCKED" if blocked else "PASS" if home_pass is True and report.get("ok") else "PARTIAL" if home_pass is False else "NOT VERIFIED",
            "source":relative(folder)}


def stop_case(name):
    journal=rows(HERE/"raw"/f"live-{name}.jsonl")
    if not journal:
        return {"case":name,"status":"NOT VERIFIED"}
    confirmed=next((e for e in reversed(journal) if e["event"]=="confirm" and e["http_status"]==202),{})
    mid=confirmed.get("mission_id")
    item=load(HERE/"missions"/str(mid)/"mission.json",{})
    run=HERE/"runs"/str(item.get("run_id"))
    receipt=load(run/"control/cancel_result.json",{})
    if not receipt:
        return {"case":name,"status":"NOT VERIFIED","mission_id":mid}
    physical=rows(run/"logs/stop_trace.jsonl")
    budget=rows(run/"logs/stop-budget.jsonl")
    old=next((e.get("goal_uuid") for e in journal if e["event"]=="invalidation_fixture"),None)
    request=next((e for e in journal if e["event"]=="operator_stop" and e.get("mission_id")==mid),{})
    armed=receipt.get("active_before",[])
    matches={goal for ack in receipt.get("cancels",[]) if ack.get("return_code")==0 for goal in ack.get("goals_canceling",[])}
    live_archived=(HERE/"raw"/run.name/"archive-complete").is_file()
    teardown_text=HERE/"runtime-data"/run.name/"logs/run.log"
    reclaimed=live_archived and teardown_text.is_file() and "post_teardown_token_pids=0" in teardown_text.read_text(encoding="utf-8")
    reached=next((e for e in budget if e["event"]=="simulation_budget_reached"),{})
    after=next((e for e in budget if e["event"]=="stop_proof_finished"),{})
    passed=(receipt.get("ok") and receipt.get("phase")=="STOPPED_SETTLED" and armed and set(armed)<=matches
            and all(receipt["action_results"].get(g)==5 for g in armed)
            and receipt.get("joint_window_s",0)>=2.0 and reclaimed)
    if name=="near_limit":
        passed=passed and reached and after.get("sim_s",0)>reached.get("sim_s",0)
    if name=="recovery":
        passed=passed and old and request.get("goal_uuid") in armed and old not in armed
    if name=="long":
        passed=passed and request.get("sim_clock_recent",0)>=600
    return {"case":name,"status":"PASS" if passed else "FAIL","mission_id":mid,"run_id":run.name,
            "source":relative(run),"active_uuids":armed,"cancel_verified_uuids":sorted(matches),"old_recovery_uuid":old,
            "action_results":receipt.get("action_results"),"stop_result":receipt.get("phase"),
            "joint_window_s":receipt.get("joint_window_s"),"snapshot_before_stop":request.get("sim_clock_recent"),
            "budget_event":reached,"budget_result":after,"scoped_teardown":reclaimed,
            "sample_events":dict(Counter(e["event"] for e in physical))}


def averages(trials,field):
    values=[row[field] for row in trials if row.get(field) is not None]
    return {"n":len(values),"mean":mean(values) if values else None}


def fixture_proximity(row,fixtures):
    if not row.get("ground_start") or not row.get("ground_end"):
        return None
    calibrated=load(HERE.parent/"inventory_mapping/routes/w257_patrol_slam.json")["home"]
    offset=tuple(a-b for a,b in zip(calibrated["map"],calibrated["world"]))
    actual=[(p["x"]+offset[0],p["y"]+offset[1]) for p in ground(HERE,row["run_id"])
            if row["ground_start"]["t_sim"]<=p["t_sim"]<=row["ground_end"]["t_sim"]]
    signed=load(HERE/"missions"/row["experiment_id"]/"mission.json")["route"]["legs"]
    planned=[p for e in signed for p in e["points"]]
    return [{"fixture_map":f,"nearest_actual_center_m":min((dist(p,f) for p in actual),default=None),
             "nearest_planned_center_m":min((dist(p,f) for p in planned),default=None)} for f in fixtures]


def comparison_r3(data):
    summary={}
    for label,scenarios in (("B",{"B_occupied"}),("C",{"C_fixed","C_dynamic"})):
        cases={r["planner_type"]:r for r in data.values() if r["version"]=="R3" and r["scenario_id"] in scenarios}
        arms={k:{field:r.get(field) for field in ("experiment_id","final_status","map_id","actual_distance","planned_distance",
               "planned_legs","planning_seconds","observation_success","home_gt_pass","recovery_count","recovery_duration_s",
               "return_home_error","fixture_center_distances")} for k,r in cases.items()}
        same_start=delta(cases["fixed"].get("ground_start"),cases["dynamic"].get("ground_start")) if len(cases)==2 else None
        summary[label]={"arms":arms,"same_measured_start":same_start,
                        "matched":bool(same_start and same_start["position_m"]<=PAIR_M and same_start["yaw_rad"]<=PAIR_YAW),
                        "same_map_and_targets":len(cases)==2 and cases["fixed"]["map_id"]==cases["dynamic"]["map_id"]
                        and cases["fixed"]["target_bins"]==cases["dynamic"]["target_bins"]}
    return summary


def mode_runs(data):
    for path in sorted((HERE/"runs").glob("*/logs/r3-mode-handoff.jsonl")):
        events=rows(path)
        rid=path.parents[1].name
        capture=next((e for e in events if e["event"]=="checkpoint_captured"),None)
        teleop=next((e for e in events if e["event"]=="teleop_stop_result"),None)
        auto=next((e for e in events if e["event"]=="auto_stop_result"),None)
        proof=load(path.parents[1]/"control/cancel_result.json",{})
        if capture or auto or teleop:
            uid=rid+"-mode"
            status=proof.get("phase")
            data[uid]={**dict.fromkeys(FIELDS),"experiment_id":uid,"run_id":rid,"version":"R3",
                       "scenario_id":"teleop_stop" if teleop else "checkpoint_auto","planner_type":"teleop" if teleop else "fixed",
                       "stop_result":status,"final_status":"STOPPED" if status=="STOPPED_SETTLED" else "INCOMPLETE",
                       "source":relative(path),"mode_events":[e["event"] for e in events]}
    for e in rows(HERE/"raw/live-modes.jsonl"):
        if e["event"]!="resumed_auto":
            continue
        rid=e["run_id"]
        uid=rid+"-resume-auto"
        journal=rows(HERE/"runtime-data"/rid/"manager/manager_events.jsonl")
        start=next((r["t_sim"] for r in journal if r["event"]=="MISSION_START"),None)
        end=next((r["t_sim"] for r in journal if r["event"]=="MISSION_END"),None)
        length,first,last=trajectory(ground(HERE,rid),start,end)
        home=delta(first,last)
        data[uid]={**dict.fromkeys(FIELDS),"experiment_id":uid,"run_id":rid,"version":"R3","scenario_id":"resume_auto",
                   "planner_type":"fixed","final_status":e["finish"]["state"],"manager_home":e["finish"]["manager"].get("safe_home"),
                   "actual_distance":length,"return_home_error":home,"duration":end-start if end is not None and start is not None else None,
                   "duration_clock":"simulation","source":"raw/live-modes.jsonl","checkpoint_run":e["previous_run"]}


def main():
    legacy=rows(OLD/"raw/live-benchmark.jsonl")
    starts={e["mission_id"]:e for e in legacy if e["event"]=="arm"}
    stops={e["mission_id"]:e for e in legacy if e["event"]=="arm_completed"}
    latency={e["mission_id"]:e["elapsed_s"] for e in legacy if e["event"]=="plan" and e.get("http_status")==200}
    data={}
    seen=Counter()
    paired=defaultdict(dict)
    for mid,e in sorted(starts.items(),key=lambda pair:pair[1]["monotonic"]):
        row=mission(OLD,mid,"A_clear",latency.get(mid))
        k=(e["strategy"],e["seed"])
        seen[k]+=1
        row.update(pair=e["pair"],replication=e.get("replication",1),seed_attempt=seen[k],
                   released=(stops.get(mid) or {}).get("released"))
        data[mid]=row
        paired[row["pair"],row["replication"]][row["planner_type"]]=row
    cutoffs={(e["pair"],e["replication"]) for e in legacy if e["event"]=="benchmark_cutoff"}
    selected_pairs=set()
    for key,pair in sorted(paired.items()):
        if key in cutoffs or key[0] in selected_pairs or set(pair)!={"fixed","dynamic"}:
            continue
        fixed,dynamic=pair["fixed"],pair["dynamic"]
        if any(x["experiment_id"] not in stops or x["worker_exit"] is None for x in (fixed,dynamic)):
            continue
        selected_pairs.add(key[0])
        assert fixed["target_bins"]==dynamic["target_bins"] and fixed["map_id"]==dynamic["map_id"]
        origin=delta(fixed["ground_start"],dynamic["ground_start"])
        for arm in (fixed,dynamic):
            arm["report_pair"]=True
            arm["paired_start_error"]=origin
            arm["paired_start_pass"]=bool(origin and origin["position_m"]<=PAIR_M and origin["yaw_rad"]<=PAIR_YAW)
    historic_labels={}
    for path in (OLD/"raw").glob("live-*.jsonl"):
        for e in rows(path):
            if e.get("event")=="terminal" and e.get("mission_id"):
                historic_labels[e["mission_id"]]=path.stem.removeprefix("live-")
    for path in sorted((OLD/"missions").glob("*/outcome.json")):
        mid=path.parent.name
        if mid not in data:
            data[mid]=mission(OLD,mid,"R2_"+historic_labels.get(mid,"other_formal"))
    for root in (OLD,HERE):
        for f in sorted((root/"exploration").glob("w266o_*")):
            if f.is_dir():
                data[f.name]=frontier(root,f)
    for file in sorted((HERE/"raw").glob("live-*.jsonl")):
        log=rows(file)
        plan_s={e.get("mission_id"):e.get("elapsed_s") for e in log if e["event"]=="plan" and e.get("http_status")==200}
        maps={e["run_id"]:e["map_id"] for e in log if e["event"]=="paired_trial"}
        for e in log:
            mid=e.get("mission_id")
            if e["event"]=="terminal" and mid and (HERE/"missions"/mid/"outcome.json").is_file():
                data[mid]=mission(HERE,mid,file.stem.removeprefix("live-"),plan_s.get(mid))
        for e in log:
            if e["event"]=="comparison_rejected":
                data[e["experiment_id"]]={**dict.fromkeys(FIELDS),**e["trial"],"experiment_id":e["experiment_id"],
                                          "map_id":maps.get(e["trial"]["run_id"]),
                                          "source":relative(file),"version":"R3","final_status":"PREVIEW_REJECTED"}
        for e in log:
            mid=e.get("mission_id")
            if e["event"]=="paired_trial" and mid in data:
                data[mid]["obstacles"]=e["obstacles"]
                data[mid]["fixture_center_distances"]=fixture_proximity(data[mid],e["obstacles"])
    mode_runs(data)
    dynamic=[row for row in data.values() if row["experiment_id"] in starts and row["planner_type"]=="dynamic"]
    assert len(dynamic)==12 and len({row["random_seed"] for row in dynamic})==10
    ok=lambda row: (row["final_status"]=="COMPLETED" and row["observation_success"] and row["manager_home"]
                    and row["released"] and row["worker_exit"]==0 and not row["duplicated_verified_slots"])
    passed=[row for row in dynamic if ok(row)]
    strict=[row for row in passed if row["home_gt_pass"]]
    first_pass=[row for row in dynamic if row["seed_attempt"]==1]
    retry=[row for row in dynamic if row["seed_attempt"]>1]
    random={"attempts":len(dynamic),"seeds":len(first_pass),"completed":len(passed),"actual_home_completed":len(strict),
            "first_attempts":len(first_pass),"first_completed":sum(ok(x) for x in first_pass),
            "retries":len(retry),"retry_completed":sum(ok(x) for x in retry),
            "interrupted_motion":sum(x["worker_exit"] is not None and not ok(x) for x in dynamic),
            "statistics_completed":{field:averages(passed,field) for field in ("duration","actual_distance","recovery_count","vision_frames")},
            "rows":[x["experiment_id"] for x in dynamic]}
    clear=[row for row in data.values() if row.get("report_pair")]
    comparison={}
    for label,group in (("all_complete_pairs",clear),("matched_actual_start",[r for r in clear if r["paired_start_pass"]])):
        comparison[label]={planner:{"n":len(items),"home_gt":sum(bool(x["home_gt_pass"]) for x in items),
                            "correct_inventory":sum(x["inventory_correct"] for x in items),
                            **{field:averages(items,field) for field in ("planned_distance","actual_distance","duration","planning_seconds")}}
                           for planner in ("fixed","dynamic") if (items:=[r for r in group if r["planner_type"]==planner])}
    fields=(*FIELDS,*sorted({key for obj in data.values() for key in obj}-set(FIELDS)))
    structured={"schema":"w2.67-11r3.thesis.v1","measurement":{"same_start_m":PAIR_M,"same_start_yaw_rad":PAIR_YAW,
               "return_to_actual_start_m":HOME_M,"return_to_actual_start_yaw_rad":HOME_YAW,"max_sample_offset_sim_s":SAMPLE_S},
                "random_stability_r2":random,"clear_comparison_r2":comparison,"obstacle_comparison_r3":comparison_r3(data),
                "stop_regressions":[stop_case(k) for k in ("normal","recovery","long","near_limit")],
                "experiments":list(data.values())}
    (HERE/"EXPERIMENT_METRICS.json").write_text(json.dumps(structured,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    with (HERE/"experiment_data.csv").open("w",encoding="utf-8-sig",newline="") as stream:
        writer=csv.DictWriter(stream,fields)
        writer.writeheader()
        for row in data.values():
            writer.writerow({k:json.dumps(v,ensure_ascii=False,separators=(",",":")) if isinstance(v,(list,dict)) else v for k,v in row.items()})
    with (HERE/"experiment_data.csv").open(encoding="utf-8-sig",newline="") as stream:
        roundtrip=list(csv.DictReader(stream))
    assert len(roundtrip)==len(data) and {row["experiment_id"] for row in roundtrip}==data.keys()
    print(json.dumps({"rows":len(data),"random":random,"stop":structured["stop_regressions"]},ensure_ascii=False))


if __name__=="__main__":
    main()
