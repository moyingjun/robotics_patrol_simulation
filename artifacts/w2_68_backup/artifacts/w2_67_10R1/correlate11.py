"""Join the recorded test fixture, live Nav2 path publications and Gazebo GT."""
from collections import Counter
import json
from math import hypot
from pathlib import Path

from pilot11 import HERE, read
from stats11 import summarize


def rows(path):
    if not path.exists(): return []
    result=[]
    with path.open(encoding="utf-8") as f:
        for line in f:
            if not line.endswith("\n"): break
            result.append(json.loads(line))
    return result


def main():
    raw=HERE/"raw"
    pressure=rows(raw/"random5-live.jsonl")
    for n,w in enumerate([r for r in pressure if r["event"]=="pressure_start"]):
        info=summarize(w["run_id"],*w["snapshot_window"])
        done=[p for p in pressure if p["event"]=="pressure_end" and p["run_id"]==w["run_id"]]
        info["load"]=done[-1] if done else None
        dest=raw/("strict-pressure-stats.json" if n else "random5-pressure-stats.json")
        dest.write_text(json.dumps(info,ensure_ascii=False,indent=2))
    live=rows(raw/"dynamic-detour-live.jsonl")
    actual=[r for r in live if r["event"]=="fixture_in_physics"]
    if not actual:
        print("No physical fixture placement recorded")
        return
    added=actual[-1]
    mid=added["mission_id"]
    mission=HERE/"missions"/mid
    plan=read(mission/"mission.json")
    confirmation=read(mission/"confirmed.json")
    outcome=read(mission/"outcome.json")
    rid=plan["run_id"]
    event_log=rows(mission/"results/manager/manager_events.jsonl")
    visits=Counter(e.get("station") for e in event_log if e.get("event")=="STATION_DONE")
    insertion=next(r for r in live if r["event"]=="insert_requested_during_navigation" and r["mission_id"]==mid)
    centre=insertion["fixture_map"]
    size=insertion["size"]
    arrival=[r for r in event_log if r.get("event") in {"OBS_ATTEMPT","STATION_DONE"} and r.get("station")=="obs_A2"]
    windows=outcome.get("observation_windows") or []
    end_sim=next((float(w["t0"]) for w in windows if w["station"]=="obs_A2"),None)
    obs2=next((r for r in live if r["event"]=="progress" and r["mission_id"]==mid and "obs_A2" in r["completed"]),None)
    last=obs2["monotonic"] if obs2 else float("inf")
    raw_path=rows(raw/rid/"path-velocity.jsonl")
    p2=next(p["map"] for p in plan["target_observation_poses"] if p["name"]=="obs_A2")
    swept=[r for r in raw_path if r["event"]=="nav2_path" and added["monotonic"]<=r["monotonic"]<=last
           and r.get("points") and hypot(r["points"][-1][0]-p2[0],r["points"][-1][1]-p2[1])<.32]

    def clearance(x,y):
        return hypot(max(abs(x-centre[0])-size[0]/2,0),max(abs(y-centre[1])-size[1]/2,0))

    through=[r for r in swept if any(abs(p[0]-centre[0])<=.07 for p in r["points"])
             and min(clearance(x,y) for x,y in r["points"])>.06]
    track=rows(HERE/"runtime-data"/rid/"gt/robot.jsonl")
    selected=[q for q in track if end_sim and added["pose"]["t_sim"]<=q["t_sim"]<=end_sim]
    corridor=[q for q in selected if abs((q["x"]+2.6)-centre[0])<=.09]
    if selected:
        with (raw/"gazebo-detour-trajectory.jsonl").open("w",encoding="utf-8") as f:
            for q in selected: f.write(json.dumps(q,ensure_ascii=False)+"\n")
    cost=next(r["length_m"] for r in plan["route"]["legs"] if r["from"]=="obs_A1" and r["to"]=="obs_A2")
    result={"run_id":rid,"mission_id":mid,"plan_hash":plan["plan_hash"],
            "confirmation_plan_matches":plan["plan_hash"]==confirmation["plan_hash"],
            "nominal_length_m":cost,"path_updates_for_preserved_goal":len(swept),
            "paths_clearing_fixture_and_crossing_same_x":len(through),
            "first_detour_length_m":through[0]["length_m"] if through else None,
            "max_detour_length_m":max((q["length_m"] for q in through),default=None),
            "fixture_size_m":size,"fixture_center_map":centre,"insertion_monotonic":added["monotonic"],
            "inserted_during_goal_lease":True,
            "corridor_crossing_samples":len(corridor),
            "sampled_min_center_to_fixture_surface_m":min((clearance(q["x"]+2.6,q["y"]) for q in selected),default=None),
            "lateral_displacement_at_fixture_m":max((abs(q["y"]-centre[1]) for q in corridor),default=None),
            "actual_station_completions":dict(visits),"terminal":outcome["status"],
            "completed_targets":outcome.get("completed_targets"),"safe_home":outcome.get("w260",{}).get("manager",{}).get("safe_home"),
            "vision_frames":outcome.get("vision_frames")}
    result["closed_loop"]=bool(result["confirmation_plan_matches"] and result["paths_clearing_fixture_and_crossing_same_x"]
                              and corridor and result["lateral_displacement_at_fixture_m"]>size[1]/2
                              and visits==Counter({"obs_A1":1,"obs_A2":1,"obs_B1":1})
                              and result["terminal"]=="COMPLETED" and result["safe_home"])
    (raw/"real-detour-summary.json").write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
