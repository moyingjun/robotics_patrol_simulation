"""Plot measured thesis evidence, retaining zero-gain and failed trials."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from audit_stop import rows

HERE=Path(__file__).resolve().parent
OUT=HERE/"charts"
TEAL="#20766f"
BLUE="#27618d"
GRAY="#a0a8b4"


def save(fig,name):
    fig.savefig(OUT/name,dpi=155)
    plt.close(fig)


def paired(experiments):
    table={}
    for trial in experiments:
        if trial.get("report_pair"):
            table.setdefault(trial["pair"],{})[trial["planner_type"]]=trial
    fields=(("planned_distance","Nav2 route length (m)"),("actual_distance","Gazebo traveled distance (m)"),
            ("planning_seconds","Preview latency (wall seconds)"),("duration","Task execution (simulation seconds)"))
    fig,axes=plt.subplots(2,2,figsize=(10,7),layout="constrained")
    for ax,(field,title) in zip(axes.flat,fields):
        for pair in table.values():
            a,b=pair["fixed"],pair["dynamic"]
            if a[field] is not None and b[field] is not None:
                ax.plot((0,1),(a[field],b[field]),"o-",color=TEAL if a["paired_start_pass"] else GRAY,alpha=.65)
        ax.set_title(title,loc="left")
        ax.set_xticks([0,1],["Fixed","Dynamic"])
        ax.grid(axis="y",alpha=.22)
    fig.suptitle("A · Clear layout, R2 paired evidence\nGreen: matched start · Gray: start outside tolerance",fontsize=14,weight="bold")
    save(fig,"fixed-vs-dynamic.png")


def random_success(summary):
    fig,ax=plt.subplots(figsize=(8,4),layout="constrained")
    totals=[summary["attempts"],summary["first_attempts"],summary["retries"],summary["seeds"]]
    passed=[summary["completed"],summary["first_completed"],summary["retry_completed"],summary["completed"]]
    x=range(4)
    bars=ax.bar(x,[a/b*100 for a,b in zip(passed,totals)],color=[TEAL,TEAL,BLUE,BLUE],width=.58)
    ax.bar_label(bars,labels=[f"{a}/{b}" for a,b in zip(passed,totals)],padding=5)
    ax.set_ylim(0,112)
    ax.set_xticks(list(x),["All attempts","First submission","Retry","Seeds completed"])
    ax.set_ylabel("Success rate (%)")
    ax.set_title("Random mission outcomes · R2",loc="left",weight="bold")
    ax.grid(axis="y",alpha=.2)
    save(fig,"random-success.png")


def frontier_growth(experiments):
    traces=[r for r in experiments if r["planner_type"]=="frontier"]
    fig,ax=plt.subplots(figsize=(8.5,4.5),layout="constrained")
    labels=[]
    for i,trial in enumerate(traces):
        label=f"{trial['version']} · {trial['run_id'].split('_')[2]}"
        labels.append(label)
        a,b=trial["initial_known"],trial["final_known"]
        if a is None or b is None:
            ax.text(i,160,trial["final_status"],ha="center",fontsize=9)
            continue
        ax.bar(i,a,color=GRAY,width=.58,label="Initial known" if not i else "_nolegend_")
        ax.bar(i,b-a,bottom=a,color=TEAL,width=.58,label="Net known change" if not i else "_nolegend_")
        ax.text(i,b+160,f"{b-a:+,}",ha="center",fontsize=9)
    ax.set_xticks(range(len(labels)),labels)
    ax.set_ylabel("Occupancy grid cells")
    ax.grid(axis="y",alpha=.2)
    ax.legend(loc="upper left")
    ax.set_title("Independent Frontier runs · growth at run end",loc="left",weight="bold")
    save(fig,"frontier-growth.png")


def recovery_timeline(results):
    r=next(row for row in results if row["case"]=="recovery")
    if r.get("status")!="PASS":
        return
    first=r["old_recovery_uuid"]
    second=r["active_uuids"][0]
    folder=HERE/"missions"/r["mission_id"]
    run=HERE/"runs"/r["run_id"]
    actions=rows(folder/"results/viewpoint-events.jsonl")
    migration=rows(folder/"adaptive.jsonl")
    stop=rows(run/"logs/stop_trace.jsonl")
    events=[("Costmap confirms occupation",next(e for e in migration if e["event"]=="active_viewpoint_invalidated" and e["uuid"]==first)),
            ("Matching CancelGoal ACK",next(e for e in actions if e["event"]=="cancel_ack" and e["uuid"]==first)),
            ("Old UUID CANCELED",next(e for e in actions if e["event"]=="action_terminal" and e["uuid"]==first)),
            ("First joint physical standstill",next(e for e in actions if e["event"]=="STOPPED_SETTLED" and e["uuid"]==first)),
            ("Replacement UUID active",next(e for e in actions if e["event"]=="action_accepted" and e["uuid"]==second)),
            ("Operator STOP on replacement",next(e for e in stop if e["event"]=="latch_observed")),
            ("STOPPED_SETTLED",next(e for e in stop if e["event"]=="navigation_stop" and e["ok"]))]
    start=events[0][1]["monotonic"]
    timings=[e["monotonic"]-start for _,e in events]
    fig,ax=plt.subplots(figsize=(10,5),layout="constrained")
    ax.hlines(range(len(events)),0,timings,color=GRAY)
    ax.scatter(timings,range(len(events)),color=TEAL,zorder=3)
    ax.set_yticks(range(len(events)),[name for name,_ in events])
    ax.invert_yaxis()
    ax.set_xlim(-.6,max(timings)+2.2)
    for i,dt in enumerate(timings):
        ax.text(dt+.22,i,f"{dt:.3f}",va="center",fontsize=9)
    ax.set_xlabel("Monotonic seconds since target invalidation")
    ax.set_title("R3 · Dynamic recovery and STOP on the replacement goal",loc="left",weight="bold")
    ax.grid(axis="x",alpha=.2)
    save(fig,"recovery-timeline.png")


if __name__=="__main__":
    data=json.loads((HERE/"EXPERIMENT_METRICS.json").read_text(encoding="utf-8"))
    OUT.mkdir(exist_ok=True)
    paired(data["experiments"])
    random_success(data["random_stability_r2"])
    frontier_growth(data["experiments"])
    recovery_timeline(data["stop_regressions"])
