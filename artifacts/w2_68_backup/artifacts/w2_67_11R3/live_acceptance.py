"""Run independent comparison, motion-mode and SLAM evidence in sequence."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import compare_live
import experiment
import live
import regression
from audit_stop import rows

HERE=live.HERE


def modes(case,_limit):
    rid=(HERE/"raw/live.run").read_text().strip()
    ctl,data=live.paths(rid)
    regression.until(lambda:(ctl/"run_meta.json").is_file(),140,"Formal control metadata unavailable")
    if case=="resume_auto":
        experiment.ready()
        original=live.load(HERE/"raw/auto-resume-checkpoint.json")
        terminal=live.load(data/"patrol/summary.json")
        journal=rows(data/"manager/manager_events.jsonl")
        loaded=next((r for r in journal if r.get("event")=="CHECKPOINT_LOADED" or r.get("type")=="CHECKPOINT_LOADED"),None)
        manager=terminal["manager"]
        if not manager.get("safe_home") or set(manager["completed"])!={"obs_A2","obs_B1"}:
            raise RuntimeError("Resumed AUTO did not complete the required route and HOME")
        live.capture("modes","resumed_auto",run_id=rid,previous_run=original["run_id"],
                     completed_before=original["completed"],finish=terminal,checkpoint_event=loaded)
        experiment.execute_scenario("invalidation_final")
        return
    args=[*live.namespace(rid),"python3","-B",str(HERE/"mode_probe.py"),str(ctl),
          "--teleop-stop" if case=="teleop_stop" else "--checkpoint"]
    with (HERE/"raw"/(case+"-probe.log")).open("ab") as log:
        subprocess.run(args,stdout=log,stderr=subprocess.STDOUT,timeout=280,check=True)


def ready_after_long():
    records=rows(HERE/"raw/live-long.jsonl")
    end=next((e for e in reversed(records) if e["event"]=="terminal"),None)
    if end:
        rid=end["result"]["run_id"]
        return (HERE/"raw"/rid/"archive-complete").is_file() and free()


def free():
    return subprocess.run(["flock","-n","/tmp/w260_stack.lock","-c","true"]).returncode==0


def frontier(case):
    with (HERE/"raw"/(case+".log")).open("ab") as target:
        status=subprocess.run(["bash",str(HERE/"explore.sh")],stdout=target,stderr=subprocess.STDOUT,timeout=470)
    live.capture("acceptance","frontier_finished",stage=case,exit_code=status.returncode)
    if status.returncode:
        raise RuntimeError(f"Frontier process exited {status.returncode}; inspect the original launch gate")


def stage(name):
    try:
        if name.startswith("frontier"):
            frontier(name)
        elif name in {"checkpoint_auto","resume_auto","teleop_stop"}:
            opts={"W211_AUTO_REGRESSION":"1","W211R3_RESUME_AUTO":"1" if name=="resume_auto" else "0"}
            regression.with_stack(name,3000,modes,opts)
        else:
            regression.with_stack(name,3000,compare_live.run)
        live.capture("acceptance","stage_finished",stage=name)
    except Exception as error:
        live.capture("acceptance","stage_failed",stage=name,error=str(error))
        if not free():
            raise


if __name__=="__main__":
    cases=("B_occupied","C_fixed","C_dynamic","checkpoint_auto","resume_auto","teleop_stop","frontier_1","frontier_2")
    cli=argparse.ArgumentParser()
    cli.add_argument("stage",choices=("suite",*cases))
    cli.add_argument("--from-stage",choices=cases)
    args=cli.parse_args()
    if args.stage=="suite":
        regression.until(ready_after_long,2200,"The long STOP scope has not released its formal run")
        start=cases.index(args.from_stage) if args.from_stage else 0
        if start:
            live.capture("acceptance","suite_resume",stage=cases[start])
        for name in cases[start:]:
            stage(name)
        (HERE/"raw/acceptance.complete").write_text("all staged attempts finished\n",encoding="utf-8")
    else:
        stage(args.stage)
