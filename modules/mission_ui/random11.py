"""Measure the first five-slot mission during independent background CPU and API load."""
import json
import multiprocessing as mp
import os
from pathlib import Path
import time

from pilot11 import HERE, accept, follow, idle, log, paths, plan, read, request

LOG = "random5-live.jsonl"


def workload(cpu, end):
    os.sched_setaffinity(0,{cpu})
    from hashlib import sha256
    payload=b"w26710r1"*8192
    while time.monotonic()<end:
        sha256(payload).digest()


def pressure(run_id, begin, end):
    cfg=(HERE/"raw"/run_id/"namespace.txt").read_text()
    cpus=next(x.split("background_cpus=")[1] for x in cfg.splitlines() if "background_cpus=" in x)
    workers=[mp.Process(target=workload,args=(int(cpu),end)) for cpu in cpus.split(",")[::6][:5]]
    for job in workers: job.start()
    log(LOG,"pressure_start",cpu_workers=len(workers),snapshot_window=[begin,end],run_id=run_id)
    reads=0
    ok=0
    invalid=0
    regression=0
    previous=None
    mirror=paths(run_id)[0]/"logs/last-snapshot.json"
    while time.monotonic()<end:
        try:
            code,row=request("state")
            ok+=code==200 and row.get("run_id")==run_id
            reads+=1
            try:
                snap=read(mirror)
                key=(snap["run_id"],snap["producer_epoch"],snap["snapshot_version"])
                if key[0]!=run_id or previous and (key[:2]!=previous[:2] or key[2]<previous[2]):
                    regression+=1
                previous=key
            except (OSError, ValueError, KeyError):
                invalid+=1
        except OSError:
            break
        time.sleep(.075)
    for job in workers: job.join()
    log(LOG,"pressure_end",api_reads=reads,same_run_ok=ok,mirror_invalid=invalid,mirror_regressed=regression,run_id=run_id)


def main():
    saved=read(HERE/"raw/first-random-preview.json")["plan"]
    receipt=HERE/"missions"/saved["mission_id"]/"confirmed.json"
    deadline=time.monotonic() if (HERE/"raw"/LOG).exists() else time.monotonic()+80
    while not receipt.exists() and time.monotonic()<deadline:
        time.sleep(.35)
    if receipt.exists():
        item=saved
        log(LOG,"confirmation",actor="human_browser",mission_id=item["mission_id"],receipt=read(receipt))
    else:
        item=plan("随机抽取 5 个货位，随机种子 418，完成后返回 HOME。",LOG)
        accept(item,LOG)
        log(LOG,"original_manual_ticket_still_pending",mission_id=saved["mission_id"])
    now=time.monotonic()
    worker=mp.Process(target=pressure,args=(item["run_id"],now,now+110))
    worker.start()
    try:
        outcome=follow(item,LOG)
        expected=set(item["selected_targets"])
        by_slot={r["slot_id"]:r for r in outcome.get("target_slot_results",[])}
        summary=outcome.get("w260") or {}
        manager=summary.get("manager") or {}
        passed=(len(expected)==5 and expected==set(outcome.get("completed_targets",[]))==set(by_slot)
                and all(x["state"]!="UNKNOWN" for x in by_slot.values()) 
                and outcome["status"]=="COMPLETED" and bool(manager.get("safe_home")))
        log(LOG,"acceptance",passed=passed,mission_id=item["mission_id"],five_targets=sorted(expected),
            observed=sorted(by_slot),safe_home=manager.get("safe_home"),vision_frames=outcome.get("vision_frames"),
            parser=item["parser"],seed=item["random_seed"])
        if passed:
            ready=idle()
            log(LOG,"idle_after_random",mission_id=item["mission_id"],mode=ready["motion"])
    finally:
        worker.join()


if __name__=="__main__":
    main()
