"""Summarize actual frozen-gate reads and separately prove exact expiry on a fixture."""
import json
from pathlib import Path
from statistics import quantiles
import sys

from pilot11 import HERE, paths, read


def pcts(values):
    if not values:
        return None
    ordered=sorted(values)
    def get(frac):
        point=(len(ordered)-1)*frac
        i=int(point)
        low=ordered[i]
        return low+(ordered[min(i+1,len(ordered)-1)]-low)*(point-i)
    return {k:round(1000*v,4) for k,v in (("p50_ms",get(.50)),("p95_ms",get(.95)),
                                          ("p99_ms",get(.99)),("max_ms",ordered[-1]))}


def summarize(rid, begin=0, end=float("inf")):
    root=HERE/"runs"/rid
    if not (root/"logs/snapshot-readings.jsonl").exists():
        root,_=paths(rid)
    readings=[]
    events=[]
    with (root/"logs/snapshot-readings.jsonl").open(encoding="utf-8") as f:
        for line in f:
            if not line.endswith("\n"):
                break
            row=json.loads(line)
            if begin<=row["monotonic"]<=end:
                (readings if row["event"]=="snapshot_read" else events).append(row)
    prod=[x for x in events if x["event"]=="snapshot_tick"]
    probes=[x for x in events if x["event"]=="admission_probe"]
    leased=[x for x in readings if x["lease_id"]]
    output={"scope":"LIVE_GAZEBO","run_id":rid,"interval_monotonic":[begin,end if end!=float("inf") else None],
            "total_snapshot_reads":len(readings),"active_lease_reads":len(leased),
            "age_all":pcts([x["snapshot_age"] for x in readings]),"age_with_lease":pcts([x["snapshot_age"] for x in leased]),
            "probe_age_when_read":pcts([x["probe_age_at_read"] for x in readings if x.get("probe_age_at_read") is not None]),
            "expired_reads":sum(x["snapshot_age"]>.5 for x in readings),
            "expired_lease_reads":sum(x["snapshot_age"]>.5 for x in leased),
            "probe_expired_reads":sum(x.get("reject_reason")=="probe_expired" for x in readings),
            "rejected_reads":sum(not x["accepted"] for x in readings),
            "rejected_lease_reads":sum(not x["accepted"] for x in leased),
            "observed_gate_frames":len(prod),
            "gate_versions_regressed":sum(a["snapshot_version"]>b["snapshot_version"] for a,b in zip(prod,prod[1:])),
            "run_ids":sorted({x["run_id"] for x in readings}),
            "producer_epochs":sorted({x["producer_epoch"] for x in readings}),
            "tick_gap":pcts([x["tick_gap"] for x in prod if x["tick_gap"] is not None]),
            "guard_wait":pcts([x["guard_wait_s"] for x in prod]),"producer_work":pcts([x["producer_s"] for x in prod]),
            "graph_probe_cost":pcts([x["graph_s"] for x in probes]),"ownership_probe_cost":pcts([x["ownership_s"] for x in probes]),
            "file_mirror":read(root/"logs/last-snapshot.json")}
    return output


def fixture():
    import runtime11
    from arbiter11 import AGE_LIMIT, AsyncMotionIO, MeasuredMotion, Probe
    from motion import Denied, Live, Owner, Run, Topology
    from types import SimpleNamespace
    from dataclasses import replace
    topology=Topology(frozenset(["w266_motion_arbiter"]),frozenset(["/cmd_vel_arbitrated"]),
                      frozenset(["velocity_smoother"]),frozenset(["/cmd_vel_smoothed"]),frozenset(["collision_monitor"]))
    t=[12.]
    own=Run(8848,"fixture_current")
    adapter=SimpleNamespace(probe_used=Probe(1,t[0],t[0],topology,True),nav_mode="AI_MISSION",evidence=lambda *_,**__:None)
    e=MeasuredMotion(adapter)
    e._clock=lambda: t[0]
    e.observe(Live(own,"map",t[0],True,True,False,topology,frozenset(),True))
    e.claim(own,Owner.NAV2,"fixture",map_id="map",goals=frozenset(["G"]))
    t[0]=12.1
    e.observe(replace(e._live,at=t[0],active_goals=frozenset(["G"])))
    t[0]=12.49
    assert e.output((.2,0.))==(.2,0.)
    # A recently published composite cannot revive its expired source sample.
    t[0]=12.501
    assert e.output((.2,0.))==(0.,0.) and e.state()["brake"].stop
    v=e.version
    try:
        e.observe(replace(e._live,at=12.0))
    except Denied:
        pass
    else:
        raise AssertionError("regressed frame was accepted")
    assert e.version==v
    t[0]=13.
    adapter.probe_used=Probe(2,t[0],t[0],topology,True)
    e2=MeasuredMotion(adapter);e2._clock=lambda:t[0]
    e2.observe(Live(own,"map",t[0],True,True,False,topology,frozenset(),True))
    t[0]=13.501
    assert not e2.state()["ready"]
    try:
        e2.claim(own,Owner.NAV2,"fixture",map_id="map",goals=frozenset(["G"]))
    except Denied:
        pass
    else:
        raise AssertionError("dead publisher admitted claim")
    dummy=SimpleNamespace(run=SimpleNamespace(name="fixture_current"),evidence=lambda *_,**__:None)
    try:
        AsyncMotionIO.command(dummy,{"op":"state","run_id":"fixture_other"})
    except Denied:
        pass
    else:
        raise AssertionError("foreign run was accepted")
    return {"scope":"SOFTWARE_CLOCK_FIXTURE","threshold_s":AGE_LIMIT,"fresh_output":True,
            "source_expiry_zeroed":True,"unavailable_producer_denied":True,
            "regressed_version_rejected":True,"different_run_rejected":True}


if __name__=="__main__":
    args=sys.argv[1:]
    result=fixture() if args==["--fixture"] else summarize(args[0],*map(float,args[1:]))
    print(json.dumps(result,ensure_ascii=False,indent=2))
