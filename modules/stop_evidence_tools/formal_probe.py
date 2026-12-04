"""Verify W2.60 pause, exclusive manual takeover, return to patrol and STOP."""
from datetime import datetime,timezone
import json
from pathlib import Path
import sys
from time import monotonic,sleep
from uuid import uuid4

from runtime import HERE
from gateway import motion
from stop_submission import submission_lock
from w266_stop_control import write_record

run=Path(sys.argv[1]).resolve()
meta=json.loads((run/"run_meta.json").read_text())
patrol=Path(meta["patrol_dir"])
pause,stop=Path("/tmp/w260_pause"),Path("/tmp/w260_stop")
marker=uuid4().hex
trace=(run/"logs/formal_handoff.jsonl").open("x",encoding="utf-8",buffering=1)


def log(event,**data):
    trace.write(json.dumps({"event":event,"monotonic":monotonic(),**data},allow_nan=False)+"\n")


def command(op,**data):
    return motion(run,{"op":op,"run_id":run.name,**data})


def phase():
    try:
        state=json.loads((patrol/"manager/mission_state.json").read_text())
        return state.get("phase") if state.get("run_id")==run.name else None
    except (OSError,ValueError):
        return None


def owner():
    try:
        return command("state")
    except OSError:
        return {}


def moving_events():
    file=run/"logs/motion_arbiter.log"
    if not file.is_file():
        return []
    result=[]
    for line in file.read_text().splitlines():
        try:
            data=json.loads(line)
        except ValueError:
            continue
        if data.get("event")=="output" and data.get("moving"):
            result.append(data)
    return result


def wait_for(check, timeout, reason):
    until=monotonic()+timeout
    while monotonic()<until:
        if result:=check():
            return result
        sleep(.06)
    raise RuntimeError(reason)


def stop_latch():
    with submission_lock(run):
        journal=run/"control/stop_state.json"
        if not journal.exists():
            at=monotonic()
            write_record(journal,{"run_id":run.name,"request_id":uuid4().hex,"state":"STOP_REQUESTED",
                                  "request_monotonic":at,"requested_utc":datetime.now(timezone.utc).isoformat()})
            log("formal_stop_requested",request_monotonic=at)


def main():
    try:
        start=wait_for(lambda:next((x for x in reversed(moving_events()) if x["owner"]=="NAV2"),None),
                       40,"W2.60 did not move through the arbiter")
        log("auto_moving",sample=start,phase=phase())
        denied=command("claim",client="unapproved-formal-takeover")
        log("unapproved_takeover",reply=denied)
        if denied.get("ok"):
            raise RuntimeError("Formal protection granted unauthorized manual control")

        with pause.open("x",encoding="utf-8") as file:
            file.write(marker)
        log("operator_authorized_pause")
        wait_for(lambda:phase()=="PAUSED",15,"W2.60 pause was not acknowledged")
        wait_for(lambda:(s:=owner()).get("ready") and s.get("restful") and not s.get("owner"),
                 15,"No verified standstill after W2.60 pause")
        log("formal_pause_settled",phase=phase())

        lease=command("claim",client="authorized-formal-keyboard")
        if not lease.get("ok"):
            raise RuntimeError(str(lease))
        token=lease["token"]
        log("manual_lease_granted")
        begin=monotonic()
        seq=0
        while monotonic()-begin<1.0:
            seq+=1
            reply=command("keys",token=token,seq=seq,keys=["KeyW"],focused=True,deadman=True)
            if not reply.get("ok") or phase()!="PAUSED":
                raise RuntimeError("Formal pause was lost in manual motion")
            sleep(.05)
        command("release",token=token,reason="return_to_auto")
        if not any(x["owner"]=="TELEOP" and x["monotonic"]>=begin for x in moving_events()):
            raise RuntimeError("Manual lease had no nonzero arbiter output")
        wait_for(lambda:(s:=owner()).get("ready") and s.get("restful") and not s.get("owner"),
                 15,"No verified standstill after manual release")
        if phase()!="PAUSED" or pause.read_text()!=marker:
            raise RuntimeError("Formal manual takeover identity changed")
        log("manual_released_settled",phase=phase())
        pause.unlink()
        resumed=monotonic()
        log("operator_resumed_auto")
        final=wait_for(lambda:next((x for x in reversed(moving_events()) if
                                   x["owner"]=="NAV2" and x["monotonic"]>resumed),None),
                       25,"W2.60 did not resume motion under the common arbiter")
        log("auto_resumed_motion",sample=final,phase=phase())
        stop_latch()
        result=run/"control/cancel_result.json"
        wait_for(result.is_file,35,"Formal STOP proof did not complete")
        proof=json.loads(result.read_text())
        log("formal_stop_result",ok=proof.get("ok"),phase=proof.get("phase"),joint_window_s=proof.get("joint_window_s"))
        if not proof.get("ok"):
            raise RuntimeError(str(proof.get("error")))
    finally:
        if pause.is_file() and pause.read_text()==marker:
            pause.unlink()
        if Path("/tmp/w260_stack.pid").is_file() and Path("/tmp/w260_stack.pid").read_text().strip()==str(meta["pid"]):
            if not stop.exists():
                stop.touch()
            log("scoped_w260_teardown_requested")
        trace.close()


main()

