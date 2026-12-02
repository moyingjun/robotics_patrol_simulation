"""Exercise W2.60 AUTO and the real arbiter keyboard adapter inside one formal run."""
from collections import deque
import json
from pathlib import Path
import sys
from time import monotonic, sleep
from uuid import uuid4

import runtime12
from gateway import motion
from mission import stop_formal

RUN = Path(sys.argv[1]).resolve()
META = json.loads((RUN / "run_meta.json").read_text())
BASE = Path(META["patrol_dir"])
PAUSE = Path("/tmp/w260_pause")
MARK = uuid4().hex
AUTO_STOP = "--auto-stop" in sys.argv[2:]
LOG = RUN / "logs/r3-mode-handoff.jsonl"
OUTPUTS = deque(maxlen=300)
cursor = 0


def log(event, **fields):
    with LOG.open("a", encoding="utf-8") as out:
        out.write(json.dumps({"event": event, "monotonic": monotonic(), **fields}, ensure_ascii=False)+"\n")


def command(op, **payload):
    return motion(RUN, {"op": op, "run_id": RUN.name, **payload})


def phase():
    try:
        return json.loads((BASE/"manager/mission_state.json").read_text())["phase"]
    except (OSError, ValueError, KeyError):
        return None


def outputs():
    global cursor
    file = RUN/"logs/snapshot-readings.jsonl"
    if not file.is_file():
        return OUTPUTS
    with file.open("rb") as source:
        source.seek(cursor)
        while line := source.readline():
            if not line.endswith(b"\n"):
                break
            cursor = source.tell()
            row = json.loads(line)
            if row.get("event") == "output":
                OUTPUTS.append(row)
    return OUTPUTS


def wait(check, label, timeout=22):
    deadline = monotonic()+timeout
    while monotonic() < deadline:
        try:
            result = check()
        except OSError:
            result = None
        if result:
            return result
        sleep(.07)
    raise RuntimeError(label)


def output_since(at, owner, moving):
    return next((row for row in reversed(outputs()) if row["monotonic"] >= at
                 and row["owner"] == owner and row["moving"] is moving), None)


def resting():
    status = command("state")
    return status if status["ready"] and status["restful"] and not status["owner"] else None


def moving_auto():
    status = command("state")
    tail = next(reversed(outputs()), {})
    if status.get("mode") == "AUTO_PATROL" and tail.get("owner") == "NAV2" and tail.get("moving"):
        return tail
    return None


def keys(token, count, *, focused=True, deadman=True):
    reply = command("keys", token=token, seq=count, keys=["KeyW"], focused=focused, deadman=deadman)
    if not reply.get("ok") or phase() != "PAUSED":
        raise RuntimeError(f"keyboard command/ownership failed: {reply}")


def main():
    token = None
    try:
        start = wait(moving_auto, "AUTO did not produce motion", timeout=75)
        log("auto_moving", output=start, phase=phase())
        denied = command("claim", client="r2_unapproved_keyboard")
        assert not denied.get("ok")
        log("takeover_denied_while_auto", reply=denied)
        with PAUSE.open("x", encoding="utf-8") as handle:
            handle.write(MARK)
        wait(lambda: phase() == "PAUSED", "AUTO failed to acknowledge pause")
        log("auto_pause_settled", arbiter=wait(resting, "AUTO failed to stop"))
        for check in ("deadman", "focus", "disconnect"):
            lease=command("claim",client="r2_approved_keyboard")
            if not lease.get("ok"):
                raise RuntimeError(str(lease))
            token=lease["token"]
            seq=0
            start = monotonic()
            for _ in range(8):
                seq += 1
                keys(token, seq)
                sleep(.05)
            positive = wait(lambda: output_since(start, "TELEOP", True), "keyboard produced no Arbiter motion")
            stopped_at = monotonic()
            if check != "disconnect":
                seq += 1
                keys(token, seq, focused=check != "focus", deadman=check != "deadman")
            zero = wait(lambda: output_since(stopped_at, "TELEOP", False) or output_since(stopped_at, None, False),
                        f"{check} did not zero the arbiter", timeout=4)
            log("teleop_safety", check=check, moving=positive, zero=zero, zero_delay_s=zero["monotonic"]-stopped_at)
            if command("state").get("owner")=="TELEOP":
                log("keyboard_release", reply=command("release", token=token, reason="r2_return_to_auto"))
            token = None
            log("keyboard_released_settled", check=check, arbiter=wait(resting, "Keyboard did not release while resting"))
        if PAUSE.read_text() != MARK:
            raise RuntimeError("AUTO pause owner changed")
        PAUSE.unlink()
        mark = monotonic()
        log("auto_resumed", output=wait(lambda: output_since(mark, "NAV2", True), "AUTO did not resume"))
    finally:
        if token:
            command("release", token=token, reason="r2_probe_cleanup")
        if PAUSE.is_file() and PAUSE.read_text() == MARK:
            PAUSE.unlink()


def stop_auto():
    moving = wait(moving_auto, "AUTO did not produce motion", timeout=75)
    log("auto_stop_while_moving", motion=moving, phase=phase())
    stop_formal(RUN)
    proof = json.loads((RUN/"control/cancel_result.json").read_text())
    log("auto_stop_result", proof=proof)


def paused_checkpoint():
    source=BASE/"manager/mission_state.json"
    def at_breakpoint():
        body=json.loads(source.read_text())
        state=(body.get("stations") or {}).get("obs_B1",{}).get("state")
        return body.get("completed")==["obs_A2"] and state=="NAVIGATING"

    wait(at_breakpoint,"AUTO did not reach the second-station breakpoint",timeout=135)
    with PAUSE.open("x",encoding="utf-8") as handle:
        handle.write(MARK)
    try:
        wait(lambda:phase()=="PAUSED","Breakpoint pause was not acknowledged")
        lease=wait(resting,"Breakpoint did not physically settle")
        raw=json.loads(source.read_text())
        assert raw["phase"]=="PAUSED" and raw["completed"]==["obs_A2"]
        path=Path(__file__).resolve().parent/"raw/auto-resume-checkpoint.json"
        path.write_text(json.dumps(raw,indent=2)+"\n",encoding="utf-8")
        log("checkpoint_captured",lease=lease,source_run=RUN.name,completed=raw["completed"])
    finally:
        if PAUSE.read_text()==MARK:
            PAUSE.unlink()
    stop_auto()


def stop_teleop():
    wait(moving_auto,"AUTO unavailable for TELEOP takeover",timeout=75)
    with PAUSE.open("x",encoding="utf-8") as handle:
        handle.write(MARK)
    token=None
    try:
        wait(lambda:phase()=="PAUSED","AUTO failed to pause for TELEOP STOP")
        wait(resting,"AUTO did not settle")
        lease=command("claim",client="w211r3_stop_teleop")
        assert lease.get("ok"),lease
        token=lease["token"]
        at=monotonic()
        for seq in range(1,7):
            keys(token,seq)
            sleep(.045)
        positive=wait(lambda:output_since(at,"TELEOP",True),"No actual TELEOP control",timeout=3)
        state=command("state")
        assert state["owner"]=="TELEOP" and phase()=="PAUSED",state
        log("teleop_stop_while_moving",output=positive,state=state)
        stop_formal(RUN)
        log("teleop_stop_result",proof=json.loads((RUN/"control/cancel_result.json").read_text()))
    finally:
        if token and not (RUN/"control/stop_state.json").exists():
            command("release",token=token,reason="r3_probe_cleanup")
        if PAUSE.is_file() and PAUSE.read_text()==MARK:
            PAUSE.unlink()


if __name__ == "__main__":
    if "--teleop-stop" in sys.argv[2:]:
        stop_teleop()
    elif "--checkpoint" in sys.argv[2:]:
        main()
        paused_checkpoint()
    elif AUTO_STOP:
        try:
            main()
        finally:
            LOG = RUN / "logs/r3-auto-stop.jsonl"
            stop_auto()
    else:
        main()
