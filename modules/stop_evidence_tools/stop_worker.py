"""Warm R2 STOP discovery and enforce a joint physical evidence window."""
import json
from pathlib import Path
import sys
from time import monotonic
import rclpy
import runtime
from ros_stop_all import RosStop
from stop_all import StopAll
from stop_progress import progress_emitter
from stop_submission import outstanding
from w266_stop_control import MAX_GAP, QUIET_SECONDS, read_state, write_record


class ContinuousStop(RosStop):
    def quiet_evidence(self, now):
        proof=super().quiet_evidence(now)
        if proof is None or len(self.cmd_zeros)<2:
            return None
        start=max(self.window.since,self.window.odom[0][0],self.window.gt[0][0],self.cmd_zeros[0])
        end=min(self.window.odom[-1][0],self.window.gt[-1][0],self.cmd_zeros[-1])
        if end-start<QUIET_SECONDS or max((b-a for a,b in zip(self.cmd_zeros,self.cmd_zeros[1:])),default=0)>MAX_GAP:
            return None
        return {**proof,"joint_window_s":end-start,"zero_start":start,"zero_end":end}


class VerifiedStop(StopAll):
    def __init__(self, io, emit, active, known):
        super().__init__(io, emit)
        self.required=active
        self.known=active|known
        self.confirmed=False

    def _phase(self, phase):
        if phase=="CANCEL_CONFIRMED" and not self.required <= self.acknowledged:
            return
        if phase=="CANCEL_CONFIRMED":
            self.confirmed=True
        if phase=="ACTION_TERMINAL" and not self.confirmed and self.required <= self.acknowledged:
            super()._phase("CANCEL_CONFIRMED")
            self.confirmed=True
        return super()._phase(phase)

    def _step(self):
        ready=super()._step()
        for key in self.goals-self.known:
            self._error(("late_goal", *key),"goal_not_present_when_stop_latched")
        return ready

    def _report(self, ok, *, error=None, quiet=None):
        uncanceled={goal for goal in self.required if goal not in self.acknowledged or self.results.get(goal)!=5}
        if uncanceled:
            self.emit("active_goal_cancellation_unconfirmed",goals=sorted(uncanceled))
            ok,error=False,"matching_active_goal_cancel_ack_or_canceled_missing"
        return super()._report(ok,error=error,quiet=quiet)


def main():
    run=Path(sys.argv[1]).resolve()
    rclpy.init()
    node=rclpy.create_node("w266_stop_stack")
    emit=lambda *_a, **_kw: None
    io=ContinuousStop(rclpy,node,run,lambda *a,**kw:emit(*a,**kw))
    marker=run/"control/stop_worker_ready.json"
    try:
        latch=None
        while rclpy.ok():
            io.poll(monotonic()+0.05)
            if all(io.ready(action) for action in io.actions) and not marker.exists():
                write_record(marker,{"run_id":run.name,"monotonic":monotonic(),"actions":sorted(io.actions)})
            latch=read_state(run)
            if latch:
                break
        if not latch or latch.get("run_id")!=run.name:
            raise RuntimeError("same-run STOP latch unavailable")
        with (run/"logs/stop_trace.jsonl").open("x",encoding="utf-8",buffering=1) as log:
            def trace(event, **fields):
                log.write(json.dumps({"event":event,"monotonic":monotonic(),**fields},allow_nan=False)+"\n")
            emit=progress_emitter(run,latch,trace)
            active=io.active_goals()
            pending,accepted=outstanding(run,io.actions)
            required=active|{key for key in accepted if key in io.seen_active}
            authorized=set()
            marker=run/"control/delegated_goals.json"
            if marker.is_file():
                for uid, entry in json.loads(marker.read_text(encoding="utf-8")).items():
                    request_at=latch["request_monotonic"]
                    if (("/follow_waypoints",entry["parent"]) in required and entry["observed_monotonic"]<=request_at):
                        child=("/navigate_to_pose",uid)
                        authorized.add(child)
                        if entry["terminal_monotonic"] is None or entry["terminal_monotonic"]>request_at:
                            required.add(child)
            io.seen_active=set(required)
            emit("latch_observed",request_monotonic=latch.get("request_monotonic"),
                 active=sorted(required),pending=sorted(pending),delegated=sorted(authorized))
            result=VerifiedStop(io,emit,required,pending|authorized).run(20.0)
            emit("navigation_stop",**result)
        write_record(run/"control/cancel_result.json",result)
    except KeyboardInterrupt:
        return
    except Exception as error:
        write_record(run/"control/cancel_result.json",{"ok":False,"phase":"STOP_FAILED","error":str(error)})
        raise
    finally:
        io.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    main()

