"""Run the protected R3 motion probe through the closeout motion lease."""
import json
from pathlib import Path
import sys
from time import monotonic,sleep

import runtime
from gateway import motion
import live_stop_acceptance as probe
import stop_submission

start_goal=stop_submission.start_goal
run=Path(sys.argv[1]).resolve()
late=None


def admitted(run_dir, action, send):
    def arm(uid):
        reply=motion(run,{"op":"nav_arm","run_id":run.name,"action":action,"uuid":uid.hex})
        if not reply.get("ok"):
            raise RuntimeError("Nav2 lease denied: "+str(reply))
        return send(uid)
    return start_goal(run_dir,action,arm)


fetch=probe.fetch
def traced_fetch(path,payload=None):
    global late
    if path=="/api/operator/stop" and late is None:
        try:
            reply=motion(run,{"op":"claim","run_id":run.name,"client":"manual-preemption-probe"})
            (run/"control/manual_preemption_probe.json").write_text(json.dumps({"monotonic":monotonic(),**reply})+"\n",encoding="utf-8")
            if reply.get("ok"):
                motion(run,{"op":"release","run_id":run.name,"token":reply["token"],"reason":"unexpected_test_grant"})
        except OSError:
            pass
    result=fetch(path,payload)
    if path=="/api/operator/stop" and result[0]==202 and late is None:
        try:
            start_goal(run,"/navigate_to_pose",lambda _: (_ for _ in ()).throw(AssertionError("late ROS send")))
        except RuntimeError as error:
            if "STOP is latched" not in str(error):
                raise
            late={"denied":True,"reason":str(error),"monotonic":monotonic()}
            (run/"control/late_submit_probe.json").write_text(json.dumps(late)+"\n",encoding="utf-8")
        else:
            raise RuntimeError("STOP allowed late dispatch")
    return result


stop_submission.start_goal=admitted
probe.fetch=traced_fetch
deadline=monotonic()+20
while monotonic()<deadline:
    try:
        state=motion(run,{"op":"state","run_id":run.name})
        if state.get("ready") and state.get("restful") and not state.get("owner"):
            break
    except OSError:
        pass
    sleep(.1)
else:
    sys.exit("Live arbiter did not confirm a resting admission window")
sys.exit(probe.main())
