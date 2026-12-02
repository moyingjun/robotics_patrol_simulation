"""Admit W2.60's original Action through the common motion lease."""
import os
from pathlib import Path
import runpy
import sys
from time import monotonic,sleep
from rclpy.action import ActionClient

from runtime import PROJECT
from gateway import motion
from stop_submission import start_goal,update_goal

run=Path(os.environ["CLOSEOUT_FORMAL_RUN"])
source=PROJECT/"artifacts/w2_60_patrol_manager/src/w260_patrol_node.py"
send=ActionClient.send_goal_async


def guarded_send(client,goal,**kwargs):
    if client._action_name.lstrip("/")!="navigate_to_pose":
        return send(client,goal,**kwargs)
    from unique_identifier_msgs.msg import UUID

    def dispatch(uid):
        reply=motion(run,{"op":"nav_arm","run_id":run.name,"uuid":uid.hex,"action":"/navigate_to_pose",
                          "mode":os.environ.get("CLOSEOUT_MOTION_MODE","AUTO_PATROL")})
        if not reply.get("ok"):
            raise RuntimeError("formal Nav2 lease denied: "+str(reply))
        return send(client,goal,goal_uuid=UUID(uuid=list(uid.bytes)),**kwargs)

    deadline=monotonic()+10
    while monotonic()<deadline:
        state=motion(run,{"op":"state","run_id":run.name})
        if state["ready"] and state["restful"] and not state["owner"]:
            break
        sleep(.05)
    else:
        raise RuntimeError("formal action did not obtain a resting motion lease")
    record,future=start_goal(run,"/navigate_to_pose",dispatch)

    def accepted(response):
        handle=response.result()
        update_goal(record,"ACCEPTED" if handle.accepted else "REJECTED")
        if handle.accepted:
            handle.get_result_async().add_done_callback(lambda _:update_goal(record,"FINISHED"))

    future.add_done_callback(accepted)
    return future


deadline=monotonic()+25
for _ in iter(int,1):
    try:
        if motion(run,{"op":"state","run_id":run.name}).get("ready"):
            break
    except OSError:
        pass
    if monotonic()>=deadline:
        raise SystemExit("Common motion arbiter did not open")
    sleep(.1)
ActionClient.send_goal_async=guarded_send
sys.path.insert(0,str(source.parent))
sys.argv[0]=str(source)
runpy.run_path(str(source),run_name="__main__")
