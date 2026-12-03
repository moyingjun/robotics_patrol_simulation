"""Recover the known SLAM configure-response race without touching an active node."""
from time import monotonic
import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState

rclpy.init()
node=rclpy.create_node("w267_slam_activation_guard")
state=node.create_client(GetState,"/slam_toolbox/get_state")
change=node.create_client(ChangeState,"/slam_toolbox/change_state")
deadline=monotonic()+35
first=None
attempted=False
try:
    while monotonic()<deadline:
        if not state.wait_for_service(timeout_sec=.5):
            continue
        f=state.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node,f,timeout_sec=1)
        if not f.done():
            continue
        current=f.result().current_state.id
        if current==State.PRIMARY_STATE_ACTIVE:
            print(f"{monotonic():.6f} slam_toolbox active",flush=True)
            break
        if current!=State.PRIMARY_STATE_INACTIVE:
            first=None
        else:
            first=monotonic() if first is None else first
            if monotonic()-first>=3 and not attempted and change.service_is_ready():
                attempted=True
                request=ChangeState.Request()
                request.transition.id=Transition.TRANSITION_ACTIVATE
                print(f"{monotonic():.6f} activating stable inactive slam_toolbox",flush=True)
                f=change.call_async(request)
                rclpy.spin_until_future_complete(node,f,timeout_sec=3)
        rclpy.spin_once(node,timeout_sec=.25)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
