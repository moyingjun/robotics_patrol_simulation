"""Record real ROS and Gazebo data while Chrome exercises the keyboard page."""
import json
from pathlib import Path
import sys
from time import monotonic

import rclpy
from runtime import HERE
from ros_stop_all import RosStop

run=Path(sys.argv[1]).resolve()
target=Path(sys.argv[2])
finished=target.with_name(target.name.replace("-client.jsonl","-browser.json"))
rclpy.init()
node=rclpy.create_node("closeout_keyboard_observer")
try:
    with target.open("x",encoding="utf-8",buffering=1) as file:
        def emit(event,**data):
            file.write(json.dumps({"event":event,"monotonic":monotonic(),**data},allow_nan=False)+"\n")
        observer=RosStop(rclpy,node,run,emit)
        try:
            emit("capture_ready")
            deadline=monotonic()+85
            while monotonic()<deadline:
                observer.poll(monotonic()+0.05)
                if finished.is_file() and (run/"stop_verification.json").is_file():
                    break
            else:
                raise RuntimeError("keyboard browser/STOP evidence timed out")
            report=json.loads(finished.read_text(encoding="utf-8"))
            if not report.get("ok"):
                raise RuntimeError(report.get("error","browser test failed"))
        finally:
            observer.close()
finally:
    node.destroy_node()
    rclpy.try_shutdown()

