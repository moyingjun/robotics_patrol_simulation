"""Capture continuous independent sim-time Gazebo model positions and receive times."""
import json
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic


def terminate(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, terminate)
with Path(sys.argv[1]).open("x", buffering=1) as evidence:
    args = ["stdbuf", "-oL", "gz", "topic", "-e", "-t", "/world/default/dynamic_pose/info", "--json-output"]
    with subprocess.Popen(args, stdout=subprocess.PIPE, text=True, bufsize=1) as reader:
        depth, piece = 0, []
        try:
            for line in reader.stdout:
                # gz topic writes a JSON object (possibly pretty-printed) for each message.
                piece.append(line)
                depth += line.count("{") - line.count("}")
                if depth:
                    continue
                text, piece = "".join(piece).strip(), []
                if not text.startswith("{"):
                    continue
                msg = json.loads(text)
                stamp = msg.get("header", {}).get("stamp", {})
                for pose in msg.get("pose", []):
                    if pose.get("name") == "turtlebot3_waffle":
                        evidence.write(json.dumps({"monotonic": monotonic(), "stamp": stamp,
                                                   "xyz": pose.get("position", {}),
                                                   "q": pose.get("orientation", {})}) + "\n")
                        break
        except KeyboardInterrupt:
            pass
        finally:
            if reader.poll() is None:
                reader.terminate()
