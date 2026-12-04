"""C5 host hooks for USB status and HTTP session keepalive."""

import json
from time import monotonic

from joy_bridge import STATUS_FILE

STATUS_MAX_AGE = 0.20
HOST_INPUT_GAP = 0.35


def read_usb_status(run):
    try:
        state = json.loads((run / STATUS_FILE).read_text(encoding="utf-8"))
        written = state["written_mono"]
        if (state.get("run_id") != run.name or type(written) not in (int, float)
                or not 0 <= monotonic() - written < STATUS_MAX_AGE):
            return {"connected": False, "deadman": False}
        return state
    except (OSError, ValueError, TypeError, KeyError):
        return {"connected": False, "deadman": False}


def usb_heartbeat(bench, sid):
    """Refresh only the host session. The arbiter reads fresh ROS intent itself."""
    if not isinstance(sid, str) or not sid:
        return {"ok": False, "error": "无效的 USB 会话"}
    session = bench._session(sid)
    if not session or session["source"] != "ros_joy":
        return {"ok": False, "error": "USB 驾驶会话已释放"}
    with session["lock"]:
        if bench._session(sid) is not session:
            return {"ok": False, "error": "USB 驾驶会话已释放"}
        if bench.mode != "TELEOP" or bench.stop_latched():
            return {"ok": False, "error": "USB 驾驶权限已撤销"}
        if monotonic() - session["last"] >= HOST_INPUT_GAP:
            return {"ok": False, "error": "USB 驾驶会话已超时"}
        status = read_usb_status(bench.run)
        if status.get("connected") is not True or status.get("deadman") is not True:
            return {"ok": False, "error": "USB Deadman 已松开或手柄已断开"}
        motion = bench._motion_call({"op": "state", "run_id": bench.run.name}, timeout=0.12)
        if (motion.get("ok") is not True or motion.get("owner") != "TELEOP"
                or motion.get("mode_gate") != "TELEOP" or motion.get("gamepad_ready") is not True
                or motion.get("lease_client") != "ros_joy/" + session["client"]):
            return {"ok": False, "error": "USB 仲裁租约已失效"}
        with bench.lock:
            now = monotonic()
            if (bench.sessions.get(sid) is not session or bench.stop_latched()
                    or bench.mode != "TELEOP" or now - session["last"] >= HOST_INPUT_GAP):
                return {"ok": False, "error": "USB 驾驶权限已撤销或超时"}
            session["last"] = now
    return {"ok": True}
