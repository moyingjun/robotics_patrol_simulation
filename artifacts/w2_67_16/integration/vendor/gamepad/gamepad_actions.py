"""Map a Gamepad X edge to the existing operator cancellation path."""


def cancel_navigation(bench):
    if bench.stop_latched():
        return {"ok": False, "error": "STOP 已锁存"}
    if bench.operator_state().get("phase") != "navigating":
        return {"ok": True, "accepted": False}
    try:
        return bench.operator.call({"op": "pause", "run_id": bench.run.name}, timeout=0.8)
    except (OSError, ValueError) as error:
        return {"ok": False, "error": str(error)}
