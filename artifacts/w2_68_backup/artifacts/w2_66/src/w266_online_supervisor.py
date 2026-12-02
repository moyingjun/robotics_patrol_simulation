#!/usr/bin/env python3
"""W2.66 online supervisor: map/TF/SLAM health state machine.

The decision core is pure.  ``--input`` evaluates a recorded state snapshot;
``--live`` is the W2.66-A4 adapter and is not executed by the A3 static gate.

Rules frozen in ``W2.66_ARCHITECTURE_FREEZE.md`` §6.4:

* ``/map`` older than 12 s -> ``DEGRADED``: reject new goals, keep the stale
  map visible and marked stale.
* ``/map`` older than 30 s, SLAM lost, or TF broken -> ``FAULT``: cancel the
  active goal, command zero speed through the normal safety chain, and hold
  the stack for the operator.
* ``DEGRADED`` is also latched for navigation: a fresh ``/map`` alone never
  re-opens navigation.  The operator must call
  :meth:`Supervisor.acknowledge`; the next fresh evaluation then returns
  ``OK``.  This closes the audit finding that map recovery silently reopened
  the navigation path.
* ``FAULT`` is latched.  There is **no automatic restart**.
* ``reset(operator=True)`` does **not** open navigation.  It clears the FAULT
  latch into ``RESET_PENDING``; only a subsequent full healthy evaluation
  (SLAM active, TF healthy, fresh unique-owner map) returns ``OK``.  If the
  fault condition persists, the state stays ``RESET_PENDING`` and navigation
  remains closed.
* SLAM disappearance is reported as ``FAULT`` on the first observation.  The
  live adapter's sampling interval is capped at ``SLAM_FAULT_DEADLINE_S``
  (2 s) so the frozen §6.4 deadline is enforceable, not just aspirational.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

SCHEMA = "w266-online-supervisor/1"
DEGRADED_AFTER_S = 12.0
FAULT_AFTER_S = 30.0
SLAM_FAULT_DEADLINE_S = 2.0
DEFAULT_LIVE_INTERVAL_S = 1.0
SLAM_NODE_BASENAME = "slam_toolbox"
NAV2_LIFECYCLE_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
    "docking_server",
)

# A4 P0: an operator FAULT reset may only return OK when every one of these
# checks passes.  The list is deliberately explicit so evidence can name each
# failed check and the state remains FAULT, not a permissive RESET_PENDING.
RESET_CHECK_IDS = (
    "slam_node_alive",
    "slam_lifecycle_active",
    "map_received_valid",
    "map_publisher_unique",
    "map_fresh_12s",
    "tf_map_odom_base_footprint",
    "nav2_all_lifecycle_active",
    "navigate_to_pose_available",
    "chassis_zero_speed",
    "no_active_goal",
)


@dataclass
class SupervisorInput:
    now_s: float
    last_map_s: float | None = None
    map_received: bool = False
    map_width: int = 0
    map_height: int = 0
    map_resolution: float = 0.0
    map_publishers: int = 0
    map_publisher_nodes: list[str] = field(default_factory=list)
    slam_alive: bool = True
    slam_state: str | None = "active"
    tf_ok: bool = True
    active_goal: bool = False
    nav2_lifecycle: dict[str, str] = field(default_factory=dict)
    navigate_to_pose_available: bool = False
    zero_speed_verified: bool = False
    cmd_vel_nonzero_recent: bool = False


@dataclass
class ResetCheck:
    id: str
    ok: bool
    detail: str

    def to_dict(self) -> dict[str, Any]:
        return {"id": self.id, "ok": self.ok, "detail": self.detail}


@dataclass
class ResetGateResult:
    checks: list[ResetCheck]
    failed: list[str]

    @property
    def ok(self) -> bool:
        return not self.failed

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "failed": self.failed,
            "checks": [check.to_dict() for check in self.checks],
        }


@dataclass
class SupervisorDecision:
    state: str
    reason: str
    actions: list[str]
    map_age_s: float | None
    latched: bool
    navigation_open: bool = False
    restart_requested: bool = False
    restart_attempts: int = 0
    generated_utc: str = ""
    notes: list[str] = field(default_factory=list)
    reset_gate: ResetGateResult | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA,
            "state": self.state,
            "reason": self.reason,
            "actions": self.actions,
            "map_age_s": self.map_age_s,
            "latched": self.latched,
            "navigation_open": self.navigation_open,
            "restart_requested": self.restart_requested,
            "restart_attempts": self.restart_attempts,
            "generated_utc": self.generated_utc or datetime.now(timezone.utc).isoformat(),
            "notes": self.notes,
            "reset_gate": self.reset_gate.to_dict() if self.reset_gate else None,
        }


def _node_basename(name: str) -> str:
    return (name or "").strip().rstrip("/").rsplit("/", 1)[-1]


def _map_age(inp: SupervisorInput) -> float | None:
    if inp.last_map_s is None:
        return None
    age = float(inp.now_s) - float(inp.last_map_s)
    return max(0.0, age)


def _fault_reason(inp: SupervisorInput, age: float | None) -> str | None:
    if not inp.slam_alive:
        return "slam_process_lost"
    if (inp.slam_state or "").lower() != "active":
        return f"slam_state={inp.slam_state!r}"
    if not inp.tf_ok:
        return "tf_chain_lost"
    if inp.map_publishers != 1:
        return f"map_publishers={inp.map_publishers}"
    publishers = [_node_basename(name) for name in inp.map_publisher_nodes]
    if publishers != [SLAM_NODE_BASENAME]:
        return f"map_publisher={publishers!r}"
    if not inp.map_received or age is None:
        return "no_map"
    if (
        not isinstance(inp.map_width, int)
        or not isinstance(inp.map_height, int)
        or inp.map_width <= 0
        or inp.map_height <= 0
        or not math.isfinite(inp.map_resolution)
        or inp.map_resolution <= 0
    ):
        return "invalid_map"
    if age >= FAULT_AFTER_S:
        return f"map_stale_{FAULT_AFTER_S:.0f}s"
    return None


def evaluate_reset_gate(inp: SupervisorInput) -> ResetGateResult:
    """A4 P0: ten independent checks before a FAULT reset may return OK.

    Any failed check leaves the caller in FAULT.  The gate is pure so the live
    adapter and the unit tests use exactly the same rules.
    """
    age = _map_age(inp)
    checks: list[ResetCheck] = []

    def add(check_id: str, ok: bool, detail: str) -> None:
        checks.append(ResetCheck(check_id, bool(ok), detail))

    add("slam_node_alive", inp.slam_alive, f"slam_alive={inp.slam_alive}")
    state = (inp.slam_state or "").lower()
    add("slam_lifecycle_active", state == "active", f"slam_state={inp.slam_state!r}")

    map_valid = (
        inp.map_received
        and isinstance(inp.map_width, int)
        and isinstance(inp.map_height, int)
        and inp.map_width > 0
        and inp.map_height > 0
        and math.isfinite(inp.map_resolution)
        and inp.map_resolution > 0
    )
    add(
        "map_received_valid",
        map_valid,
        f"received={inp.map_received}, {inp.map_width}x{inp.map_height}, "
        f"resolution={inp.map_resolution}",
    )

    publishers = [_node_basename(name) for name in inp.map_publisher_nodes]
    unique_owner = inp.map_publishers == 1 and publishers == [SLAM_NODE_BASENAME]
    add(
        "map_publisher_unique",
        unique_owner,
        f"publishers={inp.map_publishers}, nodes={publishers}",
    )

    fresh = age is not None and age < DEGRADED_AFTER_S
    add("map_fresh_12s", fresh, f"map_age_s={age}")

    add("tf_map_odom_base_footprint", inp.tf_ok, f"tf_ok={inp.tf_ok}")

    nav2_state = {
        name: (inp.nav2_lifecycle.get(name) or "MISSING")
        for name in NAV2_LIFECYCLE_NODES
    }
    inactive = [name for name, value in nav2_state.items() if value.lower() != "active"]
    add(
        "nav2_all_lifecycle_active",
        not inactive,
        f"active={len(NAV2_LIFECYCLE_NODES) - len(inactive)}/{len(NAV2_LIFECYCLE_NODES)}, "
        f"inactive={inactive}",
    )

    add(
        "navigate_to_pose_available",
        inp.navigate_to_pose_available,
        f"action_server={inp.navigate_to_pose_available}",
    )

    zero_speed = inp.zero_speed_verified and not inp.cmd_vel_nonzero_recent
    add(
        "chassis_zero_speed",
        zero_speed,
        f"zero_speed_verified={inp.zero_speed_verified}, "
        f"cmd_vel_nonzero_recent={inp.cmd_vel_nonzero_recent}",
    )

    add("no_active_goal", not inp.active_goal, f"active_goal={inp.active_goal}")

    failed = [check.id for check in checks if not check.ok]
    return ResetGateResult(checks=checks, failed=failed)


def _decision(
    state: str,
    reason: str,
    age: float | None,
    latched: bool,
    notes: list[str] | None = None,
) -> SupervisorDecision:
    if state == "FAULT":
        actions = ["cancel_active_goals", "zero_speed_via_safety_chain", "hold_stack"]
    elif state == "DEGRADED":
        actions = ["reject_new_goals", "mark_map_stale"]
        if latched:
            actions.append("operator_ack_required")
    elif state == "RESET_PENDING":
        actions = ["hold_navigation", "recheck_health"]
    else:
        actions = []
    return SupervisorDecision(
        state=state,
        reason=reason,
        actions=actions,
        map_age_s=age,
        latched=latched,
        navigation_open=state == "OK",
        restart_requested=False,
        restart_attempts=0,
        generated_utc=datetime.now(timezone.utc).isoformat(),
        notes=list(notes or []),
    )


def evaluate_supervisor(
    inp: SupervisorInput,
    previous_state: str = "OK",
    last_fault_reason: str | None = None,
    degraded_hold: bool = False,
    reset_pending: bool = False,
) -> SupervisorDecision:
    age = _map_age(inp)
    if previous_state == "FAULT":
        return _decision(
            "FAULT",
            last_fault_reason or "latched_fault",
            age,
            True,
            ["FAULT is latched; only an operator reset clears it; no auto-restart"],
        )
    fault = _fault_reason(inp, age)
    pending = reset_pending or previous_state == "RESET_PENDING"
    if pending:
        if fault is not None:
            return _decision(
                "RESET_PENDING",
                f"reset_pending_{fault}",
                age,
                False,
                [
                    "operator reset cleared the FAULT latch, but the original "
                    "fault condition is still present; navigation stays closed"
                ],
            )
        if age is not None and age >= DEGRADED_AFTER_S:
            return _decision(
                "RESET_PENDING",
                "reset_pending_map_stale_12s",
                age,
                False,
                [
                    "operator reset must be followed by a fresh full health "
                    "check; navigation stays closed"
                ],
            )
        return _decision("OK", "healthy_after_reset", age, False)
    if fault is not None:
        if fault.startswith("map_stale_"):
            fault = f"map_stale_{FAULT_AFTER_S:.0f}s"
        return _decision("FAULT", fault, age, True)
    if age is not None and age >= DEGRADED_AFTER_S:
        return _decision(
            "DEGRADED", f"map_stale_{DEGRADED_AFTER_S:.0f}s", age, degraded_hold
        )
    if degraded_hold:
        return _decision(
            "DEGRADED",
            "degraded_awaiting_operator_ack",
            age,
            True,
            ["map is fresh but navigation stays closed until the operator acknowledges"],
        )
    return _decision("OK", "healthy", age, False)


def apply_ack_request(
    supervisor: "Supervisor", payload: Any
) -> tuple[bool, str]:
    """Validate and apply a DEGRADED acknowledgement without raising.

    A stale DEGRADED latch can coexist with a FAULT (the map can go stale, the
    operator can click acknowledge, and TF can be lost in between).  The live
    adapter must report that refusal instead of letting ``acknowledge()`` raise
    and terminate the supervisor loop.
    """
    explicit = (
        isinstance(payload, dict)
        and payload.get("operator") is True
        and payload.get("action") in (None, "ack_degraded")
    )
    if not explicit:
        return False, "operator=true and action=ack_degraded are required"
    if supervisor.state == "FAULT":
        return False, "FAULT is latched; DEGRADED acknowledge is invalid; use reset_fault"
    if supervisor.state != "DEGRADED" or not supervisor.degraded_latched:
        return False, "supervisor has no DEGRADED hold"
    try:
        supervisor.acknowledge(operator=True)
    except (PermissionError, RuntimeError) as exc:
        return False, str(exc)
    return True, "DEGRADED acknowledgement accepted; next fresh map rechecks health"


class Supervisor:
    """Latching supervisor; no automatic restart is ever requested."""

    def __init__(self) -> None:
        self.state = "OK"
        self.reason = "healthy"
        self.restart_attempts = 0
        self.reset_count = 0
        self.reset_denied_count = 0
        self.ack_count = 0
        self.degraded_latched = False
        self.reset_pending = False
        self._last_decision: SupervisorDecision | None = None

    def step(self, inp: SupervisorInput) -> SupervisorDecision:
        decision = evaluate_supervisor(
            inp,
            previous_state=self.state,
            last_fault_reason=self.reason if self.state == "FAULT" else None,
            degraded_hold=self.degraded_latched,
            reset_pending=self.reset_pending,
        )
        if decision.state == "DEGRADED":
            self.degraded_latched = True
        if decision.state == "RESET_PENDING":
            self.reset_pending = True
        elif decision.state == "OK":
            self.reset_pending = False
        self.state = decision.state
        self.reason = decision.reason
        self._last_decision = decision
        return decision

    def acknowledge(self, operator: bool = False) -> None:
        """Clear the DEGRADED navigation hold after an explicit operator action.

        The state intentionally remains ``DEGRADED`` until the next evaluation
        confirms a fresh map.  This prevents an acknowledgement from opening
        navigation on stale data.
        """
        if not operator:
            raise PermissionError(
                "DEGRADED acknowledgement requires an explicit operator action"
            )
        if self.state == "FAULT":
            raise RuntimeError("FAULT is latched; use reset(operator=True)")
        if not self.degraded_latched:
            raise RuntimeError("supervisor has no DEGRADED navigation hold")
        self.degraded_latched = False
        self.reason = "operator_acknowledged_pending_recheck"
        self.ack_count += 1

    def reset(self, operator: bool = False) -> None:
        """Clear the FAULT latch into RESET_PENDING; never directly to OK.

        Navigation stays closed until a subsequent full healthy evaluation.
        A DEGRADED hold is cleared with :meth:`acknowledge`, not this method.
        """
        if not operator:
            raise PermissionError("supervisor reset requires an explicit operator action")
        if self.state == "RESET_PENDING":
            raise RuntimeError("supervisor reset is already pending a health check")
        if self.state != "FAULT":
            raise RuntimeError(
                "supervisor reset is only valid in FAULT; DEGRADED uses acknowledge()"
            )
        self.state = "RESET_PENDING"
        self.reason = "operator_reset_pending_health_check"
        self.reset_pending = True
        self.degraded_latched = False
        self.reset_count += 1

    def request_reset(
        self, inp: SupervisorInput, operator: bool = False
    ) -> tuple[SupervisorDecision, ResetGateResult]:
        """A4 operator reset: stay FAULT unless all ten health checks pass.

        This is the only reset path used by the live adapter and the operator
        frontend.  ``reset()`` remains the A3.2 low-level latch transition; the
        live path never calls it directly.
        """
        if not operator:
            raise PermissionError("supervisor reset requires an explicit operator action")
        if self.state != "FAULT":
            raise RuntimeError("supervisor reset is only valid in FAULT")
        gate = evaluate_reset_gate(inp)
        age = _map_age(inp)
        if not gate.ok:
            self.reset_denied_count += 1
            reason = f"reset_denied_{gate.failed[0]}"
            decision = _decision(
                "FAULT",
                reason,
                age,
                True,
                [
                    "operator reset was refused: at least one required health check "
                    "still fails; navigation remains closed"
                ],
            )
            decision.reset_gate = gate
            self.reason = reason
            self._last_decision = decision
            return decision, gate
        self.state = "OK"
        self.reason = "operator_reset_health_gate_passed"
        self.reset_pending = False
        self.degraded_latched = False
        self.reset_count += 1
        decision = _decision(
            "OK",
            self.reason,
            age,
            False,
            ["all ten reset health checks passed; navigation may reopen"],
        )
        decision.reset_gate = gate
        self._last_decision = decision
        return decision, gate

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA,
            "state": self.state,
            "reason": self.reason,
            "navigation_open": self.state == "OK",
            "restart_attempts": self.restart_attempts,
            "reset_count": self.reset_count,
            "reset_denied_count": self.reset_denied_count,
            "ack_count": self.ack_count,
            "degraded_latched": self.degraded_latched,
            "reset_pending": self.reset_pending,
            "last": self._last_decision.to_dict() if self._last_decision else None,
        }


def exit_code_for_state(state: str) -> int:
    """CLI exit codes: 0 OK, 4 DEGRADED, 5 FAULT, 6 RESET_PENDING."""
    return {"OK": 0, "DEGRADED": 4, "RESET_PENDING": 6}.get(state, 5)


def validate_live_interval(interval_s: float) -> float:
    """Bound the live sampling interval by the frozen 2 s SLAM fault deadline."""
    value = float(interval_s)
    if not math.isfinite(value) or value <= 0.0 or value > SLAM_FAULT_DEADLINE_S:
        raise ValueError(
            f"live interval must be in (0, {SLAM_FAULT_DEADLINE_S:.1f}] s "
            "so SLAM loss is reported within the frozen 2 s deadline"
        )
    return value


def operator_ack_requested(path: str | Path) -> bool:
    """Return True only for an explicit operator acknowledgement file.

    The A4 console writes ``{"operator": true, "action": "ack_degraded"}`` to
    ``<run_dir>/control/ack_degraded.json``.  A missing, malformed or
    non-operator file never re-opens navigation.
    """
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    return isinstance(payload, dict) and payload.get("operator") is True


def read_json_file(path: str | Path) -> dict[str, Any] | None:
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return payload if isinstance(payload, dict) else None


def input_from_dict(raw: dict[str, Any]) -> SupervisorInput:
    if not isinstance(raw, dict):
        raise ValueError("supervisor input must be a JSON object")
    allowed = set(SupervisorInput.__dataclass_fields__)
    values = {key: raw[key] for key in raw if key in allowed}
    if "now_s" not in values:
        values["now_s"] = time.time()
    return SupervisorInput(**values)


def write_json(path: str | Path | None, payload: dict[str, Any]) -> None:
    text = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    if path is None:
        sys.stdout.write(text)
        return
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    temp.write_text(text, encoding="utf-8")
    os.replace(temp, target)


def _live_loop(run_dir: str, interval_s: float) -> int:  # pragma: no cover
    """W2.66-A4 adapter: sample map/TF/SLAM/Nav2/zero-speed and gate resets."""
    import collections
    import time as _time

    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    state = {"last_map_s": None, "received": False, "w": 0, "h": 0, "r": 0.0}
    odom_samples: collections.deque[tuple[float, float, float]] = collections.deque(maxlen=400)
    cmd_nonzero_times: collections.deque[float] = collections.deque(maxlen=100)
    goal_state = {"active": False, "last_s": None}
    lifecycle_cache: dict[str, str] = {}
    lifecycle_clients: dict[str, Any] = {}
    lifecycle_names = (SLAM_NODE_BASENAME,) + NAV2_LIFECYCLE_NODES
    lifecycle_index = {"i": 0}
    rclpy.init()
    node = Node("w266_online_supervisor")
    node.set_parameters([Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    TransformListener(buffer, node)

    def on_map(msg: Any) -> None:
        # Wall-clock receipt time makes a paused/frozen publisher visible even
        # when the simulation clock also stops advancing.
        state["last_map_s"] = _time.monotonic()
        state["received"] = True
        state["w"] = int(msg.info.width)
        state["h"] = int(msg.info.height)
        state["r"] = float(msg.info.resolution)

    def on_odom(msg: Any) -> None:
        linear = math.sqrt(msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2)
        angular = abs(msg.twist.twist.angular.z)
        odom_samples.append((_time.monotonic(), linear, angular))

    def on_cmd_vel(msg: Any) -> None:
        values = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        )
        if max(abs(float(value)) for value in values) > 1e-6:
            cmd_nonzero_times.append(_time.monotonic())

    def on_action_status(msg: Any) -> None:
        active = any(
            item.status in (
                GoalStatus.STATUS_ACCEPTED,
                GoalStatus.STATUS_EXECUTING,
                GoalStatus.STATUS_CANCELING,
            )
            for item in msg.status_list
        )
        goal_state["active"] = active
        goal_state["last_s"] = _time.monotonic()

    map_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(OccupancyGrid, "/map", on_map, map_qos)
    node.create_subscription(Odometry, "/odom", on_odom, 20)
    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 20)
    node.create_subscription(
        GoalStatusArray, "/navigate_to_pose/_action/status", on_action_status, 10
    )
    action_client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def lifecycle_state(name: str) -> str | None:
        client = lifecycle_clients.get(name)
        if client is None:
            client = node.create_client(GetState, f"/{name}/get_state")
            lifecycle_clients[name] = client
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=0.02):
            return None
        try:
            future = client.call_async(GetState.Request())
            deadline = _time.monotonic() + 0.3
            while _time.monotonic() < deadline and not future.done():
                rclpy.spin_once(node, timeout_sec=0.02)
            if not future.done() or future.result() is None:
                return None
            return str(future.result().current_state.label)
        except Exception:
            return None

    # The supervisor is launched after gate_nav2, so this query should succeed.
    initial_slam = lifecycle_state(SLAM_NODE_BASENAME)
    lifecycle_cache[SLAM_NODE_BASENAME] = initial_slam or "unavailable"
    # Discovery and the TF buffer are not instant.  A "not discovered yet"
    # sample must not latch a FAULT: wait for the bounded readiness window
    # (SLAM active, /map received, TF resolvable) before the first evaluation.
    ready_deadline = _time.monotonic() + 15.0
    while _time.monotonic() < ready_deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if initial_slam is None:
            initial_slam = lifecycle_state(SLAM_NODE_BASENAME)
            if initial_slam:
                lifecycle_cache[SLAM_NODE_BASENAME] = initial_slam
        if not state["received"] or node.count_publishers("/map") < 1:
            continue
        if (initial_slam or "").lower() != "active":
            continue
        try:
            if buffer.can_transform("base_footprint", "map", Time()):
                break
        except Exception:
            continue
    if initial_slam:
        lifecycle_cache[SLAM_NODE_BASENAME] = initial_slam
    supervisor = Supervisor()
    out = Path(run_dir)
    out.mkdir(parents=True, exist_ok=True)
    control = out / "control"
    control.mkdir(parents=True, exist_ok=True)
    ack_path = control / "ack_degraded.json"
    reset_path = control / "reset_fault.json"
    result_path = control / "operator_result.json"

    def current_zero_speed() -> tuple[bool, float, float]:
        now = _time.monotonic()
        while odom_samples and now - odom_samples[0][0] > 2.0:
            odom_samples.popleft()
        window = now - odom_samples[0][0] if odom_samples else 0.0
        linear_max = max((item[1] for item in odom_samples), default=float("nan"))
        angular_max = max((item[2] for item in odom_samples), default=float("nan"))
        cmd_recent = any(now - stamp <= 2.0 for stamp in cmd_nonzero_times)
        verified = (
            window >= 1.8
            and math.isfinite(linear_max)
            and linear_max < 0.01
            and math.isfinite(angular_max)
            and angular_max < 0.02
            and not cmd_recent
        )
        return verified, linear_max, angular_max

    def build_input() -> SupervisorInput:
        publishers = node.count_publishers("/map")
        infos = node.get_publishers_info_by_topic("/map")
        names = [
            (info.node_namespace.rstrip("/") if info.node_namespace else "")
            + "/"
            + info.node_name
            for info in infos
        ]
        node_names = node.get_node_names_and_namespaces()
        slam_present = any(
            _node_basename(name) == SLAM_NODE_BASENAME for name, _ in node_names
        )
        try:
            tf_ok = bool(buffer.can_transform("base_footprint", "map", Time()))
        except Exception:
            tf_ok = False
        zero_ok, _linear, _angular = current_zero_speed()
        return SupervisorInput(
            now_s=_time.monotonic(),
            last_map_s=state["last_map_s"],
            map_received=state["received"],
            map_width=state["w"],
            map_height=state["h"],
            map_resolution=state["r"],
            map_publishers=publishers,
            map_publisher_nodes=names,
            slam_alive=slam_present,
            slam_state=lifecycle_cache.get(SLAM_NODE_BASENAME, "unavailable"),
            tf_ok=tf_ok,
            active_goal=goal_state["active"],
            nav2_lifecycle={
                name: lifecycle_cache.get(name, "MISSING") for name in NAV2_LIFECYCLE_NODES
            },
            navigate_to_pose_available=bool(action_client.server_is_ready()),
            zero_speed_verified=zero_ok,
            cmd_vel_nonzero_recent=any(
                _time.monotonic() - stamp <= 2.0 for stamp in cmd_nonzero_times
            ),
        )

    def write_operator_result(
        action: str,
        request_id: str | None,
        decision: SupervisorDecision,
        gate: ResetGateResult | None = None,
        *,
        accepted: bool,
        detail: str,
    ) -> None:
        write_json(
            result_path,
            {
                "schema": "w266-operator-result/1",
                "action": action,
                "request_id": request_id,
                "operator": True,
                "accepted": accepted,
                "ok": bool(gate.ok) if gate is not None else accepted,
                "detail": detail,
                "state": decision.state,
                "reason": decision.reason,
                "navigation_open": decision.navigation_open,
                "reset_gate": gate.to_dict() if gate is not None else None,
                "generated_utc": decision.generated_utc,
            },
        )

    def consume_ack() -> None:
        payload = read_json_file(ack_path)
        if payload is None:
            return
        request_id = str(payload.get("request_id", "")) or None
        accepted, detail = apply_ack_request(supervisor, payload)
        decision = supervisor._last_decision or _decision(
            supervisor.state, supervisor.reason, None, supervisor.degraded_latched
        )
        write_operator_result(
            "ack_degraded",
            request_id,
            decision,
            accepted=accepted,
            detail=detail,
        )
        try:
            ack_path.unlink()
        except OSError:
            pass

    def consume_reset(inp: SupervisorInput) -> SupervisorDecision | None:
        payload = read_json_file(reset_path)
        if payload is None:
            return None
        request_id = str(payload.get("request_id", "")) or None
        explicit = (
            isinstance(payload, dict)
            and payload.get("operator") is True
            and payload.get("action") in (None, "reset_fault")
        )
        if not explicit:
            decision = _decision(
                supervisor.state,
                "operator_reset_rejected_missing_operator",
                _map_age(inp),
                supervisor.state == "FAULT",
            )
            write_operator_result(
                "reset_fault",
                request_id,
                decision,
                accepted=False,
                detail="operator=true and action=reset_fault are required",
            )
        elif supervisor.state != "FAULT":
            decision = supervisor._last_decision or _decision(
                supervisor.state, supervisor.reason, _map_age(inp), supervisor.state == "FAULT"
            )
            write_operator_result(
                "reset_fault",
                request_id,
                decision,
                accepted=False,
                detail=f"reset is only valid in FAULT, current state={supervisor.state}",
            )
        else:
            decision, gate = supervisor.request_reset(inp, operator=True)
            write_operator_result(
                "reset_fault",
                request_id,
                decision,
                gate,
                accepted=True,
                detail=(
                    "all ten health checks passed; navigation reopened"
                    if gate.ok
                    else "reset refused while a health check still fails; state remains FAULT"
                ),
            )
            if gate.ok:
                write_json(
                    out / "RESET_OK.json",
                    {"reason": decision.reason, "gate": gate.to_dict()},
                )
                try:
                    (out / "RESET_DENIED.json").unlink()
                except OSError:
                    pass
            else:
                write_json(
                    out / "RESET_DENIED.json",
                    {
                        "reason": decision.reason,
                        "gate": gate.to_dict(),
                        "navigation_open": False,
                    },
                )
        try:
            reset_path.unlink()
        except OSError:
            pass
        return decision

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=min(interval_s, 0.5))
            # Refresh one lifecycle service per loop; 11 services in ~1.1 s at
            # the default 1 s interval.  The cache is what the reset gate reads.
            name = lifecycle_names[lifecycle_index["i"] % len(lifecycle_names)]
            lifecycle_index["i"] += 1
            result = lifecycle_state(name)
            if result is not None:
                lifecycle_cache[name] = result
            inp = build_input()
            consume_ack()
            reset_decision = consume_reset(inp)
            decision = reset_decision if reset_decision is not None else supervisor.step(inp)

            ack_required_path = out / "ACK_REQUIRED.json"
            if decision.state == "DEGRADED" and supervisor.degraded_latched:
                write_json(
                    ack_required_path,
                    {
                        "reason": decision.reason,
                        "map_age_s": decision.map_age_s,
                        "action": "POST /api/operator/ack_degraded with operator=true",
                        "navigation_reopened": False,
                    },
                )
            else:
                try:
                    ack_required_path.unlink()
                except OSError:
                    pass

            zero_ok, linear_max, angular_max = current_zero_speed()
            payload = decision.to_dict()
            payload["telemetry"] = {
                "map_publishers": inp.map_publishers,
                "map_publisher_nodes": inp.map_publisher_nodes,
                "nav2_lifecycle": inp.nav2_lifecycle,
                "navigate_to_pose_available": inp.navigate_to_pose_available,
                "zero_speed_verified": zero_ok,
                "odom_linear_max": linear_max,
                "odom_angular_max": angular_max,
                "cmd_vel_nonzero_recent": inp.cmd_vel_nonzero_recent,
                "active_goal": inp.active_goal,
                "slam_state": inp.slam_state,
                "tf_ok": inp.tf_ok,
                "source": "rclpy_in_process",
            }
            write_json(out / "supervisor_state.json", payload)

            if decision.state == "FAULT":
                write_json(
                    out / "FAULT.json",
                    {
                        "reason": decision.reason,
                        "generated_utc": decision.generated_utc,
                        "actions": decision.actions,
                        "restart_requested": False,
                        "reset_denied_count": supervisor.reset_denied_count,
                    },
                )
            else:
                try:
                    (out / "FAULT.json").unlink()
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", default=None, help="recorded supervisor state JSON")
    parser.add_argument("--out", default=None)
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--run-dir", default=None)
    parser.add_argument("--interval", type=float, default=DEFAULT_LIVE_INTERVAL_S)
    args = parser.parse_args(argv)
    if args.live:
        if not args.run_dir:
            parser.error("--live requires --run-dir")
        try:
            interval = validate_live_interval(args.interval)
        except ValueError as exc:
            parser.error(str(exc))
        return _live_loop(args.run_dir, interval)
    if not args.input:
        parser.error("provide --input FILE or --live --run-dir DIR")
    raw = json.loads(Path(args.input).read_text(encoding="utf-8"))
    decision = evaluate_supervisor(input_from_dict(raw))
    write_json(args.out, decision.to_dict())
    return exit_code_for_state(decision.state)


if __name__ == "__main__":
    sys.exit(main())
