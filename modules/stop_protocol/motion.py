"""Run-scoped motion authorization for an adapter to the frozen W2.66 chain."""

from dataclasses import dataclass
from enum import Enum
from math import isfinite
from threading import RLock
from time import monotonic
from uuid import uuid4


class Denied(RuntimeError):
    pass


class Owner(str, Enum):
    NAV2 = "NAV2"
    AUTO_PATROL = "AUTO_PATROL"
    TELEOP = "TELEOP"


@dataclass(frozen=True)
class Run:
    port: int
    run_id: str


@dataclass(frozen=True)
class Topology:
    arbiter_publishers: frozenset[str]
    smoother_inputs: frozenset[str]
    smoother_publishers: frozenset[str]
    collision_inputs: frozenset[str]
    cmd_publishers: frozenset[str]

    def verified(self):
        return (self.arbiter_publishers == {"w266_motion_arbiter"}
                and self.smoother_inputs == {"/cmd_vel_arbitrated"}
                and self.smoother_publishers == {"velocity_smoother"}
                and self.collision_inputs == {"/cmd_vel_smoothed"}
                and self.cmd_publishers == {"collision_monitor"})


@dataclass(frozen=True)
class Live:
    run: Run
    map_id: str
    at: float
    ready: bool
    holds_stack_lock: bool
    peer_has_motion: bool
    topology: Topology
    active_goals: frozenset[str]
    restful: bool
    stop_latched: bool = False


@dataclass(frozen=True)
class Lease:
    run: Run
    owner: Owner
    client: str
    token: str
    goals: frozenset[str]
    map_id: str | None


@dataclass(frozen=True)
class Brake:
    run: Run
    ticket: str
    goals: frozenset[str]
    at: float
    stop: bool


@dataclass(frozen=True)
class Rest:
    run: Run
    ticket: str
    at: float
    action_results: tuple[tuple[str, int], ...]
    no_active_goals: bool
    cmd_zero: bool
    odom_zero: bool
    gazebo_static: bool


class MotionArbiter:
    """Serialize owners and leave physical confirmation to the evidence adapter."""

    ZERO = (0.0, 0.0)
    TELEOP_LEASE_S = 0.50
    INPUT_TIMEOUT_S = 0.25
    LIVE_TIMEOUT_S = 0.50
    MAX_LINEAR = 0.30
    MAX_ANGULAR = 1.20

    def __init__(self, clock=monotonic):
        self._clock = clock
        self._lock = RLock()
        self._live = None
        self._lease = None
        self._brake = None
        self._stop_confirmed = False
        self._generation = 0
        self._last_seq = -1
        self._input_at = float("-inf")
        self._lease_until = float("-inf")
        self._twist = self.ZERO

    def _usable(self, frame, now):
        return (frame is not None and 0 <= now - frame.at <= self.LIVE_TIMEOUT_S
                and frame.ready is True and frame.holds_stack_lock is True
                and frame.peer_has_motion is False and frame.topology.verified()
                and frame.stop_latched is False)

    def observe(self, frame):
        with self._lock:
            now = self._clock()
            if not isfinite(frame.at) or frame.at > now or (self._live and frame.at <= self._live.at):
                raise Denied("stale or out-of-order live observation")
            if self._live and (frame.run, frame.map_id) != (self._live.run, self._live.map_id):
                self._generation += 1
            self._live = frame
            if self._lease:
                if (frame.run != self._lease.run or not self._usable(frame, now)
                        or (self._lease.map_id and frame.map_id != self._lease.map_id)
                        or frame.active_goals - self._lease.goals):
                    self._begin_brake(self._lease.run, True)
            elif frame.stop_latched and self._brake is None:
                self._begin_brake(frame.run, True)

    def generation(self):
        with self._lock:
            return self._generation

    def claim(self, run, owner, client, *, map_id=None, goals=frozenset(), generation=None):
        with self._lock:
            now = self._clock()
            self._expire(now)
            f = self._live
            if not isinstance(owner, Owner) or not isinstance(client, str) or not client:
                raise Denied("invalid owner or client")
            if owner is Owner.AUTO_PATROL and run.port != 8808:
                raise Denied("AUTO_PATROL belongs to 8808")
            if owner in {Owner.NAV2, Owner.TELEOP} and run.port != 8848:
                raise Denied("NAV2 and TELEOP belong to 8848")
            if owner is Owner.NAV2 and (len(goals) != 1 or not map_id):
                raise Denied("NAV2 needs one reserved Action UUID and a map revision")
            if owner is Owner.TELEOP and goals:
                raise Denied("TELEOP cannot own an Action")
            if (self._lease or self._brake or not self._usable(f, now) or f.run != run
                    or (generation is not None and generation != self._generation)
                    or (map_id is not None and f.map_id != map_id)
                    or f.active_goals or f.restful is not True):
                raise Denied("live stack, exclusive ownership and standstill must be verified")
            self._lease = Lease(run, owner, client, uuid4().hex, frozenset(goals), map_id)
            self._last_seq = -1
            self._input_at, self._lease_until = now, now + self.TELEOP_LEASE_S
            return self._lease

    def command(self, lease, seq, vx, wz, deadman):
        with self._lock:
            now = self._clock()
            self._expire(now)
            if self._lease is None or self._lease != lease or lease.owner is not Owner.TELEOP:
                raise Denied("inactive teleop lease")
            if type(seq) is not int or seq <= self._last_seq:
                raise Denied("out-of-order input")
            if (type(deadman) is not bool or type(vx) not in (int, float) or type(wz) not in (int, float)
                    or not -self.MAX_LINEAR <= vx <= self.MAX_LINEAR
                    or not -self.MAX_ANGULAR <= wz <= self.MAX_ANGULAR):
                self._begin_brake(lease.run, False)
                raise Denied("malformed movement input")
            self._last_seq = seq
            self._input_at, self._lease_until = now, now + self.TELEOP_LEASE_S
            self._twist = (vx, wz) if deadman else self.ZERO
            return self._twist

    def _begin_brake(self, run, stop):
        if self._brake:
            if self._brake.run != run:
                raise Denied("brake belongs to another run")
            if not stop or self._brake.stop:
                return self._brake
            goals = self._brake.goals
        else:
            goals = self._lease.goals if self._lease else frozenset()
        if self._live and self._live.run == run:
            goals |= self._live.active_goals
        self._lease = None
        self._twist = self.ZERO
        self._stop_confirmed = False
        self._generation += 1
        self._brake = Brake(run, uuid4().hex, goals, self._clock(), stop)
        return self._brake

    def _expire(self, now):
        lease = self._lease
        if lease and not self._usable(self._live, now):
            self._begin_brake(lease.run, True)
        elif lease and lease.owner is Owner.TELEOP:
            if now >= self._lease_until or now - self._input_at >= self.INPUT_TIMEOUT_S:
                self._begin_brake(lease.run, False)

    def output(self, nav_twist=ZERO):
        """The transport should call this on every output tick and on release."""
        with self._lock:
            self._expire(self._clock())
            if not self._lease:
                return self.ZERO
            if self._lease.owner is Owner.TELEOP:
                return self._twist
            if self._live.active_goals and self._live.active_goals <= self._lease.goals:
                if (len(nav_twist) == 2 and all(type(v) in (int, float) and isfinite(v) for v in nav_twist)):
                    return tuple(nav_twist)
            return self.ZERO

    def release(self, lease):
        with self._lock:
            if self._lease is None or self._lease != lease:
                raise Denied("inactive lease")
            return self._begin_brake(lease.run, False)

    def stop(self, run):
        with self._lock:
            current = self._brake or self._lease or self._live
            if current is None or current.run != run:
                raise Denied("STOP run does not match")
            return self._begin_brake(run, True)

    def settle(self, proof):
        with self._lock:
            brake = self._brake
            now = self._clock()
            results = dict(proof.action_results)
            allowed_status = {5} if brake and brake.stop else {4, 5, 6}
            if (brake is None or (proof.run, proof.ticket) != (brake.run, brake.ticket)
                    or not brake.at <= proof.at <= now or now - proof.at > self.LIVE_TIMEOUT_S
                    or len(results) != len(proof.action_results)
                    or any(results.get(goal) not in allowed_status for goal in brake.goals)
                    or proof.no_active_goals is not True
                    or proof.cmd_zero is not True or proof.odom_zero is not True or proof.gazebo_static is not True):
                raise Denied("same-run terminal, velocity and Gazebo evidence required")
            if brake.stop:
                self._stop_confirmed = True
            else:
                self._brake = None
            return brake

    def reset(self, run):
        with self._lock:
            f, brake = self._live, self._brake
            if (brake is None or brake.run != run or not self._stop_confirmed
                    or not self._usable(f, self._clock()) or f.run != run
                    or f.at <= brake.at or f.active_goals or f.restful is not True):
                raise Denied("verified STOP and a new ready, stationary observation required")
            self._stop_confirmed = False
            self._brake = None

    def state(self):
        with self._lock:
            now = self._clock()
            self._expire(now)
            label = "IDLE"
            if self._brake:
                label = "STOPPED" if self._stop_confirmed else "STOPPING"
            elif self._lease:
                label = self._lease.owner.value
            return {"state": label, "owner": self._lease.owner.value if self._lease else None,
                    "brake": self._brake,
                    "ready": self._usable(self._live, now) and self._brake is None,
                    "lease_remaining_s": max(0.0, self._lease_until - now)
                    if self._lease and self._lease.owner is Owner.TELEOP else 0.0}
