"""Keep the frozen control loop while decoupling probe and evidence I/O."""
from collections import deque
from dataclasses import dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
from threading import Thread
from time import monotonic, perf_counter
import uuid

import runtime11
import arbiter as frozen
from guarded_motion import GuardedMotion
from motion import Denied, Topology

AGE_LIMIT = GuardedMotion.LIVE_TIMEOUT_S
assert AGE_LIMIT == .5
UNAVAILABLE = Topology(*([frozenset()] * 5))
TOPICS = ("/cmd_vel_nav", "/cmd_vel_arbitrated", "/cmd_vel_smoothed", "/cmd_vel")


@dataclass(frozen=True)
class Probe:
    version: int
    created: float
    complete: float
    topology: Topology
    holds_lock: bool


class MeasuredMotion(GuardedMotion):
    def __init__(self, adapter):
        super().__init__(monotonic)
        self.adapter = adapter
        self.version = 0
        self.frame_probe = None

    def observe(self, frame):
        with self._lock:
            if self._live is None or frame.at > self._live.at:
                self.version += 1
                self.frame_probe = self.adapter.probe_used
            return super().observe(frame)

    def _usable(self, frame, now):
        probe_age = now - self.frame_probe.created if self.frame_probe else None
        source_current = probe_age is not None and 0 <= probe_age <= AGE_LIMIT
        permitted = super()._usable(frame, now) and source_current
        if frame is not None:
            lease = self._lease
            self.adapter.evidence("snapshot_read", snapshot_created_at=frame.at,
                                  snapshot_read_at=now, snapshot_version=self.version,
                                  snapshot_age=now-frame.at, run_id=frame.run.run_id,
                                  lease_id=sha256(lease.token.encode()).hexdigest()[:16] if lease else None,
                                  mode=self.adapter.nav_mode if lease and lease.owner.value == "NAV2"
                                  else lease.owner.value if lease else None, accepted=permitted,
                                  probe_age_at_read=probe_age,
                                  reject_reason=("snapshot_expired" if now-frame.at > AGE_LIMIT else
                                                 "probe_expired" if not source_current else
                                                 "guard_inputs" if not permitted else None))
        return permitted


class AsyncMotionIO(frozen.MotionIO):
    def __init__(self, node, run):
        global instance
        instance = self
        self.rows = deque(maxlen=16384)
        self.dropped = 0
        self.last_tick = None
        self.last_mirror = None
        self.probe = None
        self.probe_used = None
        self.epoch = uuid.uuid4().hex
        super().__init__(node, run)
        self.engine = MeasuredMotion(self)
        self.teleop = frozen.TeleopGateway(self.engine)
        self.graph_node = frozen.rclpy.create_node("w26710r1_graph_observer", context=node.context)
        self.prober = Thread(target=self.poll_probes, name="admission-probes", daemon=True)
        self.writer = Thread(target=self.flush_evidence, name="snapshot-evidence", daemon=True)
        self.prober.start()
        self.writer.start()

    def evidence(self, event, **fields):
        if len(self.rows) == self.rows.maxlen:
            self.dropped += 1
        self.rows.append({"event": event, "monotonic": monotonic(), "producer_epoch": self.epoch, **fields})

    def event(self, event, **fields):
        self.evidence(event, **fields)

    def poll_probes(self):
        n = 0
        while not self.end.is_set():
            started = monotonic()
            try:
                pubs = {topic: frozenset(e.node_name for e in self.graph_node.get_publishers_info_by_topic(topic))
                        for topic in TOPICS}
                subs = {topic: {e.node_name for e in self.graph_node.get_subscriptions_info_by_topic(topic)}
                        for topic in TOPICS}
                topology = Topology(pubs[TOPICS[1]],
                                    frozenset(t for t, nodes in subs.items() if "velocity_smoother" in nodes),
                                    pubs[TOPICS[2]],
                                    frozenset(t for t, nodes in subs.items() if "collision_monitor" in nodes),
                                    pubs[TOPICS[3]])
                graph_done = monotonic()
                owner = super().owns_stack_lock()
                complete = monotonic()
                n += 1
                self.probe = Probe(n, started, complete, topology, owner)
                self.evidence("admission_probe", run_id=self.run.name, probe_version=n,
                              probe_created_at=started, probe_complete_at=complete,
                              graph_s=graph_done-started, ownership_s=complete-graph_done,
                              holds_stack_lock=owner, topology_verified=topology.verified(),
                              publishers={topic: sorted(nodes) for topic, nodes in pubs.items()},
                              subscriptions={topic: sorted(nodes) for topic, nodes in subs.items()})
            except Exception as exc:
                self.probe = None
                self.evidence("probe_error", exception=type(exc).__name__)
            self.end.wait(.05)

    def owns_stack_lock(self):
        probe = self.probe_used
        return bool(probe and probe.holds_lock and 0 <= monotonic() - probe.created <= AGE_LIMIT)

    def tick(self):
        # One immutable reference per tick. No graph calls or PID reads under the
        # frozen command/velocity lock. Each input retains its real sampling time.
        started = monotonic()
        probe = self.probe
        self.probe_used = probe
        self.topology = probe.topology if probe and 0 <= started-probe.created <= AGE_LIMIT else UNAVAILABLE
        self.topology_at = started
        wait_started = perf_counter()
        with self.guard:
            locked = perf_counter()
            # Keep the original topology hook from running on this thread.
            self.topology_at = monotonic()
            super().tick()
            frame = self.engine._live
            if frame is not None:
                self.last_mirror = {"snapshot_created_at": frame.at, "snapshot_version": self.engine.version,
                                    "run_id": frame.run.run_id, "producer_epoch": self.epoch,
                                    "generation": self.engine._generation, "probe_version": probe.version if probe else None,
                                    "probe_created_at": probe.created if probe else None,
                                    "probe_age": started-probe.created if probe else None}
        self.evidence("snapshot_tick", run_id=self.run.name,
                      snapshot_version=self.engine.version, tick_started_at=started,
                      tick_gap=started-self.last_tick if self.last_tick is not None else None,
                      guard_wait_s=locked-wait_started, producer_s=perf_counter()-locked)
        self.last_tick = started

    def update_topology(self, now):
        # Fail closed even if the timer was delayed acquiring its inherited lock.
        sample = self.probe_used
        if sample is None or now - sample.created > AGE_LIMIT:
            self.topology = UNAVAILABLE
        self.topology_at = now

    def command(self, data):
        if data.get("run_id") != self.run.name:
            self.evidence("command_denied", run_id=self.run.name, reason="run_mismatch")
            raise Denied("run mismatch")
        result = super().command(data)
        if data.get("op") == "state":
            result["snapshot"] = self.last_mirror
        return result

    def flush_evidence(self):
        path = self.run / "logs/snapshot-readings.jsonl"
        replica = self.run / "logs/last-snapshot.json"
        at = monotonic()
        with path.open("a", encoding="utf-8", buffering=256 * 1024) as stream:
            while not self.end.is_set() or self.rows:
                while self.rows:
                    stream.write(json.dumps(self.rows.popleft(), separators=(",", ":"))+"\n")
                stream.flush()
                now = monotonic()
                snapshot = self.last_mirror
                if snapshot and now-at >= .5:
                    temp = replica.with_suffix(".tmp")
                    with temp.open("w", encoding="utf-8") as copy:
                        json.dump({**snapshot, "audit_write_at": now, "dropped": self.dropped}, copy)
                    os.replace(temp, replica)
                    at = now
                self.end.wait(.12)


if __name__ == "__main__":
    instance = None
    frozen.MotionIO = AsyncMotionIO
    try:
        frozen.main()
    finally:
        if instance is not None:
            instance.end.set()
            instance.prober.join(timeout=.35)
            instance.writer.join(timeout=2)
