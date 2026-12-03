"""Read-only ROS 2 Jazzy telemetry for the C5 workbench."""
from collections import Counter, deque
from dataclasses import dataclass
from datetime import datetime, timezone
import json
from math import isfinite
from threading import Event, Lock, Thread
from time import monotonic, time_ns
from uuid import uuid4

from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rclpy.validate_full_topic_name import validate_full_topic_name
from rosidl_runtime_py.utilities import get_message
from tf2_py import BufferCore, TransformException

from telemetry_messages import (
    COLLISION, CONVERTERS, COSTMAP, GRID, ODOM, PATH, POSE, SCAN, STATUS, TF, TRANSITION,
    TWIST, TWIST_STAMPED, header, quaternion, stamp_ns, xyz, yaw,
)
from telemetry_messages import grid_cell_center, grid_world_to_cell  # Public API.

SCHEMA_VERSION = 1
POSE_KEY = "pose"
TF_WINDOW_S = 4
MAX_TF_CHILDREN = 128
TWIST_TYPES = (TWIST, TWIST_STAMPED)


@dataclass(frozen=True)
class Stream:
    kind: str
    topic: str | None
    message_types: tuple[str, ...]
    stale_after_s: float | None


# Only interfaces located in the deployed C5 graph/configuration or the
# separate SLAM Toolbox graph are bound by default.
DEFAULT_STREAMS = {
    "scan": Stream("scan", "/scan", (SCAN,), 1.5),
    "odom": Stream("odom", "/odom", (ODOM,), 1.5),
    "tf": Stream("tf", "/tf", (TF,), 1.5),
    "tf_static": Stream("tf_static", "/tf_static", (TF,), None),
    "global_path": Stream("global_path", "/w213a/executed_plan", (PATH,), 10.0),
    "local_trajectory": Stream("local_trajectory", "/optimal_trajectory", (PATH,), 1.5),
    "local_costmap": Stream("local_costmap", "/local_costmap/costmap", (GRID,), 4.0),
    "global_costmap": Stream("global_costmap", "/global_costmap/costmap", (GRID,), 6.0),
    "local_costmap_raw": Stream("local_costmap_raw", "/local_costmap/costmap_raw", (COSTMAP,), 4.0),
    "global_costmap_raw": Stream("global_costmap_raw", "/global_costmap/costmap_raw", (COSTMAP,), 6.0),
    "map": Stream("map", "/map", (GRID,), 20.0),
    "slam_status": Stream("slam_status", "/slam_toolbox/transition_event", (TRANSITION,), None),
    "slam_pose": Stream("slam_pose", "/pose", (POSE,), 15.0),
    "navigation_status": Stream("navigation_status", "/navigate_to_pose/_action/status", (STATUS,), None),
    "navigate_through_poses_status": Stream(
        "navigation_status", "/navigate_through_poses/_action/status", (STATUS,), None),
    "follow_waypoints_status": Stream(
        "navigation_status", "/follow_waypoints/_action/status", (STATUS,), None),
    "navigation_lifecycle": Stream(
        "navigation_lifecycle", "/bt_navigator/transition_event", (TRANSITION,), None),
    "safety_status": Stream("safety_status", "/collision_monitor_state", (COLLISION,), None),
    "safety_lifecycle": Stream(
        "safety_lifecycle", "/collision_monitor/transition_event", (TRANSITION,), None),
    "cmd_vel": Stream("motion", "/cmd_vel", TWIST_TYPES, 1.5),
    "cmd_vel_nav": Stream("motion", "/cmd_vel_nav", TWIST_TYPES, 1.5),
    "cmd_vel_smoothed": Stream("motion", "/cmd_vel_smoothed", TWIST_TYPES, 1.5),
    "cmd_vel_arbitrated": Stream("motion", "/cmd_vel_arbitrated", TWIST_TYPES, 1.5),
    "arbiter_status": Stream("arbiter_status", None, (), None),
}


class _ParameterEventSink:
    def publish(self, _message):
        pass


class _ReadOnlyNode(Node):
    def create_publisher(self, msg_type, topic, *args, **kwargs):
        # Jazzy Node creates its parameter-event publisher unconditionally.
        # This node has no network publisher, including for use_sim_time.
        if topic == "/parameter_events" and msg_type.__name__ == "ParameterEvent":
            return _ParameterEventSink()
        raise RuntimeError(f"telemetry node cannot publish {topic}")


@dataclass(frozen=True)
class _Binding:
    signature: tuple
    message_class: type
    subscription: object


@dataclass(frozen=True)
class _Sample:
    key: str
    binding: _Binding
    data: bytes
    received_ns: int
    received_mono: float


@dataclass(frozen=True)
class _Graph:
    reason: str
    publishers: tuple
    message_type: str | None = None
    qos: tuple | None = None


@dataclass(frozen=True)
class _Record:
    data: bytes
    received_mono: float
    sequence: int


class TelemetryCollector:
    """A dedicated ROS context and bounded event buffers per live run."""

    def __init__(self, *, domain_id=None, streams=None, map_frame="map", odom_frame="odom",
                 base_frame="base_link", event_capacity=128, ingress_capacity=32,
                 max_message_bytes=2_097_152, max_event_bytes=1_048_576, event_byte_capacity=8_388_608,
                 discovery_period_s=0.25):
        self._streams = {**DEFAULT_STREAMS, **(streams or {})}
        if POSE_KEY in self._streams:
            raise ValueError("pose is derived from odom and TF")
        for key, spec in self._streams.items():
            if spec.topic:
                validate_full_topic_name(spec.topic)
            if spec.stale_after_s is not None and (not isfinite(spec.stale_after_s) or spec.stale_after_s <= 0):
                raise ValueError(f"invalid freshness for {key}")
        if any(type(limit) is not int or limit < 1 for limit in (
            event_capacity, ingress_capacity, max_message_bytes, max_event_bytes, event_byte_capacity
        )):
            raise ValueError("buffer limits must be positive integers")
        if not isfinite(discovery_period_s) or discovery_period_s <= 0:
            raise ValueError("discovery period must be positive")
        if len({map_frame, odom_frame, base_frame}) != 3 or any(
            not frame or frame.startswith("/") for frame in (map_frame, odom_frame, base_frame)
        ):
            raise ValueError("map, odom and base frame IDs must be distinct and have no leading slash")
        self._options = (domain_id, (map_frame, odom_frame, base_frame), event_capacity,
                         ingress_capacity, max_message_bytes, max_event_bytes, event_byte_capacity,
                         discovery_period_s)
        self._lifecycle = Lock()
        self._session = None
        self._last_run_id = None
        self._last_cutoff = None

    def start(self, run_id):
        """Begin a run. Repeated start of the current healthy run is idempotent."""
        if not isinstance(run_id, str) or not run_id.strip() or len(run_id) > 256:
            raise ValueError("run_id must be a nonempty string of at most 256 characters")
        with self._lifecycle:
            old = self._session
            if old is not None and old.run_id == run_id and not old.stop.is_set():
                return
            self._session = None
            if old is not None:
                old.close()
            # A reused participant graph can replay the previous run's durable
            # data. After a run ID change, accept only publications after this
            # start boundary, using DDS source time rather than ROS sim time.
            if self._last_run_id not in (None, run_id):
                self._last_cutoff = time_ns()
            self._last_run_id = run_id
            self._session = _Session(run_id, self._last_cutoff, self._streams, *self._options)

    def latest_snapshot(self):
        """Return that run's most recent observation per stream and its health."""
        with self._lifecycle:
            session = self._session
            if session is not None:
                health, records = session.view()
            else:
                health, records = self._idle_health(), {}
        return {"schema_version": SCHEMA_VERSION, "run_id": health["run_id"], "source": "LIVE",
                "events": {key: json.loads(record.data) for key, record in records.items()},
                "health": health}

    def drain_events(self, max_items):
        """Remove at most max_items events in ascending sequence order."""
        if type(max_items) is not int or max_items < 0:
            raise ValueError("max_items must be a nonnegative integer")
        with self._lifecycle:
            records = self._session.drain(max_items) if self._session else []
        return [json.loads(record.data) for record in records]

    def health(self):
        """Return collector and per-stream status, without consuming events."""
        with self._lifecycle:
            return self._session.view()[0] if self._session else self._idle_health()

    def close(self):
        """Release the ROS context and all data for the run."""
        with self._lifecycle:
            if self._session is not None:
                session, self._session = self._session, None
                session.close()

    def _idle_health(self):
        return {"state": "IDLE", "run_id": None, "channels": {
            key: {"status": "NOT_AVAILABLE", "reason": "collector_idle", "topic": topic}
            for key, topic in [(POSE_KEY, self._streams["tf"].topic)] +
            [(key, spec.topic) for key, spec in self._streams.items()]
        }}


class _Session:
    def __init__(self, run_id, cutoff, streams, domain_id, frames, event_capacity,
                 ingress_capacity, max_message_bytes, max_event_bytes, event_byte_capacity,
                 discovery_period_s):
        self.run_id, self.cutoff, self.streams = run_id, cutoff, streams
        self.map_frame, self.odom_frame, self.base_frame = frames
        self.event_capacity, self.ingress_capacity = event_capacity, ingress_capacity
        self.max_message_bytes, self.max_event_bytes = max_message_bytes, max_event_bytes
        self.event_byte_capacity = event_byte_capacity
        self.discovery_period_s = discovery_period_s
        self.stop, self.ready = Event(), Event()
        self.ingress_lock, self.state_lock = Lock(), Lock()
        self.ingress = deque(maxlen=ingress_capacity)
        self.events, self.latest = deque(), {}
        self.event_bytes = self.sequence = 0
        self.ingress_counts, self.counts = Counter(), Counter()
        self.errors = {}
        self.graph, self.bindings = {}, {}
        self.failure = None
        self.tf = BufferCore(Duration(seconds=TF_WINDOW_S))
        self.tf_children, self.static_transforms = set(), {}
        self.odom_pending = deque(maxlen=96)
        self.highest_odom_stamp = self.last_pose_stamp = 0
        self.next_pose_check = 0.0
        self.pose_reason = "awaiting_timestamped_odom_and_tf"
        self.context = Context()
        self.node = self.executor = None
        self.threads = []
        try:
            self.context.init(args=[], domain_id=domain_id)
            self.node = _ReadOnlyNode(
                f"c6_telemetry_{uuid4().hex[:12]}", context=self.context, use_global_arguments=False,
                enable_rosout=False, start_parameter_services=False, enable_logger_service=False,
                parameter_overrides=[Parameter("start_type_description_service", value=False)],
            )
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            for name, target in (("convert", self._convert_loop), ("ros", self._ros_loop)):
                worker = Thread(target=self._run, args=(target,), name=f"c6-telemetry-{name}", daemon=True)
                worker.start()
                self.threads.append(worker)
        except BaseException:
            self.close()
            raise

    def close(self):
        self.stop.set()
        self.ready.set()
        for worker in self.threads:
            worker.join()
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()

    def _run(self, target):
        try:
            target()
        except Exception as error:
            with self.state_lock:
                self.failure = f"{type(error).__name__}: {error}"
            self.stop.set()
            self.ready.set()

    def _ros_loop(self):
        next_poll = 0.0
        while not self.stop.is_set():
            if monotonic() >= next_poll:
                for key, spec in self.streams.items():
                    self._discover(key, spec)
                next_poll = monotonic() + self.discovery_period_s
            self.executor.spin_once(timeout_sec=0.05)

    def _discover(self, key, spec):
        old = self.bindings.get(key)
        endpoints = self.node.get_publishers_info_by_topic(spec.topic) if spec.topic else []
        types = {ep.topic_type for ep in endpoints}
        names = tuple(sorted({
            ep.node_namespace.rstrip("/") + "/" + ep.node_name for ep in endpoints
        }))
        signature = None
        message_type = None
        qos = None
        if spec.topic is None:
            reason = "no_verified_topic"
        elif not types:
            reason = "no_publisher"
        elif len(types) > 1 or key == "map" and len(endpoints) > 1:
            reason = "ambiguous_publishers"
        else:
            message_type = next(iter(types))
            if message_type not in spec.message_types or message_type not in CONVERTERS:
                reason = "unsupported_message_type"
            else:
                durability = DurabilityPolicy.TRANSIENT_LOCAL if all(
                    ep.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for ep in endpoints
                ) else DurabilityPolicy.VOLATILE
                reliability = ReliabilityPolicy.RELIABLE if all(
                    ep.qos_profile.reliability == ReliabilityPolicy.RELIABLE for ep in endpoints
                ) else ReliabilityPolicy.BEST_EFFORT
                if key == "tf_static" and durability != DurabilityPolicy.TRANSIENT_LOCAL:
                    reason = "tf_static_requires_transient_local"
                else:
                    reason = "awaiting_sample"
                    qos = (reliability.name, durability.name)
                    signature = (message_type, reliability, durability)
        binding = old
        if old is not None and old.signature != signature:
            self.node.destroy_subscription(old.subscription)
            binding = None
        if signature is not None and binding is None:
            try:
                message_class = get_message(message_type)
            except (AttributeError, ImportError):
                reason = "message_support_not_installed"
            else:
                # Reference is set before the executor can dispatch the callback.
                binding_ref = []

                def callback(data, info):
                    self._enqueue(key, binding_ref[0], data, info)

                subscription = self.node.create_subscription(
                    message_class, spec.topic, callback,
                    QoSProfile(depth=8, reliability=signature[1], durability=signature[2]), raw=True,
                )
                binding = _Binding(signature, message_class, subscription)
                binding_ref.append(binding)
        graph = _Graph(reason, names, message_type, qos)
        with self.state_lock:
            if binding is not old:
                if binding is not None:
                    self.latest.pop(key, None)
                    self.errors.pop(key, None)
                self.bindings.pop(key, None)
                if binding is not None:
                    self.bindings[key] = binding
            self.graph[key] = graph

    def _enqueue(self, key, binding, data, info):
        # Only the ROS thread writes ingress_counts. It never waits for the worker.
        if len(data) > self.max_message_bytes:
            self.ingress_counts["oversize"] += 1
            return
        if self.cutoff is not None and (info.get("source_timestamp") or 0) < self.cutoff:
            self.ingress_counts["before_run_boundary"] += 1
            return
        received_ns, received_mono = time_ns(), monotonic()
        if not self.ingress_lock.acquire(blocking=False):
            self.ingress_counts["contention"] += 1
            return
        try:
            if len(self.ingress) == self.ingress_capacity:
                self.ingress_counts["capacity"] += 1
            self.ingress.append(_Sample(key, binding, data, received_ns, received_mono))
        finally:
            self.ingress_lock.release()
        self.ready.set()

    def _convert_loop(self):
        while not self.stop.is_set():
            self.ready.clear()
            with self.ingress_lock:
                sample = self.ingress.popleft() if self.ingress else None
            if sample is not None:
                self._convert(sample)
            now = monotonic()
            if self.odom_pending and now >= self.next_pose_check:
                self._update_pose(now)
                self.next_pose_check = now + 0.035
            if sample is None:
                self.ready.wait(timeout=0.05)

    def _convert(self, sample):
        key, binding = sample.key, sample.binding
        with self.state_lock:
            if self.bindings.get(key) is not binding:
                return
        message_type = binding.signature[0]
        try:
            message = deserialize_message(sample.data, binding.message_class)
            if key in ("tf", "tf_static") and message_type == TF:
                self._add_tf(message, static=key == "tf_static")
            if key == "odom" and message_type == ODOM:
                self._add_odom(message, sample)
            fields = header(message) if hasattr(message, "header") else {
                "frame_id": None, "stamp_ns": message.timestamp if message_type == TRANSITION else None,
            }
            self._emit(key, self.streams[key].kind, self.streams[key].topic, message_type, fields,
                       CONVERTERS[message_type](message), sample.received_ns, sample.received_mono, binding)
        except (ValueError, TypeError, OverflowError, RuntimeError, TransformException) as error:
            with self.state_lock:
                self.counts["conversion_errors"] += 1
                if self.bindings.get(key) is binding:
                    self.errors[key] = f"{type(error).__name__}: {error}"

    def _add_tf(self, message, *, static):
        for tf in message.transforms:
            child = tf.child_frame_id
            if not child or not tf.header.frame_id or max(len(child), len(tf.header.frame_id)) > 256:
                continue
            if child not in self.tf_children and len(self.tf_children) >= MAX_TF_CHILDREN:
                continue
            if static:
                self.tf.set_transform_static(tf, "ros_telemetry")
                self.static_transforms[child] = tf
            else:
                if stamp_ns(tf.header.stamp) <= 0:
                    continue
                self.tf.set_transform(tf, "ros_telemetry")
            self.tf_children.add(child)

    def _add_odom(self, message, sample):
        stamp = stamp_ns(message.header.stamp)
        if stamp <= 0 or message.header.frame_id != self.odom_frame:
            return
        if stamp < self.highest_odom_stamp - TF_WINDOW_S * 1_000_000_000:
            self.tf = BufferCore(Duration(seconds=TF_WINDOW_S))
            self.tf_children = set(self.static_transforms)
            for tf in self.static_transforms.values():
                self.tf.set_transform_static(tf, "ros_telemetry")
            self.odom_pending.clear()
            self.highest_odom_stamp = self.last_pose_stamp = 0
            with self.state_lock:
                self.latest.pop(POSE_KEY, None)
        self.highest_odom_stamp = max(stamp, self.highest_odom_stamp)
        self.odom_pending.append((stamp, sample.received_ns, sample.received_mono))

    def _update_pose(self, now):
        while self.odom_pending and now - self.odom_pending[0][2] > TF_WINDOW_S:
            self.odom_pending.popleft()
        try:
            # This is an upper bound only. Every emitted pose is looked up
            # again using its exact nonzero odometry timestamp.
            upper = self.tf.get_latest_common_time(self.map_frame, self.base_frame).nanoseconds
        except TransformException:
            self.pose_reason = "tf_chain_unavailable"
            return
        for stamp, received_ns, received_mono in reversed(self.odom_pending):
            if stamp <= self.last_pose_stamp or (upper and stamp > upper):
                continue
            at = Time(nanoseconds=stamp)
            try:
                self.tf.lookup_transform_core(self.map_frame, self.odom_frame, at)
                self.tf.lookup_transform_core(self.odom_frame, self.base_frame, at)
                result = self.tf.lookup_transform_core(self.map_frame, self.base_frame, at)
            except TransformException:
                self.pose_reason = "tf_unavailable_at_odom_stamp"
                continue
            self.last_pose_stamp = stamp
            rotation = result.transform.rotation
            self._emit(POSE_KEY, POSE_KEY, self.streams["tf"].topic, "tf2_derived",
                       {"frame_id": self.map_frame, "stamp_ns": stamp},
                       {"child_frame_id": self.base_frame, "position": xyz(result.transform.translation),
                        "orientation": quaternion(rotation), "yaw": yaw(rotation),
                        "odom_stamp_ns": stamp}, received_ns, received_mono)
            break

    def _emit(self, key, kind, topic, message_type, fields, payload, received_ns, received_mono, binding=None):
        sequence = self.sequence + 1  # Single conversion writer.
        seconds, nanoseconds = divmod(received_ns, 1_000_000_000)
        received = datetime.fromtimestamp(seconds, timezone.utc).replace(microsecond=nanoseconds // 1000)
        event = {"schema_version": SCHEMA_VERSION, "run_id": self.run_id, "source": "LIVE",
                 "kind": kind, "topic": topic, **fields, "received_timestamp": received.isoformat(),
                 "sequence": sequence, "payload": payload, "message_type": message_type}
        data = json.dumps(event, allow_nan=False, separators=(",", ":")).encode("utf-8")
        with self.state_lock:
            if binding is not None and self.bindings.get(key) is not binding:
                return
            if len(data) > min(self.max_event_bytes, self.event_byte_capacity):
                self.counts["oversize_event"] += 1
                self.errors[key] = "event_size_limit"
                return
            self.errors.pop(key, None)
            self.sequence = sequence
            record = _Record(data, received_mono, sequence)
            self.latest[key] = record
            while len(self.events) >= self.event_capacity or self.event_bytes + len(data) > self.event_byte_capacity:
                self.event_bytes -= len(self.events.popleft().data)
                self.counts["event_evictions"] += 1
            self.events.append(record)
            self.event_bytes += len(data)

    def drain(self, limit):
        with self.state_lock:
            records = [self.events.popleft() for _ in range(min(limit, len(self.events)))]
            self.event_bytes -= sum(len(record.data) for record in records)
            return records

    def view(self):
        with self.ingress_lock:
            ingress_depth = len(self.ingress)
        with self.state_lock:
            now = monotonic()
            channels = {}
            visible = {}
            for key, spec in self.streams.items():
                graph = self.graph.get(key, _Graph("discovering", ()))
                ttl = None if key == "map" and graph.publishers == ("/map_server",) else spec.stale_after_s
                record = self.latest.get(key)
                age = None if record is None else now - record.received_mono
                bound = key in self.bindings
                if self.failure:
                    status, reason = ("STALE" if record else "NOT_AVAILABLE"), "collector_failed"
                elif bound and record is not None:
                    status, reason = ("STALE", "sample_expired") if ttl is not None and age > ttl else ("OK", None)
                elif record is not None and graph.reason == "no_publisher":
                    status, reason = "STALE", "publisher_disconnected"
                else:
                    status, reason = "NOT_AVAILABLE", graph.reason
                if record is not None and status != "NOT_AVAILABLE":
                    visible[key] = record
                channels[key] = {
                    "topic": spec.topic, "status": status, "reason": reason, "message_type": graph.message_type,
                    "publishers": list(graph.publishers),
                    "qos": dict(zip(("reliability", "durability"), graph.qos)) if graph.qos else None,
                    "age_s": age, "stale_after_s": ttl, "last_sequence": record.sequence if record else None,
                    "last_error": self.errors.get(key),
                }
            record = self.latest.get(POSE_KEY)
            age = None if record is None else now - record.received_mono
            tf_fresh = all(channels[key]["status"] == "OK" for key in ("tf", "odom"))
            pose_ttl = 1.5
            status, reason = "NOT_AVAILABLE", self.pose_reason
            if record is not None:
                status, reason = ("OK", None) if tf_fresh and age <= pose_ttl else ("STALE", "pose_expired")
                visible[POSE_KEY] = record
            channels[POSE_KEY] = {"topic": self.streams["tf"].topic, "status": status,
                                  "reason": reason, "age_s": age, "stale_after_s": pose_ttl,
                                  "last_sequence": record.sequence if record else None,
                                  "last_error": self.errors.get(POSE_KEY)}
            return {
                "state": "FAILED" if self.failure else "RUNNING", "run_id": self.run_id,
                "node_name": self.node.get_name(), "domain_id": self.context.get_domain_id(), "error": self.failure,
                "last_sequence": self.sequence, "channels": channels,
                "event_depth": len(self.events), "event_capacity": self.event_capacity,
                "event_bytes": self.event_bytes, "event_byte_capacity": self.event_byte_capacity,
                "ingress_depth": ingress_depth, "ingress_capacity": self.ingress_capacity,
                "dropped": {"ingress": dict(self.ingress_counts), **self.counts},
                "dds_source_time_cutoff_ns": self.cutoff,
            }, visible
