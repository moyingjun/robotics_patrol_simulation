"""Start, observe and stop one isolated no-motion Gazebo acceptance instance."""
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from time import monotonic, sleep
from uuid import uuid4

from common import (ART, CLOSEOUT, HERE, LOCK, PROJECT, TELEOP_HASH, atomic_json, current_status,
                    file_hash, guard_result, namespace, pinned_runtime, process_start, read_json)

runtime, teleop_path = pinned_runtime()
from stop_submission import submission_lock
from w266_stop_control import QUIET_SECONDS, write_record

OBSERVATION_S = 61.0
WAREHOUSE = PROJECT / "indoor_patrol/warehouse"
SCENE = ART / "inventory_mapping"
ROS_SHARE = Path("/opt/ros/jazzy/share")


def scoped_processes(run_id):
    token = f"W260_RUN_TOKEN={run_id}".encode()
    for path in Path("/proc").glob("[0-9]*"):
        try:
            if int(path.name) != os.getpid() and token in (path / "environ").read_bytes().split(b"\0"):
                if (path / "stat").read_text().rsplit(")", 1)[1].lstrip()[0] != "Z":
                    yield int(path.name)
        except OSError:
            continue


def request_stop(run, meta):
    if (run.name != meta["run_id"] or process_start(meta["pid"]) != meta["supervisor_start"]
            or namespace(meta["pid"], "net") != meta["net"]
            or not os.path.samestat(LOCK.stat(), Path(f"/proc/{meta['pid']}/fd/{meta['lock_fd']}").stat())):
        raise RuntimeError("STOP target does not identify the current lock owner")
    with submission_lock(run) as control:
        latch = control / "stop_state.json"
        if latch.is_file():
            receipt = read_json(latch)
            if receipt.get("run_id") != run.name or not receipt.get("request_id"):
                raise RuntimeError("existing STOP latch belongs to another or unknown run")
            return receipt["request_id"], False
        request_id = uuid4().hex
        write_record(latch, {"run_id": run.name, "request_id": request_id, "state": "STOP_REQUESTED",
                             "request_monotonic": monotonic(),
                             "requested_utc": datetime.now(timezone.utc).isoformat()})
        return request_id, True


class Acceptance:
    def __init__(self, run, profile, replay, lock):
        self.run, self.profile, self.replay = run, profile, replay
        self.children = {}
        self.meta = {"run_id": run.name, "run_token": run.name, "pid": os.getpid(),
                     "supervisor_start": process_start(os.getpid()), "lock_fd": lock.fileno(),
                     "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                     "net": namespace("self", "net"), "mount": namespace("self", "mnt"),
                     "profile": "standby", "state": "STARTING",
                     "ros_domain_id": os.environ["ROS_DOMAIN_ID"], "gz_partition": os.environ["GZ_PARTITION"]}
        self.log = (run / "timeline.jsonl").open("x", encoding="utf-8", buffering=1)
        self.ready_window = None
        self.stop_result = None
        self.outside_net = os.environ["PHASE1_OUTER_NET"]
        self.critical = set()
        self.record("process_start", pid=os.getpid(), outer_net=self.outside_net, net=self.meta["net"],
                    mount=self.meta["mount"], lock_fd=lock.fileno(), scenario="SCN-A",
                    policy="read_only_and_stop")

    def record(self, event, **fields):
        row = {"event": event, "run_id": self.run.name, "monotonic": monotonic(),
               "utc": datetime.now(timezone.utc).isoformat(), **fields}
        self.log.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
        if event not in {"child_start", "child_exit"}:
            print(event, json.dumps(fields, ensure_ascii=False), flush=True)

    def start(self, name, args, *, critical=False, cwd=None, env=None):
        with (self.run / "logs" / (name + ".log")).open("wb") as output:
            child = subprocess.Popen([str(arg) for arg in args], stdout=output, stderr=subprocess.STDOUT,
                                     cwd=cwd, env=env, start_new_session=True)
        self.children[name] = child
        if critical:
            self.critical.add(name)
        self.record("child_start", name=name, pid=child.pid, executable=Path(args[0]).name)
        return child

    def finish_one(self, name, timeout):
        child = self.children[name]
        code = child.wait(timeout=timeout)
        self.record("child_exit", name=name, code=code)
        if code != 0:
            raise RuntimeError(f"{name} exited {code}")

    def check_children(self):
        for name in self.critical:
            code = self.children[name].poll()
            if code is not None:
                raise RuntimeError(f"{name} exited unexpectedly: {code}")

    def wait(self, predicate, timeout, label, check_children=True):
        end = monotonic() + timeout
        while monotonic() < end:
            if check_children:
                self.check_children()
            value = predicate()
            if value:
                return value
            sleep(0.09)
        raise TimeoutError(label)

    # 准备本轮场景和模型，启动 Gazebo、桥接与导航进程，交给上层做运行预检。
    def bringup(self):
        if self.meta["net"] == self.outside_net:
            raise RuntimeError("isolated network is required")
        self.record("isolated_shm", mount_info=subprocess.check_output(
            ["findmnt", "-n", "-o", "SOURCE,FSTYPE", "-T", "/dev/shm"], text=True).strip())
        self.start("prepare", [sys.executable, "-B", CLOSEOUT / "prepare_formal.py", self.run / "derived"])
        self.finish_one("prepare", 30)
        # The shared helper also emits the legacy executable. This candidate only uses its Nav2 overlay.
        (self.run / "derived/run_w260_live.sh").unlink()
        import yaml
        nav_file = self.run / "derived/nav2_closeout.yaml"
        nav = yaml.safe_load(nav_file.read_text(encoding="utf-8"))
        # Give the global planner the same aisle visibility as the path verifier.
        # The default 2.5 m marking range misses objects placed down the aisle
        # while the robot is at HOME, although the raw scan can already see them.
        global_scan = nav["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]
        global_scan.update(obstacle_max_range=7.0, raytrace_max_range=8.0)
        # Keep the final zero-velocity stream alive throughout the workbench's
        # long idle period so the arbiter can verify a fresh physical stop.
        nav["collision_monitor"]["ros__parameters"]["stop_pub_timeout"] = 86400.0
        nav_file.write_text(yaml.safe_dump(nav, sort_keys=False), encoding="utf-8")
        paths = {"world": SCENE / "world/w257_scn_a.sdf", "map": SCENE / "maps/slam/w257_slam_map.yaml",
                 "map_image": SCENE / "maps/slam/w257_slam_map.pgm", "map_png": SCENE / "maps/slam/w257_slam_map.png",
                 "robot": WAREHOUSE / "robot/gz_waffle_rgb.sdf.xacro", "urdf": WAREHOUSE / "robot/turtlebot3_waffle.urdf",
                 "nav": self.run / "derived/nav2_closeout.yaml",
                 "bridge": ROS_SHARE / "nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml"}
        enhanced = os.environ.get("W268_SCENE")
        if enhanced in {"qr", "qr-anomaly", "qr-backup"}:
            paths["world"] = ART / f"warehouse_scenarios/world/{enhanced}.sdf"
        resources = ()
        if enhanced == "stock":
            from importlib.util import spec_from_file_location, module_from_spec
            spec = spec_from_file_location("round_stock", ART / "warehouse_scenarios/round_stock.py")
            stock = module_from_spec(spec)
            spec.loader.exec_module(stock)
            paths["world"] = stock.prepare_stock(self.run / "derived", json.loads(os.environ["W268_STOCK_EDIT"]))
        if enhanced == "qr-random":
            from importlib.util import spec_from_file_location, module_from_spec
            spec = spec_from_file_location("round_scene", ART / "warehouse_scenarios/round_scene.py")
            scene = module_from_spec(spec)
            spec.loader.exec_module(scene)
            seed = os.environ.get("W268_SCENE_SEED")
            paths["world"], resource = scene.prepare(self.run / "derived", int(seed) if seed else None)
            resources = (resource,)
        atomic_json(self.run / "inputs.json", {name: {"path": str(path), "sha256": file_hash(path)}
                                               for name, path in paths.items()})
        os.environ["GZ_SIM_RESOURCE_PATH"] = ":".join(map(str, (*resources, ART / "warehouse_scenarios/models", SCENE / "models",
            ART / "shelf_assets/models", ROS_SHARE / "nav2_minimal_tb3_sim/models", ROS_SHARE)))
        os.environ["SDF_PATH"] = os.environ["GZ_SIM_RESOURCE_PATH"]
        # The observer waits for metadata; metadata attests the real child PID and start time.
        observer = self.start("observer", [sys.executable, "-B", HERE / "observer.py", self.run], critical=True)
        self.meta.update(observer_pid=observer.pid, observer_start=process_start(observer.pid))
        atomic_json(self.run / "run_meta.json", self.meta)
        self.wait(lambda: (self.run / "observer.started").exists(), 15, "passive observer did not subscribe")
        self.record("observer_subscribed_before_stack")
        self.start("xacro", ["xacro", "namespace:=", paths["robot"], "-o", self.run / "derived/robot.sdf"])
        self.finish_one("xacro", 25)
        self.start("gazebo", ["gz", "sim", "-s", "-r", paths["world"]], critical=True)
        sleep(8)
        self.start("spawn", ["ros2", "run", "ros_gz_sim", "create", "-name", "turtlebot3_waffle",
                             "-file", self.run / "derived/robot.sdf", "-x", "-2.60", "-y", "0", "-z", "0.01",
                             "-R", "0", "-P", "0", "-Y", "0"])
        self.finish_one("spawn", 40)
        self.record("scene_model_spawned")
        self.start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args",
                              "-p", f"config_file:={paths['bridge']}", "-p", "expand_gz_topic_names:=true",
                              "-p", "use_sim_time:=true"], critical=True)
        self.start("rsp", ["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args",
                           "-p", "use_sim_time:=true", "-p",
                           "robot_description:=" + paths["urdf"].read_text(encoding="utf-8")], critical=True)
        self.start("image_bridge", ["ros2", "run", "ros_gz_image", "image_bridge", "/inspection/camera/image",
                                    "--ros-args", "-r", "__node:=w260_camera_bridge"], critical=True)
        self.start("nav2", ["ros2", "launch", self.run / "derived/bringup_closeout.launch.py",
                           f"map:={paths['map']}", f"params_file:={paths['nav']}", "use_sim_time:=true",
                           "autostart:=true", "slam:=False", "use_composition:=False",
                           "use_localization:=True"], critical=True)
        self.start("vision", [sys.executable, "-B", "w257_vision_node.py", "--out", self.run / "vision",
                              "--port", "8871", "--scenario", "SCN-A", "--map-offset-x", "2.6",
                              "--map-offset-y", "0", "--map-png", paths["map_png"]],
                   cwd=SCENE / "src", critical=True)
        self.meta["state"] = "READY"
        atomic_json(self.run / "run_meta.json", self.meta)
        (self.run / "READY").write_text(self.run.name + "\n", encoding="utf-8")
        masks = subprocess.check_output([sys.executable, "-B", ART / "mission_ui/affinity11.py"],
                                        text=True).split()
        self.start("arbiter", ["taskset", "-c", masks[0], sys.executable, "-B", HERE / "arbiter_standby.py",
                               self.run], critical=True)
        self.start("stop_worker", ["taskset", "-c", masks[0], sys.executable, "-B", CLOSEOUT / "stop_worker.py",
                                  self.run], critical=False)
        self.record("command_surface", motion_admission="disabled", manager_started=False,
                    readiness_goal=False, r3_worker="frozen", vision_bind="private_namespace:8871")

    def check_guard_replay(self, proof):
        now = monotonic()
        fresh = {**proof, "monotonic": now}
        expired = guard_result(self.meta, fresh, now + 0.501)
        unexpected = guard_result(self.meta, {**fresh, "violations": ["unexpected_action:fixture"]}, now)
        if expired != "PROOF_EXPIRED" or unexpected != "ISOLATION_VIOLATION":
            raise RuntimeError("negative proof case was accepted")
        self.record("offline_gate_cases", expired=expired, unexpected_goal_fixture=unexpected,
                    ros_goal_injection=False)
        if self.replay:
            old = read_json(self.replay)
            rejected = guard_result(self.meta, old, now)
            if old["run_id"] == self.run.name or old["ready"] is not True or rejected != "WRONG_RUN":
                raise RuntimeError("previous run's valid proof was not rejected")
            self.record("prior_live_proof_rejected", old_run=old["run_id"], old_observer=old["observer_pid"],
                        producer=self.meta["observer_pid"], rejection=rejected)

    def observe_window(self):
        def ready():
            proof = current_status(self.run)
            if proof["state"] == "ISOLATION_VIOLATION":
                raise RuntimeError(str(proof["violations"]))
            return proof if proof["state"] == "STANDBY" else None

        first = self.wait(ready, 120, "passive STANDBY did not become ready")
        start = monotonic()
        deadline = start + 220.0
        self.record("standby_ready", age_s=start-first["monotonic"], counts=first["counts"])
        self.check_guard_replay(first)
        while monotonic() - start < OBSERVATION_S:
            if monotonic() >= deadline:
                raise TimeoutError("continuous standby observation did not reach 61 seconds")
            self.check_children()
            state = current_status(self.run)
            if state["state"] != "STANDBY":
                self.record("standby_window_reset", state=state["state"], reasons=state.get("reasons"))
                first = self.wait(ready, 20, "STANDBY did not recover inside the clean window")
                start = monotonic()
                self.record("standby_window_restarted")
            sleep(0.08)
        last = self.wait(ready, 1, "STANDBY expired at the end of the window")
        self.ready_window = {"start": start, "end": monotonic(), "duration_s": monotonic()-start,
                             "deltas": {k: last["counts"][k]-first["counts"][k] for k in first["counts"]},
                             "first_clock_ns": first["stamps_ns"]["clock"],
                             "last_clock_ns": last["stamps_ns"]["clock"],
                             "gt_max_displacement_m": last["gt_max_displacement_m"],
                             "gt_max_yaw_rad": last["gt_max_yaw_rad"]}
        if min(self.ready_window["deltas"].values()) <= 0:
            raise RuntimeError("some sources did not update through the standby window")
        atomic_json(self.run / "ready-proof.json", last)
        self.record("standby_window_complete", **self.ready_window)

    def exercise_faults(self):
        def wait_revocation(reason):
            def revoked():
                state = current_status(self.run)
                return state if state["state"] == "WAITING" and reason in state["reasons"] else None
            self.wait(revoked, 15, f"{reason} did not revoke standby")
            self.record("live_guard_revoked", reason=reason)

        bridge = self.children["image_bridge"]
        os.killpg(bridge.pid, signal.SIGSTOP)
        try:
            wait_revocation("camera_stale")
        finally:
            os.killpg(bridge.pid, signal.SIGCONT)
        self.wait(lambda: current_status(self.run)["state"] == "STANDBY", 15, "new camera proof missing")
        self.record("live_guard_recovered", source="fresh_camera")

        # This DDS endpoint advertises a publisher without ever publishing a message.
        duplicate = self.start("graph_fault_zero_messages", [sys.executable, "-B", HERE / "graph_fault.py"])
        try:
            wait_revocation("topology")
        finally:
            os.killpg(duplicate.pid, signal.SIGINT)
            self.finish_one("graph_fault_zero_messages", 6)
        self.wait(lambda: current_status(self.run)["state"] == "STANDBY", 20, "verified topology did not recover")
        self.record("live_guard_recovered", source="verified_graph")

    def stop(self, repeat=False):
        request_id, first = request_stop(self.run, self.meta)
        self.record("stop_requested", request_id=request_id, first_request=first, origin="operator" if repeat else "shutdown")
        if current_status(self.run)["operable"]:
            raise RuntimeError("STOP did not revoke standby immediately")
        if repeat:
            second_id, created = request_stop(self.run, self.meta)
            self.record("stop_repeated", same_request=second_id==request_id, new_request=created)
            if created or second_id != request_id:
                raise RuntimeError("duplicate STOP changed the latch")
        result_path = self.run / "control/cancel_result.json"
        self.stop_result = self.wait(lambda: read_json(result_path) if result_path.is_file() else None,
                                     27, "R3 physical receipt missing", check_children=False)
        self.record("stop_result", phase=self.stop_result["phase"], joint_window_s=self.stop_result.get("joint_window_s"),
                    active_before=self.stop_result.get("active_before"), cancels=self.stop_result.get("cancels"))
        if repeat:
            before = file_hash(result_path)
            third_id, created = request_stop(self.run, self.meta)
            unchanged = not created and third_id == request_id and before == file_hash(result_path)
            self.record("stop_repeated_after_settle", request_id=third_id, receipt_unchanged=unchanged)
            if not unchanged:
                raise RuntimeError("settled STOP receipt changed")
        if (self.stop_result.get("ok") is not True or self.stop_result["phase"] != "STOPPED_SETTLED"
                or self.stop_result.get("joint_window_s", 0) < QUIET_SECONDS
                or self.stop_result.get("active_before") or self.stop_result.get("action_results")
                or len(self.stop_result.get("cancels", [])) != 3
                or any(row["return_code"] != 0 or row["uuid"] is not None or row["goals_canceling"]
                       for row in self.stop_result["cancels"])):
            raise RuntimeError("R3 physical STOP proof did not pass")

    def cleanup(self):
        self.record("teardown_start", physical_proof=self.stop_result is not None
                    and self.stop_result.get("phase") == "STOPPED_SETTLED")
        for sig, budget in ((signal.SIGINT, 12.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            remaining = list(scoped_processes(self.run.name))
            if not remaining:
                break
            for pid in remaining:
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            end = monotonic() + budget
            while monotonic() < end:
                for child in self.children.values():
                    child.poll()
                if not list(scoped_processes(self.run.name)):
                    break
                sleep(0.15)
            self.record("teardown_signal", signal=sig.name, pids=len(remaining))
        survivors = list(scoped_processes(self.run.name))
        self.record("teardown_complete", survivor_pids=survivors)
        return survivors


def execute(run_id, profile, replay):
    if os.environ.get("W260_RUN_ID") != run_id or os.environ.get("GZ_PARTITION") != run_id:
        raise RuntimeError("launch through run.sh")
    destination = HERE / "runs" / run_id
    destination.parent.mkdir(exist_ok=True)
    destination.mkdir()
    with tempfile.TemporaryDirectory(prefix="w212p1-") as temp:
        run = Path(temp) / run_id
        for child in ("logs", "control", "vision"):
            (run / child).mkdir(parents=True)
        error = None
        with LOCK.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cycle = Acceptance(run, profile, replay, lock)
            try:
                print(f"live_status={run}/proof.json", flush=True)
                cycle.bringup()
                cycle.observe_window()
                if profile == "faults":
                    cycle.exercise_faults()
                cycle.stop(repeat=profile == "faults")
            except (Exception, KeyboardInterrupt) as exc:
                error = f"{type(exc).__name__}: {exc}"
                cycle.record("acceptance_error", error=error)
                if cycle.stop_result is None and (run / "control/stop_worker_ready.json").is_file():
                    try:
                        cycle.stop()
                    except (Exception, KeyboardInterrupt) as stop_error:
                        cycle.record("fallback_stop_unconfirmed", error=str(stop_error))
            finally:
                survivors = cycle.cleanup()
                cycle.log.close()
        try:
            with LOCK.open("rb") as probe:
                fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
                released = True
        except BlockingIOError:
            released = False
        atomic_json(run / "cleanup.json", {"run_id": run_id, "lock_released": released,
                    "remaining_token_pids": list(scoped_processes(run_id))})
        atomic_json(run / "result.json", {"run_id": run_id, "profile": profile,
                    "status": "PASS" if error is None and not survivors and released else "FAIL",
                    "error": error, "window": cycle.ready_window, "post_teardown_pids": survivors,
                    "teleop_sha256": TELEOP_HASH})
        shutil.copytree(run, destination, dirs_exist_ok=True)
    print(f"archived={destination}", flush=True)
    return int(error is not None or bool(survivors) or not released)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(execute(sys.argv[1], sys.argv[2], Path(sys.argv[3]).resolve() if sys.argv[3] else None))
