"""ROS I/O and lease admission for the existing W2.67 MotionArbiter."""

from collections import deque
from dataclasses import replace
import fcntl
import json
import math
import os
from pathlib import Path
import socketserver
import sys
from threading import Event, RLock, Thread
from time import monotonic, sleep

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from runtime import socket_path
from guarded_motion import GuardedMotion
from motion import Denied, Live, Owner, Rest, Run, Topology
from teleop import TeleopGateway
from w266_read_gt import read_gt
from w266_stop_control import write_record

ACTIONS = ("/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints")
ACTIVE = {1, 2, 3}


class MotionIO:
    def __init__(self, node, run):
        self.node, self.run = node, run
        self.run_key = Run(8848, run.name)
        self.guard = RLock()
        self.engine = GuardedMotion(monotonic)
        self.teleop = TeleopGateway(self.engine)
        self.end = Event()
        self.lease = self.nav = None
        self.nav_mode = None
        self.joy_at=self.joy_intent_at=0.0
        self.joy_deadman=False
        self.joy_request=(0.0,0.0)
        self.joy_seq=0
        self.action_status = {}
        self.nav_speed = (0.0, 0.0)
        self.cmd_speed = (0.0, 0.0)
        self.nav_at = self.cmd_at = self.odom_at = self.last_motion = 0.0
        self.gt = deque(maxlen=18)
        self.ready = False
        self.topology = Topology(*map(frozenset, [[], [], [], [], []]))
        self.topology_at = 0.0
        self.stop_latched = False
        self.launcher_pid = None
        self.formal = None
        self.delegations = {}
        self.last_output = None
        self.publisher = node.create_publisher(Twist, "/cmd_vel_arbitrated", 10)
        node.create_subscription(Twist, "/cmd_vel_nav", self.on_nav, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", self.on_cmd, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        node.create_subscription(Joy,"/operator/joy",self.on_joy,qos_profile_sensor_data)
        node.create_subscription(Twist,"/operator/gamepad_intent",self.on_joy_intent,qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in ACTIONS:
            node.create_subscription(GoalStatusArray, name + "/_action/status",
                                     lambda msg, name=name: self.on_status(name, msg), qos)
        node.create_timer(1/30, self.tick)
        self.gt_thread = Thread(target=self.record_gt, daemon=True)
        self.gt_thread.start()

    def event(self, event, **fields):
        print(json.dumps({"event": event, "monotonic": monotonic(), **fields}, allow_nan=False), flush=True)

    def on_nav(self, msg):
        self.nav_speed = (msg.linear.x, msg.angular.z)
        self.nav_at = monotonic()

    def on_cmd(self, msg):
        self.cmd_at = monotonic()
        self.cmd_speed = (msg.linear.x, msg.angular.z)
        if any(abs(value)>1e-6 for value in (msg.linear.x,msg.linear.y,msg.linear.z,
                                             msg.angular.x,msg.angular.y,msg.angular.z)):
            self.last_motion = self.cmd_at

    def on_odom(self, msg):
        self.odom_at = monotonic()
        v,w = msg.twist.twist.linear,msg.twist.twist.angular
        if math.hypot(v.x,v.y,v.z)>=0.01 or math.hypot(w.x,w.y,w.z)>=0.02:
            self.last_motion = self.odom_at

    def on_joy(self,msg):
        self.joy_at=monotonic()
        self.joy_deadman=len(msg.buttons)>9 and msg.buttons[9]==1

    def on_joy_intent(self,msg):
        self.joy_intent_at=monotonic()
        self.joy_request=(msg.linear.x,msg.angular.z)

    def gamepad_ready(self,now):
        nodes=lambda topic:{e.node_name for e in self.node.get_publishers_info_by_topic(topic)}
        return (self.joy_deadman and now-self.joy_at<.20 and now-self.joy_intent_at<.20
                and nodes("/operator/joy")=={"joy"} and nodes("/operator/gamepad_intent")=={"teleop_gamepad"})

    def on_status(self, name, msg):
        self.action_status[name] = {bytes(row.goal_info.goal_id.uuid).hex(): int(row.status)
                                    for row in msg.status_list}

    def record_gt(self):
        while not self.end.is_set():
            pose, _ = read_gt(.65)
            if pose:
                with self.guard:
                    self.gt.append((monotonic(),pose["x"],pose["y"],pose["yaw_rad"]))
            self.end.wait(.12)

    def resting(self, now, since=0.0):
        start = max(since, self.last_motion)
        points = [point for point in self.gt if point[0] >= start]
        return bool(len(points)>=2 and points[-1][0]-points[0][0]>=2.0
                    and now-points[-1][0]<1.5 and now-self.cmd_at<.4 and now-self.odom_at<.4
                    and max(math.dist(p[1:3],points[0][1:3]) for p in points)<.01
                    and max(abs(math.remainder(p[3]-points[0][3],2*math.pi)) for p in points)<.04)

    def update_topology(self, now):
        def names(topic):
            return frozenset(x.node_name for x in self.node.get_publishers_info_by_topic(topic))

        def inputs(node):
            return frozenset(t for t in ("/cmd_vel_nav","/cmd_vel_arbitrated","/cmd_vel_smoothed","/cmd_vel")
                             if any(x.node_name == node for x in self.node.get_subscriptions_info_by_topic(t)))

        topo = Topology(names("/cmd_vel_arbitrated"), inputs("velocity_smoother"), names("/cmd_vel_smoothed"),
                        inputs("collision_monitor"), names("/cmd_vel"))
        if topo != self.topology:
            self.event("topology", arbiter=sorted(topo.arbiter_publishers),
                       smoother_inputs=sorted(topo.smoother_inputs), smoother=sorted(topo.smoother_publishers),
                       collision_inputs=sorted(topo.collision_inputs), final=sorted(topo.cmd_publishers),
                       nav=sorted(names("/cmd_vel_nav")), domain=os.getenv("ROS_DOMAIN_ID","0"),
                       namespace=self.node.get_namespace())
        self.topology, self.topology_at = topo, now

    def owns_stack_lock(self):
        if not self.launcher_pid:
            return False
        try:
            args=(Path(f"/proc/{self.launcher_pid}/cmdline").read_bytes().split(b"\0"))
            if self.formal:
                env=(Path(f"/proc/{self.launcher_pid}/environ").read_bytes().split(b"\0"))
                if ("W260_RUN_ID="+self.run.name).encode() not in env or not any(a.endswith(b"/run_w260_live.sh") for a in args):
                    return False
            elif self.run.name.encode() not in args or not any(a.endswith(b"/w266_online_launcher.py") for a in args):
                return False
            with Path(os.environ.get("W268_STACK_LOCK", "/tmp/w260_stack.lock")).open("ab") as lock:
                try:
                    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:
                    # G12 already proved this exact launcher acquired the shared lock.
                    return True
            return False
        except OSError:
            return False

    def tick(self):
        with self.guard:
            now = monotonic()
            if now-self.topology_at>=.25:
                self.update_topology(now)
            self.stop_latched = (self.run/"control/stop_state.json").exists()
            if not self.ready and (self.run/"READY").is_file() and (self.run/"control/stop_worker_ready.json").is_file():
                meta = json.loads((self.run/"run_meta.json").read_text(encoding="utf-8"))
                self.ready = meta.get("state")=="READY" and meta.get("run_token")==os.environ.get("W266_RUN_TOKEN")
                if self.ready:
                    self.launcher_pid=int(meta["pid"])
                    self.formal=Path(meta["patrol_dir"]) if meta.get("profile")=="formal" else None
            flat = {uid:status for frame in self.action_status.values() for uid,status in frame.items()}
            active = frozenset(uid for uid,status in flat.items() if status in ACTIVE)
            lease = self.lease
            delegated_active = True
            changed = False
            for child, item in self.delegations.items():
                if item.get("terminal_monotonic") is None and flat.get(child) in {4,5,6}:
                    item["terminal_monotonic"] = now
                    changed = True
            if self.nav and lease and self.engine.state()["owner"]=="NAV2":
                parent, name, armed_at = self.nav
                if name=="/follow_waypoints":
                    delegated_active = False
                if name=="/follow_waypoints" and parent in active and not self.stop_latched:
                    children = active.intersection(self.action_status.get("/navigate_to_pose",{}))
                    if len(children)==1 and active <= ({parent}|children):
                        child=next(iter(children))
                        if child not in self.delegations:
                            self.delegations[child]={"parent":parent,"observed_monotonic":now,"terminal_monotonic":None}
                            changed = True
                        delegated_active = True
                        # The only allowed secondary Action is waypoint_follower's one active child.
                        with self.engine._lock:
                            lease = self.lease = self.engine._lease = replace(lease,goals=lease.goals|children)
                if not self.stop_latched and (flat.get(parent) in {4,5,6} or
                                               (parent not in flat and now-armed_at>8)):
                    self.engine.release(lease)
            if changed:
                write_record(self.run/"control/delegated_goals.json",self.delegations)
            self.engine.observe(Live(self.run_key,self.run.name,now,self.ready,self.owns_stack_lock(),False,
                                     self.topology,active,self.resting(now),self.stop_latched))
            state = self.engine.state()
            brake = state["brake"]
            if brake and not brake.stop and not active and self.resting(now,brake.at):
                results = tuple((uid,flat[uid]) for uid in brake.goals if flat.get(uid) in {4,5,6})
                if len(results)==len(brake.goals):
                    self.engine.settle(Rest(self.run_key,brake.ticket,now,results,True,True,True,True))
                    self.event("released_settled")
                    self.lease = self.nav = None
            if (self.lease and self.lease.client.startswith("ros_joy/")
                    and state["owner"]=="TELEOP"):
                if self.gamepad_ready(now):
                    self.joy_seq+=1
                    try:
                        self.engine.command(self.lease,self.joy_seq,*self.joy_request,True)
                    except Denied:
                        self.event("gamepad_command_denied")
                else:
                    self.engine.release(self.lease)
                    self.event("teleop_release",reason="gamepad_deadman_or_disconnect")
                state=self.engine.state()
            vx,wz = self.engine.output(self.nav_speed if now-self.nav_at<.3 else (0.0,0.0))
            if self.stop_latched or not self.ready or not self.topology.verified() or not delegated_active:
                vx,wz = 0.0,0.0
            msg = Twist()
            msg.linear.x,msg.angular.z = vx,wz
            self.publisher.publish(msg)
            output = (state["state"], bool(abs(vx)>1e-6 or abs(wz)>1e-6))
            if output!=self.last_output:
                self.event("output", owner=state["owner"], state=output[0], moving=output[1], vx=vx,wz=wz)
                self.last_output=output

    def command(self, data):
        with self.guard:
            kind = data.get("op")
            if kind=="state":
                state = self.engine.state()
                return {"ok":True, "owner":state["owner"], "mode":self.nav_mode if state["owner"]=="NAV2" else state["owner"],
                        "state":state["state"],"ready":state["ready"],"restful":self.resting(monotonic()),
                        "gamepad_ready":self.gamepad_ready(monotonic()),
                        "velocity": dict(zip(("linear", "angular"), self.cmd_speed))
                            if monotonic() - self.cmd_at < .4 else None}
            if data.get("run_id")!=self.run.name or (self.run/"control/stop_state.json").exists():
                raise Denied("run mismatch or STOP latched")
            if kind=="nav_arm":
                uid,name=data["uuid"],data["action"]
                if name not in ACTIONS or len(bytes.fromhex(uid))!=16:
                    raise Denied("invalid reserved Nav2 goal")
                self.lease=self.engine.claim(self.run_key,Owner.NAV2,"run-local-nav",
                                             map_id=self.run.name,goals=frozenset({uid}))
                mode=data.get("mode","NAV2")
                if (self.formal and mode not in {"AUTO_PATROL","AI_MISSION"}) or (not self.formal and mode!="NAV2"):
                    self.engine.release(self.lease)
                    raise Denied("motion mode is not available in this run")
                self.nav_mode=mode
                self.nav=(uid,name,monotonic())
                self.event("nav_arm",uuid=uid,action=name,mode=mode)
                return {"ok":True}
            if kind in {"claim","claim_gamepad"}:
                if self.formal:
                    phase=json.loads((self.formal/"manager/mission_state.json").read_text(encoding="utf-8"))
                    if (self.run/"control/mission-reserved").exists():
                        raise Denied("当前巡检持有执行权")
                    paused=phase.get("phase")=="PAUSED" and Path("/tmp/w260_pause").is_file()
                    summary=self.formal/"patrol/summary.json"
                    initialized=False
                    if phase.get("phase")=="COMPLETED" and summary.is_file():
                        report=json.loads(summary.read_text(encoding="utf-8"))
                        initialized=(report.get("run_id")==self.run.name
                                     and (report.get("manager") or {}).get("safe_home") is True)
                    if phase.get("run_id")!=self.run.name or not (paused or initialized):
                        raise Denied("等待本轮启动完成或巡检暂停")
                source="keyboard" if kind=="claim" else "ros_joy"
                if source=="ros_joy" and not self.gamepad_ready(monotonic()):
                    raise Denied("live SDL2 Deadman and mapped gamepad input required")
                self.lease=self.teleop.claim(self.run_key,source,data["client"])
                self.joy_seq=0
                self.event("teleop_claim",source=source)
                return {"ok":True,"token":self.lease.token}
            lease=self.lease
            if not lease or lease.token!=data.get("token") or lease.owner is not Owner.TELEOP:
                raise Denied("inactive TELEOP token")
            if kind=="release":
                self.engine.release(lease)
                self.event("teleop_release",reason=data.get("reason"))
            elif kind=="keys":
                keys=data.get("keys")
                if not isinstance(keys,list) or any(not isinstance(key,str) for key in keys):
                    raise Denied("invalid keyboard keys")
                self.teleop.keyboard(lease,data["seq"],keys,focused=data.get("focused"),armed=data.get("deadman"))
            else:
                raise Denied("unknown motion operation")
            return {"ok":True}


def main():
    run=Path(sys.argv[1]).resolve()
    path=socket_path(run)
    path.parent.mkdir(mode=0o700)
    rclpy.init()
    node=rclpy.create_node("w266_motion_arbiter")
    io=MotionIO(node,run)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.request.settimeout(2.0)
            try:
                data=json.loads(self.rfile.readline(8192))
                response=io.command(data)
            except (Denied, ValueError, KeyError, TypeError, OSError) as error:
                response={"ok":False,"error":str(error)}
            self.wfile.write(json.dumps(response).encode()+b"\n")

    try:
        with socketserver.UnixStreamServer(str(path), Handler) as server:
            os.chmod(path,0o600)
            Thread(target=server.serve_forever,daemon=True).start()
            try:
                rclpy.spin(node)
            finally:
                server.shutdown()
    except KeyboardInterrupt:
        pass
    finally:
        io.end.set()
        node.destroy_node()
        rclpy.try_shutdown()
        path.unlink(missing_ok=True)
        path.parent.rmdir()


if __name__ == "__main__":
    main()

