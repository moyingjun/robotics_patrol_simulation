"""Single-page draft, review, submission and physical completion coordinator."""
from concurrent.futures import Future
from dataclasses import asdict
from hashlib import sha256
import json
from math import atan2, dist, isfinite, pi, remainder
from pathlib import Path
from queue import Empty, Queue
import socketserver
import subprocess
import sys
from threading import Thread
from time import monotonic
from uuid import uuid4

import numpy as np
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from scipy.spatial import cKDTree
from unique_identifier_msgs.msg import UUID

from shared import HERE, P2, atomic_json, read_json
from standby import request_stop
from nav_session import LiveNav, NoPath, Pose, live_sweep, pts, swept
from planning import PlanningError, length
from runtime import socket_path
from stop_submission import start_goal, update_goal

ACTION = "/navigate_to_pose"
MAX_PATH_CHANGE = .20


class RequestError(ValueError):
    pass


def digest(data):
    return sha256(json.dumps(data,sort_keys=True,allow_nan=False,separators=(",",":")).encode()).hexdigest()


def valid_number(value):
    return type(value) in (float,int) and isfinite(value)


def similar_paths(a,b,tolerance=MAX_PATH_CHANGE):
    left,right=pts(a),pts(b)
    return max(np.max(cKDTree(left).query(right)[0]),np.max(cKDTree(right).query(left)[0]))<=tolerance


class Workbench:
    def __init__(self, nav):
        from shared import rpc
        self.nav,self.run=nav,nav.run
        self.waiting=Queue()
        self.rpc=rpc
        self.log=(self.run/"operator-events.jsonl").open("x",encoding="utf-8",buffering=1)
        self.meta=read_json(self.run/"run_meta.json")
        self.revision=0
        self.draft=None
        self.plan=None
        self.pending=None
        self.phase="ready"
        self.notice="在地图上选择位置，或点击货架。"
        self.active=None
        self.trajectory=[]
        self.executed_path=[]
        self.dispatched=0
        self.report=None
        self.updated=0
        self.fixture_path=None
        self.review_checked=0.0

    def event(self,event,**data):
        self.log.write(json.dumps({"run_id":self.run.name,"monotonic":monotonic(),"event":event,**data},
                                   ensure_ascii=False,allow_nan=False)+"\n")

    def motion(self,op="state",**fields):
        return self.rpc(socket_path(self.run),{"op":op,"run_id":self.run.name,**fields},timeout=.18)

    def latched(self):
        return (self.run/"control/stop_state.json").exists()

    def data(self):
        now=monotonic()
        if now-self.updated<.115:
            return
        self.updated=now
        pose=self.nav.position()
        try:
            motion=self.motion()
        except (ValueError,OSError):
            motion={}
        self.observed_motion=motion
        stop=self.run/"control/cancel_result.json"
        proof=read_json(stop) if stop.is_file() else None
        phase=("stopped" if proof.get("ok") else "stop_failed") if proof else "stopping" if self.latched() else self.phase
        notice={"stopped":"安全停止已确认，控制权已释放。","stop_failed":"安全停止已触发，物理停稳尚未确认。",
                "stopping":"正在取消活动目标，并确认物理停稳。"}.get(phase)
        if phase=="preview" and self.plan:
            bad = (not pose or not self.nav.fresh() or now>self.plan["expires"]
                   or self.plan["map_version"]!=self.nav.version or not motion.get("restful")
                   or motion.get("owner") is not None or not self.near_anchor(pose, self.plan["start_pose"]))
            if not bad and now-self.review_checked>=.25:
                self.review_checked=now
                bad = not self.route_current(pose,self.plan["path"],Pose(**self.plan["goal_pose"]))
            if bad:
                self.event("review_invalidated",plan_id=self.plan["plan_id"],map_version=self.nav.version)
                self.invalidate("现场条件已变化，请重新计算路线。")
                self.phase=phase="review_required"
        atomic_json(self.run/"state.json",{"run_id":self.run.name,"phase":phase,"notice":notice or self.notice,"sample_at":now,
            "map_version":self.nav.version,"pose":asdict(pose) if pose and now-self.nav.pose_at<.85 else None,
            "scan":self.nav.scan.tolist() if self.nav.scan is not None and now-self.nav.scan_at<.90 else [],
            "camera_stamp":self.nav.camera_stamp if now-self.nav.camera_at<1.8 else None,
            "owner":motion.get("owner"),"restful":bool(motion.get("restful")),"arbiter_ready":bool(motion.get("ready")),
            "velocity":self.nav.velocity if self.nav.velocity and now-self.nav.velocity["monotonic"]<.4 else None,
            "revision":self.revision,"draft":self.draft,"plan":self.plan,"actual_path":self.executed_path,
            "trajectory":self.trajectory[-1500:],"active_uuid":self.active,"dispatch_count":self.dispatched,
            "settle":self.report,"stop":proof,"fixture_enabled":(self.run/"test-fixture").exists()})
        if self.nav.version!=getattr(self,"displayed_map",None) and self.nav.map_read:
            atomic_json(self.run/"map.json",{**self.nav.map_read,**self.nav.catalog,"run_id":self.run.name})
            self.displayed_map=self.nav.version

    def require_ready(self):
        pose=self.nav.position()
        motion=self.motion()
        if (not pose or not self.nav.fresh() or self.latched() or not motion.get("ready")
                or not motion.get("restful") or motion.get("owner") is not None):
            raise RequestError("请等待机器人定位、停稳并释放控制权。")
        return pose

    def invalidate(self,message):
        self.plan=None
        self.revision+=1
        self.phase="draft" if self.draft else "ready"
        self.notice=message

    @staticmethod
    def near_anchor(start,anchor):
        original=Pose(**anchor)
        return dist(start.xy(),original.xy())<=.12 and abs(remainder(start.yaw-original.yaw,2*pi))<=.12

    def route_current(self,start,path,goal):
        nav=self.nav
        if monotonic()-nav.cost_time>1.25:
            return False
        route=[start.xy(),*path,goal.xy()]
        return live_sweep(route,nav.static,nav.cost) and not nav.collision(pts(route))

    def current_review_inputs(self):
        # Geometry scoring may run long enough for queued TF/scan/cost updates to expire.
        marker=monotonic()
        while monotonic()-marker<2:
            self.session_tick(active=False)
            if (self.nav.fresh() and self.nav.scan_at>marker and self.nav.cost_time>marker
                    and self.nav.pose_at>marker):
                return self.require_ready()
        raise RequestError("现场数据还未同步，请重新计算路线。")

    def set_draft(self,body):
        target=body.get("target")
        if target is not None and not isinstance(target,dict):
            raise RequestError("目标选择无效。")
        if target is None:
            self.draft=None
        elif target.get("kind")=="point":
            if not set(target)<={"kind","x","y","yaw"} or not all(valid_number(target.get(k)) for k in ("x","y")):
                raise RequestError("请在地图上选择有效位置。")
            angle=target.get("yaw")
            if angle is not None and not valid_number(angle):
                raise RequestError("请输入有效朝向。")
            self.nav.refresh()
            point=Pose(target["x"],target["y"],angle or 0)
            if self.nav.check(point):
                raise RequestError("这个位置靠近障碍、未知区或地图边界，请另选。")
            self.draft={**target,"yaw":remainder(angle,2*pi) if angle is not None else None}
        elif target.get("kind")=="inspection":
            acceptable={a["id"] for a in [*self.nav.catalog["racks"],*self.nav.catalog["slots"]]}
            if target.get("id") not in acceptable or set(target)!={"kind","id"}:
                raise RequestError("没有找到所选货架或货位。")
            self.draft=target
        else:
            raise RequestError("目标选择无效。")
        self.invalidate("可以计算路线。" if self.draft else "已取消目标。")
        self.event("draft_changed",revision=self.revision,target=self.draft)
        return {"ok":True,"draft":self.draft,"revision":self.revision}

    def preview(self,body):
        if not self.draft or body.get("revision")!=self.revision:
            raise RequestError("目标已变化，请重新选择。")
        start=self.require_ready()
        planned_map=self.nav.version
        self.nav.refresh()
        view=None
        target=self.draft
        if target["kind"]=="inspection":
            goal,path,view=self.nav.observation(start,target["id"])
        else:
            if dist(start.xy(),(target["x"],target["y"]))<.15:
                raise RequestError("请选择与机器人当前位置有足够距离的目标。")
            yaw=target["yaw"] if target["yaw"] is not None else atan2(target["y"]-start.y,target["x"]-start.x)
            goal=Pose(target["x"],target["y"],yaw)
            path=self.nav.route(start,goal)
            if target["yaw"] is None:
                previous=next((p for p in reversed(path) if dist(p,path[-1])>.08),None)
                if previous is None:
                    raise RequestError("请为这个目标明确设定最终朝向。")
                goal=Pose(goal.x,goal.y,atan2(path[-1][1]-previous[1],path[-1][0]-previous[0]))
                path=self.nav.route(start,goal)
        current=self.current_review_inputs()
        if (planned_map!=self.nav.version or not self.near_anchor(current,asdict(start))
                or not self.route_current(current,path,goal)):
            raise RequestError("现场条件已变化，请重新计算路线。")
        amount=length(path)
        record={"run_id":self.run.name,"plan_id":uuid4().hex,"map_version":self.nav.version,
                "revision":self.revision,"start_pose":asdict(start),"goal_pose":asdict(goal),
                "path":path,"length_m":amount,"eta_s":round(amount/.18+abs(remainder(goal.yaw-start.yaw,2*pi))/.45),
                "eta_method":"按保守行驶速度估算，未计入等待和绕行",
                "risk":"已按当前地图、足迹、激光和代价图检查，现场变化时会暂停。",
                "end":"在目标处停留","kind":target["kind"],"observation":view,"expires":monotonic()+120}
        record["plan_hash"]=digest(record)
        self.plan=record
        self.report=None
        self.executed_path=[]
        self.trajectory=[]
        self.phase="preview"
        self.notice="路线已计算，请在检查后确认。"
        atomic_json(self.run/f"preview-{record['plan_id']}.json",record)
        self.event("preview",plan_id=record["plan_id"],hash=record["plan_hash"],map_version=self.nav.version,
                   revision=self.revision,dispatches=self.dispatched,observation=bool(view))
        return {"ok":True,"plan":record}

    def confirm(self,body):
        plan=self.plan
        keys={"run_id","plan_hash","map_version","start_pose","goal_pose","plan_id","revision"}
        if (not plan or self.phase!="preview" or set(body)!=keys|{"confirmed","op"}
                or body["confirmed"] is not True or any(body.get(k)!=plan[k] for k in keys)
                or plan["expires"]<=monotonic() or plan["map_version"]!=self.nav.version):
            self.event("stale_confirmation_rejected",plan_id=body.get("plan_id"))
            raise RequestError("确认已失效，请重新计算路线。")
        start=self.require_ready()
        if not self.near_anchor(start,plan["start_pose"]):
            self.invalidate("机器人位置或朝向已变化，请重新计算。")
            raise RequestError(self.notice)
        self.nav.refresh()
        target=Pose(**plan["goal_pose"])
        try:
            fresh=self.nav.route(start,target)
            if not similar_paths(fresh,plan["path"]):
                raise NoPath("现场路线已变化。")
            if plan["observation"]:
                slots=plan["observation"]["slots"]
                if not set(slots)<=self.nav.geometry.coverage(self.nav,target,slots).keys():
                    raise NoPath("观察位置的实际视野已变化。")
        except NoPath as exc:
            self.invalidate("路线条件已改变，请重新计算。")
            raise RequestError(self.notice) from exc
        current=self.current_review_inputs()
        if (self.plan is not plan or self.nav.version!=plan["map_version"] or self.latched()
                or not self.near_anchor(current,plan["start_pose"]) or not self.route_current(current,fresh,target)):
            self.invalidate("地图或控制状态已经变化。")
            raise RequestError(self.notice)
        receipt=self.run/f"confirmed-{plan['plan_id']}.json"
        with receipt.open("x",encoding="utf-8") as output:
            json.dump({**body,"monotonic":monotonic()},output,ensure_ascii=False,allow_nan=False)
        self.event("confirmed",plan_id=plan["plan_id"],plan_hash=plan["plan_hash"],map_version=plan["map_version"])
        self.phase="dispatching"
        self.notice="已确认，正在交接导航。"
        self.pending=plan
        return {"ok":True,"plan_id":plan["plan_id"]}

    def permit(self,uid,valid,path_hash=None):
        atomic_json(self.run/"route-permit.json",{"run_id":self.run.name,"uuid":uid,"valid":valid,
                   "path_hash":path_hash,"map_id":self.nav.version,"monotonic":monotonic()})

    def auxiliary(self,body):
        op=body["op"]
        if op=="pause":
            if self.phase!="navigating":
                raise RequestError("当前没有正在行驶的任务。")
            self.phase="pausing"
            return {"ok":True}
        if op=="obstacle":
            if not (self.run/"test-fixture").exists() or self.phase!="navigating" or self.fixture_path:
                raise RequestError("此运行不接受障碍试验。")
            pose=self.nav.position()
            available=[p for p in self.executed_path if 1.45<dist(p,pose.xy())<1.9]
            if not available or not swept([available[0]],self.nav.static):
                raise RequestError("当前路线没有足够远的障碍试验位置。")
            x,y=available[0]
            datum=self.nav.catalog["datum"]
            sdf=self.run/"fixture-obstacle.sdf"
            sdf.write_text('<sdf version="1.9"><model name="phase_a_test_obstacle"><static>true</static>'
                '<link name="body"><collision name="collision"><geometry><box><size>.42 .52 .64</size></box>'
                '</geometry></collision><visual name="view"><geometry><box><size>.42 .52 .64</size></box>'
                '</geometry></visual></link></model></sdf>',encoding="utf-8")
            with (self.run/"fixture-spawn.log").open("wb") as log:
                child=subprocess.Popen(["ros2","run","ros_gz_sim","create","-name","phase_a_test_obstacle",
                        "-file",str(sdf),"-x",str(x-datum[0]),"-y",str(y-datum[1]),"-z",".32"],
                        stdout=log,stderr=subprocess.STDOUT)
            self.fixture_path=[x,y]
            self.event("gazebo_obstacle_requested",map_xy=[x,y],uuid=self.active,pid=child.pid)
            return {"ok":True}
        raise RequestError("机器人正在执行，暂停后再调整路线。")

    def process(self,body):
        if body.get("run_id")!=self.run.name:
            raise RequestError("仿真实例已更换，请重新载入地图。")
        operation=body["op"]
        if self.latched():
            raise RequestError("安全停止已锁存。")
        if self.active or self.pending:
            return self.auxiliary(body)
        if operation=="draft" and body.get("map_version")==self.nav.version:
            return self.set_draft(body)
        if operation=="preview":
            return self.preview(body)
        if operation=="confirm":
            return self.confirm(body)
        raise RequestError("当前地图或任务状态已变化。")

    def requests(self):
        try:
            request,result=self.waiting.get_nowait()
        except Empty:
            return
        if result.cancelled():
            return
        try:
            answer=self.process(request)
        except (PlanningError,ValueError,KeyError,OSError) as error:
            answer={"ok":False,"error":str(error) if isinstance(error,(PlanningError,RequestError))
                    else "当前操作未能完成，请核对地图与连接状态。"}
            self.event("request_rejected",op=request.get("op"),detail=str(error))
        self.updated=0
        self.data()
        result.set_result(answer)

    def session_tick(self,active=True):
        self.nav.executor.spin_once(timeout_sec=.012)
        for _ in range(6):
            self.nav.executor.spin_once(timeout_sec=0)
        self.nav.position()
        self.nav.tick_cost()
        self.data()
        if active:
            self.requests()

    def navigate(self,plan):
        nav=self.nav
        self.require_ready()
        goal=Pose(**plan["goal_pose"])
        start=Pose(**plan["start_pose"])
        old_seq=nav.plan_counter
        if not nav.watch_executed_path():
            raise RequestError("实际路径发布者暂不可验证。")
        current=self.current_review_inputs()
        if (nav.version!=plan["map_version"] or not self.near_anchor(current,plan["start_pose"])
                or not self.route_current(current,plan["path"],goal)):
            raise RequestError("运动交接前现场条件已变化，请重新审核。")
        message=NavigateToPose.Goal(pose=nav.stamped(goal),behavior_tree=str(P2/"route.xml"))
        sent_at=monotonic()

        def send(uid):
            self.active=uid.hex
            atomic_json(self.run/"control/admission.json",{"run_id":self.run.name,"uuid":uid.hex,
                       "plan_hash":plan["plan_hash"],"monotonic":monotonic()})
            answer=self.motion("nav_arm",uuid=uid.hex,action=ACTION)
            if not answer.get("ok"):
                self.active=None
                raise RequestError("运动控制权已被占用。")
            self.dispatched+=1
            self.event("dispatch",uuid=uid.hex,plan_id=plan["plan_id"],plan_hash=plan["plan_hash"],
                       goal=plan["goal_pose"],map_version=plan["map_version"])
            return nav.drive.send_goal_async(message,goal_uuid=UUID(uuid=list(uid.bytes)))

        submission,future=start_goal(self.run,ACTION,send)
        handle=nav.result(future,timeout=7)
        uid=self.active
        update_goal(submission,"ACCEPTED" if handle.accepted else "REJECTED")
        if not handle.accepted:
            self.active=None
            raise RequestError("导航拒绝了当前路线，请重新计算。")
        terminal=handle.get_result_async()
        self.phase="navigating"
        self.notice="机器人正在沿审核路线前往目标。"
        self.trajectory=[]
        self.executed_path=[]
        path_hash=None
        problem=None
        next_check=0.0
        while not terminal.done() and monotonic()-sent_at<75:
            self.session_tick()
            if terminal.done():
                break
            if self.latched():
                self.permit(uid,False,path_hash)
                continue
            now=monotonic()
            if now<next_check:
                continue
            next_check=now+.085
            if self.phase=="pausing":
                problem="已暂停，请从停稳位置重新计算路线。"
                break
            pose=nav.position()
            if (not pose or not nav.fresh() or now-nav.cost_time>1.25 or nav.version!=plan["map_version"]
                    or not nav.plan_source or not self.observed_motion.get("topology_verified")):
                problem="定位、地图或障碍数据已变化，请重新审核。"
                self.event("live_input_invalidated",uuid=uid,pose_age=now-nav.pose_at,scan_age=now-nav.scan_at,
                           cost_age=now-nav.cost_time,map_source=nav.map_source,old_map=plan["map_version"],
                           map_version=nav.version,planner=nav.plan_source,
                           topology=self.observed_motion.get("topology_verified"))
                break
            frame=nav.plan
            if (frame and nav.plan_source and frame[0]>old_seq and frame[2]>=sent_at
                    and dist(frame[1][-1],goal.xy())<=.16):
                if frame[1]!=self.executed_path:
                    if dist(frame[1][0],start.xy())>.25 or not similar_paths(frame[1],plan["path"]):
                        problem="实际导航路线与已审核路线不同，请重新计算。"
                        break
                    if not swept([start.xy(),*frame[1],goal.xy()],nav.static,nav.cost):
                        problem="实际路线包含未确认可通行的区域。"
                        break
                    self.executed_path=frame[1]
                    path_hash=digest(frame[1])
                    self.event("executed_path_bound",uuid=uid,path_hash=path_hash,points=frame[1],
                               planner="planner_server",publisher_gid=nav.planner_gid.hex(),
                               path_sim_ns=frame[3],fresh_volatile_subscription=True)
            if not self.executed_path:
                if now-sent_at>4:
                    self.event("executed_path_unavailable",uuid=uid,planner=nav.plan_source,
                               last_frame=None if not frame else {"revision":frame[0],"received":frame[2],
                                   "sim_ns":frame[3],"end":frame[1][-1]})
                    problem="未取得本次运行的实际导航路径。"
                    break
                continue
            idx=min(range(len(self.executed_path)),key=lambda i:dist(self.executed_path[i],pose.xy()))
            suffix=[pose.xy(),*self.executed_path[idx:]]
            if (dist(self.executed_path[idx],pose.xy())>.26 or not live_sweep(suffix,nav.static,nav.cost)
                    or nav.collision(pts(suffix))):
                problem="前方出现障碍或路线不再安全，正在停车。"
                self.event("route_invalidated",uuid=uid,map_version=nav.version,pose=asdict(pose),reason=problem)
                break
            self.permit(uid,True,path_hash)
            self.trajectory.append([pose.x,pose.y])
            self.event("path_check",uuid=uid,path_hash=path_hash,x=pose.x,y=pose.y,map_version=nav.version,
                       costmap_received=nav.cost_time,scan_received=nav.scan_at)
        self.permit(uid,False,path_hash)
        if not terminal.done() and not self.latched():
            problem=problem or "导航未在规定时间完成。"
            self.phase="settling"
            self.notice=problem
            cancel=nav.result(handle.cancel_goal_async(),timeout=6)
            ids=[bytes(row.goal_id.uuid).hex() for row in cancel.goals_canceling]
            self.event("cancel_ack",uuid=uid,return_code=cancel.return_code,canceled=ids)
            if cancel.return_code or uid not in ids:
                request_stop(self.run,self.meta)
                raise RequestError("本次目标的取消回执未确认，已请求安全停止。")
        result=nav.result(terminal,timeout=14)
        update_goal(submission,"FINISHED")
        self.event("action_terminal",uuid=uid,status=result.status)
        self.active=None
        if self.latched():
            return
        if problem and result.status!=GoalStatus.STATUS_CANCELED:
            request_stop(self.run,self.meta)
            raise RequestError("导航取消终态未确认，已请求安全停止。")
        self.phase="settling"
        self.notice="导航已结束，正在确认实际停稳。"
        nav.begin_settle()
        deadline=monotonic()+15
        while monotonic()<deadline and not self.latched():
            self.session_tick(active=False)
            proof=nav.settled()
            if proof and self.motion().get("restful") and self.motion().get("owner") is None:
                final=nav.position()
                self.report={**proof,"uuid":uid,"terminal":result.status,
                             "goal":plan["goal_pose"],"final_pose":asdict(final) if final else None,
                             "pose_error_m":dist(final.xy(),goal.xy()) if final else None,
                             "yaw_error_rad":abs(remainder(final.yaw-goal.yaw,2*pi)) if final else None,
                             "reason":problem}
                atomic_json(self.run/f"settled-{uid}.json",self.report)
                self.event("physical_settle",**self.report)
                nav.quiet=None
                if (result.status==GoalStatus.STATUS_SUCCEEDED and not problem and final
                        and self.report["pose_error_m"]<=.10 and self.report["yaw_error_rad"]<=.15):
                    if plan["kind"]=="inspection":
                        self.phase="arrived"
                        self.notice="已到达观察位并停稳。"
                    else:
                        self.phase="arrived"
                        self.notice="已到达目标并停稳。"
                else:
                    self.invalidate("已停稳。前方路线不再安全，请重新计算。" if problem and "障碍" in problem
                                    else "已停稳，请从当前位置重新核对路线。")
                    self.phase="review_required"
                return
        nav.quiet=None
        if not self.latched():
            request_stop(self.run,self.meta)
            raise RequestError("未能确认物理停稳，已请求安全停止。")

    def run_loop(self):
        while True:
            self.session_tick()
            if self.pending:
                ticket,self.pending=self.pending,None
                try:
                    self.navigate(ticket)
                except (PlanningError,ValueError,OSError) as exc:
                    self.event("navigation_error",detail=str(exc),uuid=self.active)
                    if self.active:
                        self.permit(self.active,False)
                        request_stop(self.run,self.meta)
                    else:
                        self.invalidate("当前任务未能执行，请检查状态后重新计算。")
                        self.phase="review_required"
                finally:
                    self.nav.stop_watching_executed_path()


def serve(nav):
    bench=Workbench(nav)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                request=json.loads(self.rfile.readline(8192))
                if request.get("op")=="stop" and request.get("run_id")==bench.run.name:
                    token,first=request_stop(bench.run,bench.meta)
                    response={"ok":True,"request_id":token,"new":first}
                else:
                    result=Future()
                    bench.waiting.put((request,result))
                    response=result.result(timeout=28)
                self.wfile.write((json.dumps(response,ensure_ascii=False)+"\n").encode())
            except (OSError,ValueError,TimeoutError):
                return

    with socketserver.ThreadingUnixStreamServer(str(nav.run/"operator.sock"),Handler) as server:
        server.daemon_threads=True
        Thread(target=server.serve_forever,daemon=True).start()
        try:
            bench.run_loop()
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            bench.log.close()


if __name__=="__main__":
    with LiveNav() as navigator:
        serve(navigator)
