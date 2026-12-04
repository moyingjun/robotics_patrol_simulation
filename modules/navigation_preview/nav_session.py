"""Adapt existing ROS planning, map and observation code to a live workbench session."""
from dataclasses import asdict
from hashlib import sha256
from math import atan2, cos, dist, hypot, pi, sin
from pathlib import Path
import sys
from time import monotonic

import cv2
import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.srv import GetCostmap
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import TransformException

from shared import ARTIFACTS, P2, read_json
from gt_tail import complete_rows, seek_tail
sys.path.insert(0, str(P2))
from dynamic_explore import Explorer, Grid, MapInfo, NoPath, Pose, swept, yaw, compute_map_id
from viewpoints import Geometry
from w266_stop_control import MAX_GAP, QUIET_SECONDS, QuietWindow


def grid_from_cost(raw):
    size, origin = raw.metadata, raw.metadata.origin
    if raw.header.frame_id != "map":
        raise NoPath("代价图参考系暂未匹配。")
    info = MapInfo(size.size_x,size.size_y,size.resolution,origin.position.x,origin.position.y,yaw(origin.orientation))
    return Grid(info,np.asarray(raw.data).reshape(info.height,info.width),lambda value:value>=254)


def pts(path, step=.05):
    points = [path[0]]
    for a,b in zip(path,path[1:]):
        count = max(1,int(np.ceil(dist(a,b)/step)))
        points.extend((a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count) for i in range(1,count+1))
    return np.asarray(points,dtype=float)


def clear_samples(points,grid,radius,check_center):
    """Vectorize the frozen circle-versus-cell check without changing the swept distance."""
    origin=grid.info.origin
    angle=origin[2]
    delta=points-np.asarray(origin[:2])
    x=delta[:,0]*cos(angle)+delta[:,1]*sin(angle)
    y=-delta[:,0]*sin(angle)+delta[:,1]*cos(angle)
    resolution=grid.info.resolution
    w,h=grid.info.width,grid.info.height
    if not np.all(np.minimum.reduce((x,y,w*resolution-x,h*resolution-y))>=radius):
        return False
    i,j=np.floor(x/resolution).astype(int),np.floor(y/resolution).astype(int)
    if check_center and np.any(grid.data[j,i]>=253):
        return False
    radius_cells=int(np.ceil(radius/resolution))
    ox,oy=np.meshgrid(np.arange(-radius_cells,radius_cells+1),np.arange(-radius_cells,radius_cells+1))
    u,v=i[:,None]+ox.ravel(),j[:,None]+oy.ravel()
    dx=np.maximum(0,np.maximum(u*resolution-x[:,None],x[:,None]-(u+1)*resolution))
    dy=np.maximum(0,np.maximum(v*resolution-y[:,None],y[:,None]-(v+1)*resolution))
    touched=dx*dx+dy*dy<=radius*radius
    return not np.any(touched & grid.blocked(grid.data[np.clip(v,0,h-1),np.clip(u,0,w-1)]))


def live_sweep(path,grid,cost):
    spacing=min(grid.info.resolution,cost.info.resolution)/2
    points=pts(path,spacing)
    radius=.22+.05+spacing/2
    return clear_samples(points,grid,radius,False) and clear_samples(points,cost,radius,True)


EXECUTED_PLAN = "/w213a/executed_plan"


class LiveNav(Explorer):
    def __enter__(self):
        self.static = self.info = self.version = self.map_read = None
        self.scan = None
        self.scan_at = self.camera_at = self.pose_at = 0.0
        self.camera_stamp = self.pose_stamp = None
        self.plan_counter = 0
        self.plan = None
        self.plan_sub=None
        self.map_source=False
        self.plan_source=False
        self.planner_gid=None
        self.graph_at=0.0
        self.velocity = None
        self.quiet = None
        self.cost_pending = None
        self.cost_requested = 0.0
        self.cost_time = 0.0
        super().__enter__()
        self.refresh()
        self.node.create_subscription(LaserScan,"/scan",self.read_scan,qos_profile_sensor_data)
        self.node.create_subscription(Image,"/inspection/camera/image",self.read_camera,qos_profile_sensor_data)
        self.node.create_subscription(Odometry,"/odom",self.read_odom,qos_profile_sensor_data)
        self.node.create_subscription(Twist,"/cmd_vel",self.read_cmd,qos_profile_sensor_data)
        self.gt = (self.run/"gt.jsonl").open("rb")
        seek_tail(self.gt)
        scene_root = ARTIFACTS/"inventory_mapping"
        scene = read_json(scene_root/"config/scene_resolved.json")
        stations = read_json(scene_root/"routes/w257_patrol_slam.json")
        self.geometry = Geometry(scene,"SCN-A")
        self.fixed = {row["target"]:row for row in stations["stations"]}
        self.datum = [scene["map_offset"]["x"],scene["map_offset"]["y"],0]
        self.catalog = {
            "datum":self.datum,
            "home": {"x":stations["home"]["map"][0],"y":stations["home"]["map"][1],"yaw":stations["home"]["yaw"]},
            "racks": [{"id": row["rack_id"], "map": [row["pose_world_m"][i]+self.datum[i] for i in range(2)],
                       "yaw":row["yaw_rad"],"width":1.0,"depth":2.4}
                      for row in scene["racks"]],
            "slots": [{"id":row["slot_id"],"rack":row["rack_id"],"level":row["level"],
                       "map":[row["reference_pose_world_m"][i]+self.datum[i] for i in range(2)]}
                      for row in scene["slots"]],
        }
        return self

    def __exit__(self,*args):
        if hasattr(self,"gt"):
            self.gt.close()
        super().__exit__(*args)

    def receive(self,msg):
        super().receive(msg)
        g=msg.info
        if msg.header.frame_id!="map" or len(msg.data)!=g.width*g.height:
            self.static=self.version=None
            return
        info=MapInfo(g.width,g.height,g.resolution,g.origin.position.x,g.origin.position.y,yaw(g.origin.orientation))
        version=compute_map_id(info,msg.data)
        if version==self.version:
            return
        data=np.asarray(msg.data).reshape(g.height,g.width)
        self.info,self.version=info,version
        self.static=Grid(info,data,lambda value:value!=0)
        self.map_read={"origin":list(info.origin),"width":g.width,"height":g.height,"resolution":g.resolution,
                       "version":version,"frame":"map","cells":data.ravel().tolist()}

    def position(self):
        try:
            tf=self.tf.lookup_transform("map","base_footprint",Time())
        except TransformException:
            return None
        stamp=tf.header.stamp.sec*10**9+tf.header.stamp.nanosec
        if self.pose_stamp is None or stamp>self.pose_stamp:
            self.pose_stamp,self.pose_at=stamp,monotonic()
        t=tf.transform
        return Pose(t.translation.x,t.translation.y,yaw(t.rotation))

    def read_scan(self, scan):
        stamp=Time.from_msg(scan.header.stamp)
        try:
            tf=self.tf.lookup_transform("map",scan.header.frame_id,stamp).transform
        except TransformException:
            try:
                latest=self.tf.lookup_transform("map",scan.header.frame_id,Time())
            except TransformException:
                return
            if abs(Time.from_msg(latest.header.stamp).nanoseconds-stamp.nanoseconds)>100_000_000:
                return
            tf=latest.transform
        ranges=np.asarray(scan.ranges)[::2]
        mask=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<scan.range_max-.015)
        angles=scan.angle_min+np.arange(len(ranges))*2*scan.angle_increment+yaw(tf.rotation)
        xy=np.stack((tf.translation.x+ranges[mask]*np.cos(angles[mask]),
                     tf.translation.y+ranges[mask]*np.sin(angles[mask])),axis=1)
        self.scan_at=monotonic()
        self.scan=xy

    def read_camera(self,msg):
        now=monotonic()
        if now-self.camera_at<.24 or msg.encoding not in {"rgb8","bgr8","rgba8","bgra8"}:
            return
        channels=4 if len(msg.encoding)==5 else 3
        frame=np.frombuffer(bytes(msg.data),np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels]
        frame=frame.reshape(msg.height,msg.width,channels)
        if msg.encoding!="bgr8":
            frame=cv2.cvtColor(frame,{"rgb8":cv2.COLOR_RGB2BGR,"rgba8":cv2.COLOR_RGBA2BGR,
                                      "bgra8":cv2.COLOR_BGRA2BGR}[msg.encoding])
        ok,data=cv2.imencode(".jpg",cv2.resize(frame,(640,360)),[cv2.IMWRITE_JPEG_QUALITY,80])
        if ok:
            temp=self.run/"camera.tmp"
            temp.write_bytes(data.tobytes())
            temp.replace(self.run/"camera.jpg")
            self.camera_at=now
            self.camera_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9

    def read_path(self,msg):
        if not self.plan_source or msg.header.frame_id!="map" or not msg.poses:
            return
        self.plan_counter+=1
        self.plan=(self.plan_counter,[(p.pose.position.x,p.pose.position.y) for p in msg.poses],monotonic(),
                   msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)

    def plan_publishers(self):
        endpoints=self.node.get_publishers_info_by_topic(EXECUTED_PLAN)
        if len(endpoints)!=1 or (endpoints[0].node_namespace,endpoints[0].node_name)!=("/","planner_server"):
            return None
        return bytes(endpoints[0].endpoint_gid)

    def watch_executed_path(self):
        # Volatile subscription begins only after preview and confirmation computations returned.
        self.plan=None
        self.plan_source=False
        self.plan_sub=self.node.create_subscription(NavPath,EXECUTED_PLAN,self.read_path,10)
        deadline=monotonic()+4
        while monotonic()<deadline:
            self.planner_gid=self.plan_publishers()
            if self.planner_gid and self.plan_sub.get_publisher_count()==1:
                self.plan_source=True
                return True
            self.executor.spin_once(timeout_sec=.03)
        return False

    def stop_watching_executed_path(self):
        if self.plan_sub is not None:
            self.node.destroy_subscription(self.plan_sub)
            self.plan_sub=None
        self.planner_gid=None
        self.plan_source=False

    def read_cmd(self,msg):
        now=monotonic()
        self.velocity={"linear":msg.linear.x,"angular":msg.angular.z,"monotonic":now}
        if self.quiet is None:
            return
        all_values=(*[getattr(msg.linear,axis) for axis in "xyz"],*[getattr(msg.angular,axis) for axis in "xyz"])
        if any(abs(v)>1e-6 for v in all_values) or (self.zeros and now-self.zeros[-1]>MAX_GAP):
            self.quiet.reset(now)
            self.zeros=[]
        if all(abs(v)<=1e-6 for v in all_values):
            self.zeros.append(now)

    def read_odom(self,msg):
        if self.quiet is None:
            return
        vel=msg.twist.twist
        stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        self.quiet.on_odom(monotonic(),stamp,hypot(vel.linear.x,vel.linear.y,vel.linear.z),
                           hypot(vel.angular.x,vel.angular.y,vel.angular.z))

    def begin_settle(self):
        self.quiet=QuietWindow()
        self.quiet.reset(monotonic())
        self.zeros=[]
        seek_tail(self.gt)

    def settled(self):
        for row in complete_rows(self.gt):
            xyz=row["xyz"]
            q=type("Quaternion",(),{k:row["q"].get(k,0) for k in "xyzw"})
            self.quiet.on_gt(row["monotonic"],{"x":xyz.get("x",0),"y":xyz.get("y",0),"yaw_rad":yaw(q)})
        now=monotonic()
        proof=self.quiet.confirm(now)
        if not proof or len(self.zeros)<2 or now-self.zeros[-1]>MAX_GAP:
            return None
        start=max(self.quiet.since,self.quiet.odom[0][0],self.quiet.gt[0][0],self.zeros[0])
        end=min(self.quiet.odom[-1][0],self.quiet.gt[-1][0],self.zeros[-1])
        if end-start>=QUIET_SECONDS and max((b-a for a,b in zip(self.zeros,self.zeros[1:])),default=0)<=MAX_GAP:
            return {**proof,"joint_window_s":end-start,"cmd_samples":len(self.zeros),
                    "joint_start":start,"joint_end":end,"gt_final":list(self.quiet.gt[-1][1:])}
        return None

    def tick_cost(self):
        now=monotonic()
        if now-self.graph_at>=.45:
            self.map_source=[e.node_name for e in self.node.get_publishers_info_by_topic("/map")]==["map_server"]
            self.plan_source=bool(self.planner_gid and self.plan_publishers()==self.planner_gid)
            self.graph_at=now
        if self.cost_pending is not None and self.cost_pending.done():
            raw=self.cost_pending.result()
            if raw:
                self.cost=grid_from_cost(raw.map)
                self.cost_time=now
            self.cost_pending=None
        if self.cost_pending is None and now-self.cost_requested>=.36:
            self.cost_pending=self.cost_client.call_async(GetCostmap.Request())
            self.cost_requested=now

    def fresh(self):
        now=monotonic()
        return (self.static is not None and self.map_source and 0<=now-self.graph_at<.85
                and 0<=now-self.pose_at<.85
                and self.scan is not None and 0<=now-self.scan_at<.90)

    def collision(self, points):
        return bool(len(self.scan) and np.min(cKDTree(self.scan).query(points)[0])<.30)

    def route(self,start,goal):
        if self.check(goal):
            raise NoPath("目标周围空间不足，或位置位于未知区、障碍内或图外。")
        segments=self.leg(start,goal)
        path=[start.xy(),*segments,goal.xy()]
        if not swept(path,self.static,self.cost) or self.collision(pts(path)):
            raise NoPath("路线经过障碍或未确认可通行的区域。")
        return segments

    def observation(self,start,identifier):
        slots=[s["id"] for s in self.catalog["slots"] if identifier in (s["id"],s["rack"])]
        if not slots:
            raise NoPath("没有找到这组货位。")
        accepted, decisions=self.geometry.generate(self,slots,self.fixed)
        choices=[option for variants in accepted.values() for option in variants if set(slots)<=set(option["coverage"])]
        scored=sorted(choices,key=lambda v:(dist(v["map"],start.xy()),-min(x["quality"] for x in v["coverage"].values())))
        for view in scored[:26]:
            goal=Pose(*view["map"],view["yaw"])
            try:
                route=self.route(start,goal)
            except NoPath:
                continue
            return goal,route,{"target":identifier,"slots":slots,"viewpoint":view,"generated":len(decisions),
                               "covering_candidates":len(choices)}
        raise NoPath("暂时没有能安全到达并看清这些货位的观察点。")
