"""Read-only Nav2 action client. Only ComputePath actions are registered."""

import math
import time

from planning import NoPath, PlanningError


class RosPlanner:
    def __init__(self, contract):
        import rclpy
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import ComputePathThroughPoses, ComputePathToPose
        from nav_msgs.msg import OccupancyGrid
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self.contract = contract
        self.ros = rclpy
        self.PoseStamped = PoseStamped
        self.succeeded = GoalStatus.STATUS_SUCCEEDED
        self.latest_map = None
        rclpy.init(args=[])
        self.node = Node("w26707_preview", parameter_overrides=[Parameter("use_sim_time", value=True)])
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.single = (ComputePathToPose, ActionClient(self.node, ComputePathToPose, "/compute_path_to_pose"))
        self.through = (ComputePathThroughPoses,
                        ActionClient(self.node, ComputePathThroughPoses, "/compute_path_through_poses"))

    def close(self):
        self.node.destroy_node()
        self.ros.try_shutdown()

    def on_map(self, message):
        self.latest_map = message

    def require_map(self, map_id):
        self.ros.spin_once(self.node, timeout_sec=0.15)
        sources = self.node.get_publishers_info_by_topic("/map")
        if len(sources) != 1 or sources[0].node_name != "slam_toolbox":
            raise PlanningError("ROS 图中未确认唯一的 SLAM 地图发布者")
        msg = self.latest_map
        if msg is None or msg.header.frame_id != "map":
            raise PlanningError("Nav2 预览节点尚未收到 map 坐标系下的 OccupancyGrid")
        t = msg.header.stamp
        age_ns = self.node.get_clock().now().nanoseconds - (t.sec * 10**9 + t.nanosec)
        if not 0 <= age_ns <= 15 * 10**9:
            raise PlanningError("Nav2 预览节点的地图时间戳已过期")
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        metadata = self.contract.MapInfo(info.width, info.height, info.resolution, p.x, p.y, yaw)
        if self.contract.compute_map_id(metadata, msg.data) != map_id:
            raise PlanningError("ROS 和 8848 的地图版本不同，请刷新后重试")

    def stamped(self, pose):
        msg = self.PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(pose.x), float(pose.y)
        msg.pose.orientation.z = math.sin(pose.yaw / 2)
        msg.pose.orientation.w = math.cos(pose.yaw / 2)
        return msg

    def result(self, future, timeout):
        self.ros.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done() or future.exception() is not None:
            raise PlanningError("Nav2 路径预览未在时限内返回")
        return future.result()

    def compute(self, map_id, start, goals, deadline):
        if time.monotonic() >= deadline:
            raise PlanningError("本次路线规划超时")
        self.require_map(map_id)
        if len(goals) == 1:
            action, client = self.single
            goal = action.Goal()
            goal.goal = self.stamped(goals[0])
        else:
            action, client = self.through
            goal = action.Goal()
            goal.goals = [self.stamped(pose) for pose in goals]
        goal.start = self.stamped(start)
        goal.use_start = True
        if not client.wait_for_server(timeout_sec=0.8):
            raise PlanningError("Nav2 路径计算 Action 未就绪")
        handle = self.result(client.send_goal_async(goal), 1.6)
        if not handle.accepted:
            raise PlanningError("Nav2 拒绝路径预览请求")
        try:
            wait = min(3.5, max(0.0, deadline - time.monotonic()))
            wrapped = self.result(handle.get_result_async(), wait)
        except PlanningError:
            handle.cancel_goal_async()
            raise
        if wrapped.status != self.succeeded or wrapped.result.error_code:
            code = wrapped.result.error_code
            if code in {203, 204, 205, 206, 208, 303, 304, 305, 306, 308}:
                raise NoPath(f"Nav2 无可达路径（{code}）")
            raise PlanningError(f"Nav2 路径计算失败（状态 {wrapped.status}，错误码 {code}）")
        path = wrapped.result.path
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if path.header.frame_id != "map" or not points or len(points) > 50000:
            raise PlanningError("Nav2 返回的路径为空、过长或坐标系有误")
        if any(not math.isfinite(v) for point in points for v in point):
            raise PlanningError("Nav2 返回无效的路径坐标")
        if math.dist(points[0], start.xy()) > 0.25 or math.dist(points[-1], goals[-1].xy()) > 0.25:
            raise NoPath("Nav2 路线起终点偏差超过 0.25 米")
        self.require_map(map_id)
        return points

