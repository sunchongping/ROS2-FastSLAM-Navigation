from enum import Enum, auto
from typing import Optional
from copy import deepcopy
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan, PointCloud2
import numpy as np
from slam_utils.config import default_config_path, load_config, resolve_relative_path
from slam_utils.logging_utils import Log
from slam_utils.map_io import load_pickle_map
from .path_follower import PathFollower
from slam_utils.types import Pose2D
from .localization import LocalizationModule
from .planner import PathPlanner
from .utils import pose_from_geometry, is_at_goal


class ControlState(Enum):
    IDLE = auto()
    MOVING = auto()
    PLANNING = auto()
    OBSTACLE = auto()


class NavigationNode(Node):
    """
    ROS2 navigation node wiring localization, planning, and control
    Inputs: Map, odometry, scan, and goal topics plus config
    Outputs: Publishes cmd_vel, path, particles, and pose estimates.
    """

    def __init__(self):
        super().__init__("navigation_node")
        self.log = Log(self.get_logger(), "nav")            # 日志包装器，"nav" 是日志前缀标签
        self.control_state = ControlState.IDLE              # 导航状态机当前状态：IDLE / MOVING / PLANNING / OBSTACLE
        self.initial_map: OccupancyGrid = None              # 从 /static_map 话题收到的静态地图（FastSLAM 建的，不随时间变）
        self.current_pose: Pose2D = None                    # AMCL 定位模块估计的机器人当前位姿 (x, y, θ)
        self.goal: Pose2D = None                            # RViz 点击 /goal_pose 发来的导航目标点
        self.last_odom: Odometry = None                     # 最近一帧里程计消息（定位模块吃的运动增量输入）
        self.last_scan: LaserScan = None                    # 最近一帧激光扫描消息（定位模块 + 障碍物检测用）
        self.dynamic_obstacles: Optional[np.ndarray] = None # 动态障碍物热力图（长度=地图格子数，值 0-100），叠加到静态地图上
        self.last_decay_time = None                         # 动态障碍物热力图上次指数衰减的时间戳

        default_cfg = default_config_path("navigation_pkg", "navigation_config.py")
        cfg_path_param = self.declare_parameter("config_path", str(default_cfg)).value
        self.config, self.config_path = load_config(cfg_path_param, default_cfg)

        self.replan_period = self.config["obstacle"].get("replan_period_sec", 2.0)
        self.last_replan_time = rclpy.time.Time(
            seconds=0, clock_type=self.get_clock().clock_type
        )

        self.map_path = resolve_relative_path(
            self.config["map"]["map_file_name"], self.config_path
        )

        self.map_frame = self.config["map"]["frame_id"]

        self.localizer = LocalizationModule(
            num_particles=self.config["localization"]["num_particles"],
            motion_noise=self.config["localization"]["motion_noise"],
            likelihood_sigma_scale=self.config["localization"][
                "likelihood_sigma_scale"
            ],
            angle_offset=self.config["robot"].get("angle_offset"),
        )

        self.planner = PathPlanner(
            frame_id=self.map_frame,
            occupancy_threshold=self.config["planning"]["occupancy_threshold"],
            upsample_factor=self.config["planning"]["upsample_factor"],
            likelihood_sigma_scale=self.config["localization"]["likelihood_sigma_scale"],
        )

        self.follower = PathFollower(
            lookahead=self.config["control"]["lookahead_dist"],
            max_linear=self.config["control"]["max_linear"],
            max_angular=self.config["control"]["max_angular"],
        )

        # ---- 发布者 ----
        self.cmd_pub = self.create_publisher(
            Twist, self.config["topics"]["cmd_vel"], 10
        )                                        # → /cmd_vel 速度指令
        self.path_pub = self.create_publisher(
            NavPath, self.config["topics"]["path"], 10
        )                                        # → /planned_path 规划路径
        self.particles_pub = self.create_publisher(
            PointCloud2, self.config["topics"]["particles"], 10
        )                                        # → /particle_cloud 粒子云
        self.pose_estimate_pub = self.create_publisher(
            PoseStamped, self.config["topics"]["pose_estimate"], 10
        )                                        # → /particle_pose 融合位姿

        # ---- 订阅者 ----
        map_qos = QoSProfile(depth=1)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL  # DDS Latch，地图只发一次

        self.map_sub = self.create_subscription(
            OccupancyGrid, self.config["topics"]["map"], self.map_callback, map_qos
        )                                        # ← /static_map 静态地图

        self.create_subscription(
            PoseWithCovarianceStamped,
            self.config["topics"]["initial_pose"],
            self.initial_pose_callback,
            10,
        )                                        # ← /initialpose RViz 初始位姿

        self.create_subscription(
            PoseStamped, self.config["topics"]["goal_pose"], self.goal_callback, 10
        )                                        # ← /goal_pose 导航目标

        self.create_subscription(
            Odometry, self.config["topics"]["odom"], self.odom_callback, 10
        )                                        # ← /calc_odom 里程计

        self.create_subscription(
            LaserScan, self.config["topics"]["scan"], self.scan_callback, 10
        )                                        # ← /scan 激光

        update_rate_hz = float(self.config["timing"]["update_rate_hz"])
        timer_period = 1.0 / update_rate_hz if update_rate_hz > 0.0 else 0.1
        self.timer = self.create_timer(timer_period, self.step)

    def map_callback(self, msg: OccupancyGrid):
        self.planner.set_map(msg)
        self.localizer.set_map(msg)
        self.initial_map = msg
        self._initialize_dynamic_obstacles(msg)
        self.aggregated_map = self._build_aggregated_map()
        self.log.info("Received map message")

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        pose = pose_from_geometry(msg.pose.pose)
        self.localizer.set_initial_pose(msg)
        self.current_pose = pose
        self.log.info(
            f"Initial pose set to x={pose.x:.2f}, y={pose.y:.2f}, theta={pose.theta:.2f}"
        )

    def goal_callback(self, msg: PoseStamped):
        goal = pose_from_geometry(msg.pose)
        self.goal = goal
        self.log.info(
            f"Goal received x={goal.x:.2f}, y={goal.y:.2f}, theta={goal.theta:.2f}"
        )

    def odom_callback(self, msg: Odometry):
        self.last_odom = msg
        self.localizer.handle_odometry(msg)
        self._publish_localization_viz(msg.header.stamp)

    def scan_callback(self, msg: LaserScan):
        self.last_scan = msg
        self.localizer.handle_scan(msg)
        self._publish_localization_viz(msg.header.stamp)

    def step(self):
        if self.control_state == ControlState.IDLE:
            self.idle_step()
            return
        if self.control_state == ControlState.MOVING:
            self.moving_step()
            return
        if self.control_state == ControlState.PLANNING:
            self.planning_step()
            return

    def idle_step(self):
        if (
            self.initial_map is not None
            and self.current_pose is not None
            and self.goal is not None
        ):
            self.control_state = ControlState.PLANNING
            self.aggregated_map = self._build_aggregated_map()

    def planning_step(self):
        self._decay_dynamic_obstacles()
        self.aggregated_map = self._build_aggregated_map()
        self.planner.set_map(self.aggregated_map)
        self.path = self.planner.plan(self.current_pose, self.goal)
        self._publish_path_if_available()
        self.control_state = ControlState.MOVING

    def moving_step(self):
        self.current_pose = self.localizer.get_pose()

        if self.goal and is_at_goal(
            self.current_pose, self.goal, self.config["planning"]["goal_tolerance"]
        ):
            self.control_state = ControlState.IDLE
            self.cmd_pub.publish(Twist())
            return

        if self.last_scan:
            self.handle_new_obstacle()

        cmd = self.follower.compute_cmd(self.current_pose, self.path)
        cmd = self._apply_obstacle_slowdown(cmd)
        self.cmd_pub.publish(cmd)

        self.aggregated_map = self._build_aggregated_map()

    def handle_new_obstacle(self):
        self._decay_dynamic_obstacles()
        current_time = self.get_clock().now()
        time_since_last = (current_time - self.last_replan_time).nanoseconds / 1e9
        if time_since_last < self.replan_period:
            return

        robot_pose = [
            self.current_pose.x,
            self.current_pose.y,
            self.current_pose.theta,
        ]

        xs, ys = self.localizer.robot.scan_refererence(
            np.array(self.last_scan.ranges),
            self.last_scan.range_min,
            self.last_scan.range_max,
            self.last_scan.angle_min,
            self.last_scan.angle_increment,
            robot_pose,
        )

        info = self.initial_map.info
        ix = np.floor((xs - info.origin.position.x) / info.resolution).astype(int)
        iy = np.floor((ys - info.origin.position.y) / info.resolution).astype(int)

        valid = (ix >= 0) & (ix < info.width) & (iy >= 0) & (iy < info.height)
        indices = iy[valid] * info.width + ix[valid]

        map_data = np.array(self.initial_map.data)
        new_obs_indices = indices[
            map_data[indices] < self.config["planning"]["occupancy_threshold"]
        ]

        if new_obs_indices.size > 0:
            self.log.info("New obstacles detected. Aggregating and replanning.")

            if self.dynamic_obstacles is None or self.dynamic_obstacles.size != map_data.size:
                self._initialize_dynamic_obstacles(self.initial_map)

            self.dynamic_obstacles[new_obs_indices] = 100.0
            self.aggregated_map = self._build_aggregated_map()

            self.control_state = ControlState.PLANNING
            self.last_replan_time = current_time
            return

    def _publish_path_if_available(self):
        if not self.path:
            return
        path_msg = self.planner.as_path_msg(self.path)
        path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path_msg)

    def _publish_localization_viz(self, stamp):
        pointcloud_msg, pose_stamped = self.localizer.consume_visualization(
            self.map_frame, stamp
        )
        if pointcloud_msg:
            self.particles_pub.publish(pointcloud_msg)
        if pose_stamped:
            self.pose_estimate_pub.publish(pose_stamped)

    def _initialize_dynamic_obstacles(self, map_msg: OccupancyGrid):
        size = int(map_msg.info.width) * int(map_msg.info.height)
        self.dynamic_obstacles = np.zeros(size, dtype=np.float32)
        self.last_decay_time = self.get_clock().now()

    def _decay_dynamic_obstacles(self):
        if self.dynamic_obstacles is None or self.last_decay_time is None:
            return
        now = self.get_clock().now()
        dt = (now - self.last_decay_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        decay_rate = max(0.0, float(self.config["obstacle"].get("decay_per_sec", 0.0)))
        if decay_rate <= 0.0:
            self.last_decay_time = now
            return
        decay_factor = math.exp(-decay_rate * dt)
        self.dynamic_obstacles *= decay_factor
        self.last_decay_time = now

    def _build_aggregated_map(self) -> OccupancyGrid:
        if self.initial_map is None:
            return None

        base = deepcopy(self.initial_map)
        if self.dynamic_obstacles is None:
            return base

        static_data = np.array(base.data, dtype=np.int16)
        dynamic = self.dynamic_obstacles
        if dynamic.size != static_data.size:
            return base

        dynamic_int = np.clip(np.rint(dynamic), 0, 100).astype(np.int16)
        unknown_mask = static_data == -1

        merged = static_data.copy()
        merged[~unknown_mask] = np.maximum(merged[~unknown_mask], dynamic_int[~unknown_mask])
        merged[unknown_mask] = np.where(dynamic_int[unknown_mask] > 0, dynamic_int[unknown_mask], -1)

        merged = np.clip(merged, -1, 100)
        base.data = merged.astype(int).tolist()
        return base

    def _apply_obstacle_slowdown(self, cmd: Twist) -> Twist:
        """Scale linear speed based on nearest observed obstacle; never fully stop."""
        if self.last_scan is None:
            return cmd

        min_dist_cfg = float(self.config["control"].get("slowdown_min_distance", 0.0))
        max_dist_cfg = float(self.config["control"].get("slowdown_max_distance", 0.0))
        min_scale = float(self.config["control"].get("slowdown_min_scale", 0.2))

        if max_dist_cfg <= min_dist_cfg or max_dist_cfg <= 0.0:
            return cmd

        ranges = np.array(self.last_scan.ranges)
        valid = (ranges > self.last_scan.range_min) & (ranges < self.last_scan.range_max)
        if not np.any(valid):
            return cmd

        nearest = float(np.min(ranges[valid]))
        if nearest >= max_dist_cfg:
            return cmd

        if nearest <= min_dist_cfg:
            scale = min_scale
        else:
            alpha = (nearest - min_dist_cfg) / (max_dist_cfg - min_dist_cfg)
            scale = min_scale + alpha * (1.0 - min_scale)

        slowed = Twist()
        slowed.linear.x = cmd.linear.x * scale
        slowed.angular.z = cmd.angular.z
        return slowed


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
