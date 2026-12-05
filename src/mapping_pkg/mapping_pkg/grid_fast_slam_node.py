import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from enum import Enum, auto
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
from custom_msgs.msg import DeltaOdom
from slam_utils.config import default_config_path, load_config
from slam_utils.logging_utils import Log
from slam_utils.geometry import yaw_to_quaternion, normalize_angle
from slam_utils.types import MotionDelta, Pose2D
import mapping_cpp_core

class MappingState(Enum):
    INIT = auto()
    WAITING_FOR_SCAN = auto()
    RUNNING = auto()
    ERROR = auto()


class MappingStateMachine:
    """Track readiness for SLAM outputs
    Inputs: Scan notifications and tick calls;
      Outputs: Boolean flags for when publishing is allowed."""

    def __init__(self):
        self.state = MappingState.INIT
        self._seen_scan = False

    def note_scan(self):
        self._seen_scan = True
        if self.state in (MappingState.INIT, MappingState.WAITING_FOR_SCAN):
            self.state = MappingState.RUNNING

    def tick(self, has_scan: bool) -> bool:
        if self.state == MappingState.INIT:
            self.state = MappingState.WAITING_FOR_SCAN
            return False

        if self.state == MappingState.WAITING_FOR_SCAN:
            return False

        if self.state == MappingState.RUNNING and has_scan:
            return True

        return False

    def mark_error(self):
        self.state = MappingState.ERROR


class GridFastSLAMNode(Node):
    """
    Run grid FastSLAM as a ROS2 node
    Inputs: Delta odometry, laser scans, and config parameters
    Outputs: Publishes occupancy grid, pose, and path topics.
    """

    def __init__(self):
        super().__init__("GridFastSLAMNode")

        # 初始化顺序：日志 → 配置 → ROS 接口 → C++ 核心引擎 → 状态机
        self._set_up_logger()          # 1. 建 Log 包装器，之后所有 self.log.info/warning 都走它
        self._set_up_config()          # 2. 从 config.py 读粒子数、噪声、地图分辨率等参数到 self.config
        self._set_up_interface()       # 3. 订阅 /delta /scan，发布 /map /pose /path
        self._set_up_core()            # 4. 构造 mapping_cpp_core.FastSlamCore（240 粒子、C++ 引擎）
        self._set_up_state_machine()   # 5. 创建定时器（触发 publish_callback）+ MappingStateMachine 实例

        # 扫描数据 & 轨迹的运行时状态
        self.current_scan = None       # 最近一次收到的 LaserScan 消息（publish_callback 用它判断 has_scan）
        self.scan_count = 0            # 累计处理的 scan 帧数（日志节流用，每 N 帧打一条日志）
        self.path_points = []          # PoseStamped 列表，存已发布的位姿，拼成 Path 话题

        self.log.info(
            f"GridFastSLAM initialized with {int(self.config['slam']['num_particles'])} particles using config {self.config_path_used}"
        )

    def _set_up_logger(self):
        self.log = Log(self.get_logger(), "mapping")

    def _set_up_config(self):
        default_path = default_config_path("mapping_pkg", "config.py")
        config_path_param = self.declare_parameter(
            "config_path", str(default_path)
        ).value
        self.config, self.config_path_used = load_config(
            config_path_param, default_path
        )

    def _set_up_interface(self):
        # ---------- 订阅输入 ----------
        self.create_subscription(DeltaOdom, "/delta", self.delta_callback, 10)
            # DeltaOdom: 运动增量, 字段 dr1(到达弧旋转) + dt(平移) + dr2(离开弧旋转)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
            # LaserScan: 激光扫描, 字段 ranges(距离数组) + angle_min/increment/range_min/max

        # ---------- 发布输出 ----------
        # /map 用 TRANSIENT_LOCAL: 发布者断开后订阅者(如导航 map_server)仍能拿到最后一帧地图
        map_qos = QoSProfile(depth=10)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
            # OccupancyGrid: 栅格地图, 字段 resolution + width/height + data(每格占用概率)
        self.pose_pub = self.create_publisher(PoseStamped, "/grid_fastslam_robot_pose", 10)
            # PoseStamped: 权重最大粒子的机器人位姿 (x, y, θ)
        self.path_pub = self.create_publisher(NavPath, "/grid_fastslam_path", 10)
            # NavPath: 机器人走过的历史轨迹折线, 用于 RViz 显示蓝线

    def _set_up_core(self):
        # ---------- 从 config 提取本地变量 ----------
        initial_pose = self._parse_initial_pose(self.config)        # Pose2D(x=0.0, y=0.0, theta=0.0)，所有粒子的初始位姿，地图原点
        grid_size = int(self.config["grid"]["size"])                # 200，地图格子数（宽高相同，正方形）
        grid_resolution = float(self.config["grid"]["resolution"])  # 0.065 米/格，每格物理边长 6.5cm
        half_extent = 0.5 * grid_size * grid_resolution             # 6.5 米，地图半幅物理范围 = 0.5 × 200 × 0.065
        origin_x = -half_extent                                     # -6.5 米，地图左下角 x（物理坐标最小 x）
        origin_y = -half_extent                                     # -6.5 米，地图左下角 y（物理坐标最小 y）

        # ---------- 构造 C++ FastSLAM 核心引擎 ----------
        # 参数顺序（共 21 个）：
        self.core = mapping_cpp_core.FastSlamCore(
            # --- 粒子滤波器参数 ---
            int(self.config["slam"]["num_particles"]),   # ① 240，粒子数量，越多越准但越慢
            # --- 栅格地图参数 ---
            grid_size,                                     # ② 200，地图格子数（边长）
            grid_resolution,                               # ③ 0.065，地图分辨率（米/格）
            origin_x,                                      # ④ -6.5，地图原点 x（物理坐标）
            origin_y,                                      # ⑤ -6.5，地图原点 y（物理坐标）
            # --- 激光传感器似然模型参数（Beam Model）---
            float(self.config["sensor_model"]["z_hit"]),  # ⑥ 0.9，正确距离的权重（似然峰值）
            float(self.config["sensor_model"]["z_rand"]), # ⑦ 0.4，全局随机噪声权重（意外射线）
            float(self._prob_to_log_odds(self.config["sensor_model"]["occ_prob"])),  # ⑧ log-odds(0.9) ≈ 2.197，占据格子的对数几率增量
            float(self._prob_to_log_odds(self.config["sensor_model"]["free_prob"])), # ⑨ log-odds(0.4) ≈ -0.405，空闲格子的对数几率增量
            float(self.config["sensor_model"]["l_min"]),  # ⑩ -10.0，log-odds 下限（地图值截断下界）
            float(self.config["sensor_model"]["l_max"]),  # ⑪  10.0，log-odds 上限（地图值截断上界）
            # --- 扫描处理参数（射线稀疏化 & 视野裁剪）---
            int(self.config["scan_processing"]["particle_ray_skip_max"]),    # ⑫ 20，单次 scan 每个粒子最多投射 20 条射线（性能节流）
            float(self.config["scan_processing"]["front_view_half_angle_rad"]), # ⑬ π，前视视野半角（这里 = 180° = 全向 360°）
            float(self.config["scan_processing"]["front_view_center_rad"]), # ⑭ 0.0，前视视野中心方向（0 = 机器人朝向，不偏移）
            float(self.config["scan_processing"]["ray_density_decay_power"]),# ⑮ 2.0，射线密度衰减指数（距离越远射线越多，但按指数衰减）
            int(self.config["scan_processing"]["center_ray_skip_min"]),    # ⑯ 10，视野中心至少投 10 条射线（近处不稀疏）
            float(self.config["scan_processing"]["sensor_yaw_offset_rad"]),# ⑰ 0.0，激光雷达相对机器人朝向的安装偏角（正前方 = 0）
            # --- 初始位姿 ---
            float(initial_pose.x),                           # ⑱ 0.0，所有粒子初始 x（地图原点）
            float(initial_pose.y),                           # ⑲ 0.0，所有粒子初始 y（地图原点）
            float(initial_pose.theta),                       # ⑳ 0.0，所有粒子初始朝向（θ=0 = 朝 x 轴正方向）
        )

        # ---------- 从 C++ 引擎取回地图元信息 ----------
        # grid_meta 是 (resolution, width, height, origin_x, origin_y) 五元组
        # publish_map() 直接解包这个元组填入 OccupancyGrid 消息
        self.grid_meta = self.core.grid_meta()

        # ---------- Python 层位姿跟踪变量初始化 ----------
        self.last_best_pose = initial_pose       # 跟踪"当前权重最大粒子"的位姿，每次 delta_callback 先预测更新
        self.last_update_pose = initial_pose     # _has_moved_enough() 的参考点，每次 scan_callback 更新后同步

    def _set_up_state_machine(self):
        self.timer = self.create_timer(float(self.config["timing"]["publish_period_sec"]), self.publish_callback)
        self.mapping_state = MappingStateMachine()

    


    def _prob_to_log_odds(self, p):
        p = np.clip(p, 1e-6, 1 - 1e-6)
        return np.log(p / (1.0 - p))

    def _parse_initial_pose(self, config):
        initial_pose_vals = config["slam"]["initial_pose"]
        return Pose2D(
            float(initial_pose_vals[0]),
            float(initial_pose_vals[1]),
            float(initial_pose_vals[2]),
        )

    def delta_callback(self, msg):
        odom = MotionDelta(msg.dr1, msg.dt, msg.dr2)
        try:
            self.core.predict(odom.r1, odom.t, odom.r2, self._odom_noise())
        except ValueError as exc:
            self.get_logger().warning(
                f"Skipping invalid odometry delta ({odom.r1}, {odom.t}, {odom.r2}): {exc}",
                throttle_duration_sec=5.0,
            )
            return
        self._propagate_best_pose_no_noise(odom)

    def scan_callback(self, msg):
        self.current_scan = msg
        self.scan_count += 1
        self.mapping_state.note_scan()

        if not self._has_moved_enough(self.last_best_pose):
            return
        
        if self.scan_count % int(self.config["logging"]["scan_log_every"]) == 0:
            self.log.info(f"Processed {self.scan_count} scans")

        ranges = np.array(msg.ranges, dtype=np.float32)
        self.core.process_scan(
            ranges,
            float(msg.angle_min),
            float(msg.angle_increment),
            float(msg.range_min),
            float(msg.range_max),
        )

        best_pose = self.get_best_pose()
        self.last_best_pose = best_pose
        self.last_update_pose = Pose2D(best_pose.x, best_pose.y, best_pose.theta)
        self.core.resample()

    def get_best_pose(self) -> Pose2D:
        x, y, theta = self.core.last_best_pose()
        return Pose2D(float(x), float(y), float(theta))

    def _odom_noise(self):
        return tuple(float(x) for x in self.config["slam"]["odom_noise"])

    def _propagate_best_pose_no_noise(self, odom_delta: MotionDelta):
        x_new = self.last_best_pose.x + odom_delta.t * np.cos(
            self.last_best_pose.theta + odom_delta.r1
        )
        y_new = self.last_best_pose.y + odom_delta.t * np.sin(
            self.last_best_pose.theta + odom_delta.r1
        )
        theta_new = normalize_angle(
            self.last_best_pose.theta + odom_delta.r1 + odom_delta.r2
        )
        self.last_best_pose = Pose2D(float(x_new), float(y_new), float(theta_new))

    def publish_callback(self):
        if not self.mapping_state.tick(self.current_scan is not None):
            return
        self.publish_map()
        self.publish_pose()
        self.publish_path()

    def publish_map(self):
        # ---------- 从初始化时保存的 grid_meta 解包固定元信息 ----------
        # grid_meta 是 _set_up_core() 里 core.grid_meta() 返回的五元组，只在初始化时拿一次
        # 五个值都是 config.py 写死的，运行时不变：
        resolution, width, height, origin_x, origin_y = self.grid_meta
        # resolution = 0.065 米/格（每格物理边长）
        # width      = 200（地图格子数，列数）
        # height     = 200（地图格子数，行数）
        # origin_x   = -6.5 米（地图左下角 x 坐标，= -0.5 × size × resolution）
        # origin_y   = -6.5 米（地图左下角 y 坐标）

        # ---------- 构造 ROS2 OccupancyGrid 消息 ----------
        grid_msg = OccupancyGrid()

        # header: 坐标系 + 时间戳（每次 publish 都要更新时间戳）
        grid_msg.header.frame_id = "map"          # 坐标系：全局固定的 map 坐标系（RViz 以此为参考显示）
        grid_msg.header.stamp = self.get_clock().now().to_msg()  # 当前 ROS2 时间戳

        # info: 地图几何参数（描述 data 数组怎么解释成物理地图）
        grid_msg.info.resolution = float(resolution)  # 分辨率：0.065 米/格
        grid_msg.info.width = int(width)              # 地图宽度：200 列格子
        grid_msg.info.height = int(height)            # 地图高度：200 行格子
        # origin: 地图左下角在物理世界中的位姿（data[0] 对应的物理坐标）
        grid_msg.info.origin.position.x = float(origin_x)  # -6.5 米
        grid_msg.info.origin.position.y = float(origin_y)  # -6.5 米
        grid_msg.info.origin.position.z = 0.0              # 二维地图，z=0
        grid_msg.info.origin.orientation.w = 1.0           # 单位四元数 (0,0,0,1) = 无旋转

        # ---------- 取融合后的地图数据（只读，不触发计算）----------
        # occupancy_grid_data() 返回 best_fused_.grid 的 int8 数组拷贝（长度 = width × height = 40000）
        # C++ 内部已把 log-odds 转成 ROS2 OccupancyGrid 标准值：
        #   1-100  = 确定占用（值越大越确定）
        #   0      = 确定空闲
        #   -1     = 未知（还没被激光扫描过）
        # 这个数据是 scan_callback 里 process_scan() 刚结束时融合好的：
        #   best_fused_.grid = Σ(w_i × particles_[i].grid)  所有 240 粒子的地图加权平均
        data = self.core.occupancy_grid_data()

        # pybind11 返回的可能是 numpy array 也可能是 list，转成 ROS2 要求的 Python list[int8]
        grid_msg.data = data.tolist() if hasattr(data, "tolist") else list(data)

        # ---------- 发布到 /map 话题 ----------
        # QoS: TRANSIENT_LOCAL（发布者死后最后一帧地图留存在 DDS 层给后来的订阅者用）
        #      depth=10（最多缓存 10 条待确认的消息）
        self.map_pub.publish(grid_msg)

    def publish_pose(self):
        p = self.get_best_pose()
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = "map"
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.pose.position.x = float(p.x)
        pose_msg.pose.position.y = float(p.y)
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation = yaw_to_quaternion(float(p.theta))
        self.pose_pub.publish(pose_msg)

        self.path_points.append(pose_msg)
        max_points = int(self.config["path"]["max_points"])
        if len(self.path_points) > max_points:
            self.path_points.pop(0)

    def _has_moved_enough(self, best_p: Pose2D) -> bool:
        min_translation = float(self.config["motion_update"]["min_translation"])
        min_rotation = float(self.config["motion_update"]["min_rotation"])
        dx = best_p.x - self.last_update_pose.x
        dy = best_p.y - self.last_update_pose.y
        dtheta = abs(normalize_angle(best_p.theta - self.last_update_pose.theta))
        return np.sqrt(dx**2 + dy**2) >= min_translation or dtheta >= min_rotation

    def publish_path(self):
        if not self.path_points:
            return
        path_msg = NavPath()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.poses = self.path_points
        self.path_pub.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GridFastSLAMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
