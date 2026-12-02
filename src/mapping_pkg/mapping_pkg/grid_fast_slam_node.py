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

        self._set_up_logger()        
        self._set_up_config()
        self._set_up_interface()
        self._set_up_core()
        self._set_up_state_machine()

        self.current_scan = None
        self.scan_count = 0
        self.path_points = []

        self.log.info(
            f"GridFastSLAM initialized with {int(self.config['slam']['num_particles'])} particles using config {self.config_path_used}"
        )

    def _set_up_logger(self):
        self.log = Log(self.get_logger(), "mapping")

    def _set_up_state_machine(self):
        self.timer = self.create_timer(float(self.config["timing"]["publish_period_sec"]), self.publish_callback)
        self.mapping_state = MappingStateMachine()

    def _set_up_config(self):
        default_path = default_config_path("mapping_pkg", "config.py")
        config_path_param = self.declare_parameter(
            "config_path", str(default_path)
        ).value
        self.config, self.config_path_used = load_config(
            config_path_param, default_path
        )

    def _prob_to_log_odds(self, p):
        p = np.clip(p, 1e-6, 1 - 1e-6)
        return np.log(p / (1.0 - p))

    def _set_up_core(self):
        initial_pose = self._parse_initial_pose(self.config)
        grid_size = int(self.config["grid"]["size"])
        grid_resolution = float(self.config["grid"]["resolution"])
        half_extent = 0.5 * grid_size * grid_resolution
        origin_x = -half_extent
        origin_y = -half_extent
        self.core = mapping_cpp_core.FastSlamCore(
            int(self.config["slam"]["num_particles"]),
            grid_size,
            grid_resolution,
            origin_x,
            origin_y,
            float(self.config["sensor_model"]["z_hit"]),
            float(self.config["sensor_model"]["z_rand"]),
            float(self._prob_to_log_odds(self.config["sensor_model"]["occ_prob"])),
            float(self._prob_to_log_odds(self.config["sensor_model"]["free_prob"])),
            float(self.config["sensor_model"]["l_min"]),
            float(self.config["sensor_model"]["l_max"]),
            int(self.config["scan_processing"]["particle_ray_skip_max"]),
            float(self.config["scan_processing"]["front_view_half_angle_rad"]),
            float(self.config["scan_processing"]["front_view_center_rad"]),
            float(self.config["scan_processing"]["ray_density_decay_power"]),
            int(self.config["scan_processing"]["center_ray_skip_min"]),
            float(self.config["scan_processing"]["sensor_yaw_offset_rad"]),
            float(initial_pose.x),
            float(initial_pose.y),
            float(initial_pose.theta),
        )
        self.grid_meta = self.core.grid_meta()
        self.last_best_pose = initial_pose
        self.last_update_pose = initial_pose


    def _set_up_interface(self):
        self.create_subscription(DeltaOdom, "/delta", self.delta_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        map_qos = QoSProfile(depth=10)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.pose_pub = self.create_publisher(
            PoseStamped, "/grid_fastslam_robot_pose", 10
        )
        self.path_pub = self.create_publisher(NavPath, "/grid_fastslam_path", 10)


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
        resolution, width, height, origin_x, origin_y = self.grid_meta
        grid_msg = OccupancyGrid()
        grid_msg.header.frame_id = "map"
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.info.resolution = float(resolution)
        grid_msg.info.width = int(width)
        grid_msg.info.height = int(height)
        grid_msg.info.origin.position.x = float(origin_x)
        grid_msg.info.origin.position.y = float(origin_y)
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0

        data = self.core.occupancy_grid_data()
        grid_msg.data = data.tolist() if hasattr(data, "tolist") else list(data)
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
