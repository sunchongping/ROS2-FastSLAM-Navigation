from copy import deepcopy
from typing import Optional

import numpy as np
from geometry_msgs.msg import Pose2D as PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from scipy.spatial.transform import Rotation as R
from scipy.ndimage import distance_transform_edt
from slam_utils.geometry import wrap_angle, yaw_to_quaternion
from slam_utils.motion import compute_motion_delta
from slam_utils.types import Pose2D
from .robot_functions import RobotFunctions
from .utils import create_pointcloud2, pose_from_geometry


class LocalizationModule:
    """Run particle-filter localization
    Inputs: Particle count, motion noise, likelihood sigma scale, map and sensor data
    Outputs: Pose estimates, particles, and visualization messages."""

    def __init__(
        self,
        num_particles: int,
        motion_noise,
        likelihood_sigma_scale: float,
        angle_offset: float,
    ):
        self.num_particles = int(num_particles)
        self.motion_noise = motion_noise
        self.likelihood_sigma_scale = float(likelihood_sigma_scale)
        self.angle_offset = angle_offset
        
        self.robot = RobotFunctions(self.num_particles, self.motion_noise, angle_offset)
        self.last_odom = (0.0, 0.0, 0.0)
        self.read_odom = False

        self.map_received = False
        self.map_data: Optional[OccupancyGrid] = None
        self.grid: Optional[np.ndarray] = None

        self.estimated_pose = Pose2D(0.0, 0.0, 0.0)

    def set_pose_estimate(self, pose: Pose2D):
        if not hasattr(self.robot, "particles"):
            return

        for p in self.robot.particles:
            p.set(pose.x, pose.y, pose.theta)
        if len(self.robot.particles) > 0:
            self.robot.weights = np.ones(len(self.robot.particles)) / len(
                self.robot.particles
            )

        self.estimated_pose = Pose2D(pose.x, pose.y, wrap_angle(pose.theta))
        self.last_odom = (pose.x, pose.y, pose.theta)

        self.read_odom = False

    def set_initial_pose(self, msg: PoseWithCovarianceStamped):
        pose = pose_from_geometry(msg.pose.pose)
        self.set_pose_estimate(pose)

    def set_map(self, msg: OccupancyGrid):
        if self.map_received:
            return

        prob_msg = self._likelihood_from_occupancy(msg)
        self.map_data = prob_msg
        try:
            self.grid = np.array(prob_msg.data).reshape(
                (prob_msg.info.height, prob_msg.info.width)
            )
            self.map_received = True
        except Exception:
            self.grid = None
            self.map_received = False

    def handle_odometry(self, data: Odometry):
        x = data.pose.pose.position.x
        y = data.pose.pose.position.y

        q_w = data.pose.pose.orientation.w
        q_x = data.pose.pose.orientation.x
        q_y = data.pose.pose.orientation.y
        q_z = data.pose.pose.orientation.z

        current_rotation = R.from_quat([q_x, q_y, q_z, q_w])
        theta = current_rotation.as_euler("xyz", degrees=False)[2]

        if self.read_odom:
            delta = compute_motion_delta(self.last_odom, (x, y, theta))
            deltas = {"t": delta.t, "r1": delta.r1, "r2": delta.r2}

            self.robot.move_particles(deltas)
            self._update_estimate_from_particles()

        self.last_odom = (x, y, theta)
        if not self.read_odom:
            self.read_odom = True

    def handle_scan(self, data: LaserScan):
        if not self.map_received or self.map_data is None or self.grid is None:
            return

        data.angle_min += self.angle_offset
        data.angle_max += self.angle_offset

        self.robot.update_particles(data, self.map_data, self.grid)
        self._update_estimate_from_particles()

    def get_pose(self) -> Pose2D:
        return self.estimated_pose

    def _update_estimate_from_particles(self):
        if not hasattr(self.robot, "particles") or len(self.robot.particles) == 0:
            return
        selected_state = self.robot.get_selected_state()
        self.estimated_pose = Pose2D(
            float(selected_state[0]),
            float(selected_state[1]),
            wrap_angle(float(selected_state[2])),
        )

    def consume_visualization(self, frame_id: str, stamp=None):
        """Build visualization messages for particles and estimate
        Inputs: Frame id and optional timestamp
          Outputs: Tuple of PointCloud2 and PoseStamped or (None, None) if unavailable.
        """
        if not hasattr(self.robot, "particles") or len(self.robot.particles) == 0:
            return None, None

        samples = self.robot.get_particle_states()
        weights = (
            self.robot.get_weights() if hasattr(self.robot, "get_weights") else None
        )

        pointcloud_msg = create_pointcloud2(samples, weights, frame_id, stamp)

        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = frame_id
        if stamp is not None:
            pose_stamped.header.stamp = stamp
        pose_stamped.pose.position.x = float(self.estimated_pose.x)
        pose_stamped.pose.position.y = float(self.estimated_pose.y)
        pose_stamped.pose.position.z = 0.0
        pose_stamped.pose.orientation = yaw_to_quaternion(
            float(self.estimated_pose.theta)
        )

        return pointcloud_msg, pose_stamped

    def get_likelihood_field_msg(self) -> Optional[OccupancyGrid]:
        """Return a copy of the likelihood (sigma) map for visualization."""
        if self.map_data is None:
            return None
        return deepcopy(self.map_data)

    def _likelihood_from_occupancy(self, msg: OccupancyGrid) -> OccupancyGrid:
        """Convert occupancy grid to likelihood field
        Inputs: OccupancyGrid message
        Outputs: OccupancyGrid with likelihood values based on obstacle distance."""
        prob_msg = OccupancyGrid()
        prob_msg.header = msg.header
        prob_msg.info = msg.info

        height, width = msg.info.height, msg.info.width
        grid_array = np.asarray(msg.data).reshape((height, width))

        occupied_mask = grid_array == 100
        unknown_mask = grid_array == -1

        distances_array = distance_transform_edt(~occupied_mask)

        resolution = msg.info.resolution
        sigma_meters = self.likelihood_sigma_scale * resolution
        dist_array_meters = distances_array.astype(np.float32) * resolution
        likelihood_field = np.exp(-(dist_array_meters**2) / (2.0 * sigma_meters**2))
        likelihood_field[unknown_mask] = 0.5

        likelihood_field = np.clip(np.rint(likelihood_field * 100.0), 0, 100).astype(
            np.int8
        )
        prob_msg.data = likelihood_field.reshape(-1).tolist()
        return prob_msg
