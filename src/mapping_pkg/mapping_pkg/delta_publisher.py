import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from custom_msgs.msg import DeltaOdom

from slam_utils.geometry import quaternion_to_yaw
from slam_utils.motion import compute_motion_delta


class DeltaPublisherNode(Node):
    def __init__(self):
        super().__init__("delta_publisher")

        self.max_path_points = int(self.declare_parameter("path_max_points", 20000).value)

        self.subscription_odom = self.create_subscription(
            Odometry, "/calc_odom", self.odom_callback, 10
        )

        self.subscription_real_odom = self.create_subscription(
            Odometry, "/odom", self.real_odom_callback, 10
        )

        self.last_odom = None

        self.real_path_pub = self.create_publisher(Path, "/real_robot_path", 10)
        self.real_path_msg = Path()
        self.real_path_msg.header.frame_id = "map"

        self.calc_path_pub = self.create_publisher(Path, "/calc_robot_path", 10)
        self.calc_path_msg = Path()
        self.calc_path_msg.header.frame_id = "map"

        self.delta_pub = self.create_publisher(
            DeltaOdom, "/delta", 10
        )

    def real_odom_callback(self, data: Odometry):
        pose_stamped = self._pose_stamped(data.pose.pose)
        self._append_and_publish_path(self.real_path_msg, pose_stamped, self.real_path_pub)

    def odom_callback(self, data: Odometry):
        pose_stamped = self._pose_stamped(data.pose.pose)
        self._append_and_publish_path(self.calc_path_msg, pose_stamped, self.calc_path_pub)

        x = data.pose.pose.position.x
        y = data.pose.pose.position.y

        q_w = data.pose.pose.orientation.w
        q_x = data.pose.pose.orientation.x
        q_y = data.pose.pose.orientation.y
        q_z = data.pose.pose.orientation.z

        theta = quaternion_to_yaw(q_x, q_y, q_z, q_w)

        if self.last_odom is not None:
            delta = compute_motion_delta(self.last_odom, (x, y, theta))
            msg = DeltaOdom()
            msg.dr1 = delta.r1
            msg.dr2 = delta.r2
            msg.dt = delta.t
            self.delta_pub.publish(msg)

        self.last_odom = (x, y, theta)

    def _pose_stamped(self, pose) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = pose
        return msg

    def _append_and_publish_path(self, path_msg: Path, pose_stamped: PoseStamped, publisher):
        path_msg.poses.append(pose_stamped)
        if len(path_msg.poses) > self.max_path_points:
            overflow = len(path_msg.poses) - self.max_path_points
            del path_msg.poses[:overflow]
        path_msg.header.stamp = self.get_clock().now().to_msg()
        publisher.publish(path_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DeltaPublisherNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
