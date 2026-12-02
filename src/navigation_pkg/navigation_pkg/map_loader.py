from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid
from slam_utils.config import default_config_path, load_config, resolve_relative_path
from slam_utils.logging_utils import Log
from slam_utils.map_io import load_pickle_map


class StaticMapLoader(Node):
    """
    Loads the latest saved map and republishes it on a latched topic.
    """

    def __init__(self):
        super().__init__("static_map_loader")
        self.log = Log(self.get_logger(), "map")

        default_cfg_path = default_config_path("navigation_pkg", "navigation_config.py")
        cfg_path_param = self.declare_parameter(
            "config_path", str(default_cfg_path)
        ).value
        config, resolved_cfg_path = load_config(cfg_path_param, default_cfg_path)
        map_cfg = config["map"]

        self.map_path = resolve_relative_path(
            map_cfg["map_file_name"], resolved_cfg_path
        )
        self.map_topic = map_cfg["topic"]
        self.map_frame = map_cfg["frame_id"]

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(OccupancyGrid, self.map_topic, qos)
        self.map_msg: Optional[OccupancyGrid] = None

        self.map_msg = load_pickle_map(self.map_path, frame_id=self.map_frame)
        self.log.info(f"Loaded map from {self.map_path}")

        self.timer = self.create_timer(
            map_cfg["publish_period_sec"], self._publish_once
        )

    def _publish_once(self):
        if self.map_msg is None:
            return

        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.map_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StaticMapLoader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
