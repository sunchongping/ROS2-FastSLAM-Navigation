import math
from typing import List

from geometry_msgs.msg import Twist
from slam_utils.geometry import wrap_angle
from slam_utils.types import Pose2D


class PathFollower:
    """
    Follow paths using a simple pure-pursuit controller
    Inputs: Current pose plus list of Pose2D waypoints
    Outputs: Twist command capped by lookahead and max speeds.
    """

    def __init__(self, lookahead: float, max_linear: float, max_angular: float):
        self.lookahead = lookahead
        self.max_linear = max_linear
        self.max_angular = max_angular

    def compute_cmd(self, pose: Pose2D, path: List[Pose2D]) -> Twist:
        cmd = Twist()
        if not path:
            return cmd

        while len(path) > 1:
            dx_first = path[0].x - pose.x
            dy_first = path[0].y - pose.y
            if math.hypot(dx_first, dy_first) < self.lookahead * 0.5:
                path.pop(0)
            else:
                break

        if not path:
            return cmd

        target = path[-1]
        distance = math.hypot(target.x - pose.x, target.y - pose.y)
        for waypoint in path:
            dist = math.hypot(waypoint.x - pose.x, waypoint.y - pose.y)
            if dist >= self.lookahead:
                target = waypoint
                distance = dist
                break

        dx = target.x - pose.x
        dy = target.y - pose.y

        heading_error = wrap_angle(math.atan2(dy, dx) - pose.theta)

        if abs(heading_error) > math.pi / 3.0:
            cmd.linear.x = 0.0
        else:
            cmd.linear.x = min(self.max_linear, distance)
        cmd.angular.z = max(-self.max_angular, min(self.max_angular, heading_error))
        return cmd
