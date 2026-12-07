"""Measured wheel odometry + IMU fusion; preserves the /calc_odom interface."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    config = os.path.join(get_package_share_directory('turtlebot3_custom_simulation'),
                          'param', 'wheel_imu_ekf.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='turtlebot3_custom_simulation',
             executable='turtlebot3_custom_simulation', name='wheel_odometry',
             output='screen', parameters=[{'use_sim_time': sim_time}]),
        Node(package='robot_localization', executable='ekf_node',
             name='wheel_imu_ekf', output='screen',
             parameters=[config, {'use_sim_time': sim_time}],
             remappings=[('odometry/filtered', '/calc_odom')]),
    ])
