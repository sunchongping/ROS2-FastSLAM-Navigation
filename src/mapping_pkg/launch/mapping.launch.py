import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration



def generate_launch_description():
    pkg_share = get_package_share_directory('mapping_pkg')
    rviz_config_file = LaunchConfiguration('rviz_config',
                                        default=os.path.join(pkg_share, 'rviz', 'mapping_pkg.rviz'))

    delta_publisher = Node(
        package='mapping_pkg',
        executable='delta_publisher',
        name='delta_publisher',
        output='screen',
    )

    grid_fastslam = Node(
        package='mapping_pkg',
        executable='grid_fastslam',
        name='GridFastSLAMNode',
        output='screen',
    )

    map_dump = Node(
        package='mapping_pkg',
        executable='map_dump',
        name='map_dump',
        output='screen',
    )

    start_rviz2_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file])

    ld = LaunchDescription()

    # Add delta publisher (converts odometry to deltas)
    ld.add_action(delta_publisher)

    # Add FastSLAM node
    ld.add_action(grid_fastslam)

    # Periodically dump the map to disk
    ld.add_action(map_dump)

    # Add RViz
    ld.add_action(start_rviz2_cmd)

    return ld
