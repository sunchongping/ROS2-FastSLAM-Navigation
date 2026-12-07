from pathlib import Path
import os
import socket
from urllib.parse import urlparse
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def check_server_port(context):
    if LaunchConfiguration('start_gazebo').perform(context).lower() not in ('true', '1'):
        return []
    uri = os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345')
    parsed = urlparse(uri)
    host, port = parsed.hostname, parsed.port or 11345
    if not host:
        raise RuntimeError(f'Invalid GAZEBO_MASTER_URI: {uri}')
    try:
        connection = socket.create_connection((host, port), timeout=1.0)
    except ConnectionRefusedError:
        return []
    except OSError as error:
        raise RuntimeError(f'Cannot check Gazebo master {uri}: {error}') from error
    else:
        connection.close()
        raise RuntimeError(
            f'Gazebo port already occupied: {uri}. '
            '旧 Gazebo 仍在运行：请在其启动终端按 Ctrl+C，确认 gzserver 退出后重试。'
            '本次已在启动和生成模型前中止，以免把模型导入旧实例。'
            '仅关闭窗口可能不会停止 gzserver。')


def setup(context):
    share = Path(get_package_share_directory('model7_sim'))
    description = (share/'urdf/model7.urdf').read_text().replace('package://model7_sim/',share.as_uri()+'/')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='model7',
             parameters=[{'robot_description':description,'use_sim_time':True,'frame_prefix':'model7/'}], output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py', arguments=[
            '-entity','model7','-topic','/model7/robot_description','-x',LaunchConfiguration('x').perform(context),
            '-y',LaunchConfiguration('y').perform(context),'-z','0.09','-timeout','60'],output='screen')]

def generate_launch_description():
    share = Path(get_package_share_directory('model7_sim'))
    lib = str(Path(get_package_prefix('model7_sim'))/'lib')
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('start_gazebo',default_value='true'),
        DeclareLaunchArgument('x',default_value='0'),DeclareLaunchArgument('y',default_value='0'),
        OpaqueFunction(function=check_server_port),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH',lib+os.pathsep+os.environ.get('GAZEBO_PLUGIN_PATH','')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/'launch/gazebo.launch.py')),
            launch_arguments={'world':str(share/'worlds/flat.world'),'gui':LaunchConfiguration('gui')}.items(),
            condition=IfCondition(LaunchConfiguration('start_gazebo'))),
        OpaqueFunction(function=setup)])
