"""Notebook-only entrypoint. Starts no slave CAN driver and no camera."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    share = get_package_share_directory('masterarm_pkg')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '42')),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')),
        DeclareLaunchArgument('start_gui', default_value='true'),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'teleop_pc.yaml')),
        Node(package='masterarm_pkg', executable='main.py', name='master_gui',
             output='screen', condition=IfCondition(LaunchConfiguration('start_gui'))),
        Node(package='masterarm_pkg', executable='teleop_client.py', name='master_teleop',
             output='screen', parameters=[LaunchConfiguration('config')]),
    ])
