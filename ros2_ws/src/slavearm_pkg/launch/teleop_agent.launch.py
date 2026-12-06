"""Start only the headless manager. No motor driver is started until requested."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '42')),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')),
        DeclareLaunchArgument('config', default_value=os.path.join(get_package_share_directory('slavearm_pkg'), 'config/teleop_test.yaml')),
        Node(package='slavearm_pkg', executable='teleop_agent.py', output='screen',
             parameters=[{'config': LaunchConfiguration('config')}]),
    ])
