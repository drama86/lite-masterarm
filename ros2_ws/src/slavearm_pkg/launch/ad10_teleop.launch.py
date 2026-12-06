"""AD10-only left arm. Drivers require explicit lifecycle configure/activate."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode


def setup(context):
    path = LaunchConfiguration('left_params').perform(context)
    with open(path, encoding='utf-8') as stream:
        driver = yaml.safe_load(stream)['/left_arm/manipulator_driver']['ros__parameters']
    can = LaunchConfiguration('can_interface')
    manager = Node(package='slavearm_pkg', executable='can_manager', output='screen',
                   condition=IfCondition(LaunchConfiguration('start_can_manager')),
                   parameters=[{'can_interface': can}])
    driver_node = LifecycleNode(package='slavearm_pkg', executable='manipulator_driver',
        name='manipulator_driver', namespace='left_arm', output='screen',
        parameters=[path, {'can_interface': can, 'stream_only': True,
                           'debug_mode': False, 'command_timeout_sec': .1}])
    adapter = Node(package='slavearm_pkg', executable='ad10_teleop.py', name='ad10_teleop',
        output='screen', parameters=[LaunchConfiguration('config'), {
            'driver_lower': driver['joint.position_limit_min'],
            'driver_upper': driver['joint.position_limit_max'],
            'driver_joint_names': driver['joint_names'],
        }])
    actions = []
    for process in (manager, driver_node, adapter):
        actions += [process, RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='Required teleop process exited'))]))]
    return actions



def generate_launch_description():
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    share = get_package_share_directory('slavearm_pkg')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '42')),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')),
        DeclareLaunchArgument('can_interface', default_value='can1'),
        DeclareLaunchArgument('start_can_manager', default_value='true'),
        DeclareLaunchArgument('left_params', default_value=os.path.join(share, 'config', 'left_arm.yaml')),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'teleop_ad10.yaml')),
        OpaqueFunction(function=setup),
    ])
