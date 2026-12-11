"""Start perception (item_locator) + behaviour-tree orchestrator. Run after bringup.launch.py."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_gripper = ParameterValue(LaunchConfiguration('use_gripper'), value_type=bool)
    tcp_offset = ParameterValue(LaunchConfiguration('tcp_offset'), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('use_gripper', default_value='false'),
        DeclareLaunchArgument('tcp_offset', default_value='0.15'),
        Node(package='ur5e_pick_perception', executable='item_locator', output='screen'),
        Node(package='ur5e_pick_orchestrator', executable='orchestrator', output='screen',
             parameters=[{'use_gripper': use_gripper, 'tcp_offset': tcp_offset}]),
    ])
