"""Start perception (item_locator) + behaviour-tree orchestrator. Run after bringup.launch.py."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('ur5e_pick_bringup'), 'config', 'orchestrator.yaml'])
    use_gripper = ParameterValue(LaunchConfiguration('use_gripper'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_gripper', default_value='false'),
        Node(package='ur5e_pick_perception', executable='item_locator', output='screen'),
        Node(package='ur5e_pick_orchestrator', executable='orchestrator', output='screen',
             parameters=[config, {'use_gripper': use_gripper}]),
    ])
