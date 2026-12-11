"""Bring up UR5e + retail shelf world in Gazebo, with MoveIt2 and RViz."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('ur5e_pick_bringup')
    world = PathJoinSubstitution([bringup, 'worlds', 'retail_shelf.sdf'])
    description = PathJoinSubstitution([bringup, 'urdf', 'ur5e_cell.urdf.xacro'])
    gazebo_gui = LaunchConfiguration('gazebo_gui')

    # 1) Gazebo + UR5e + ros2_control controllers (official package)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={
            'ur_type': 'ur5e',
            'world_file': world,
            'description_file': description,
            'gazebo_gui': gazebo_gui,
            'launch_rviz': 'false',
        }.items(),
    )

    # 2) MoveIt2 move_group + RViz (official package)
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={
            'ur_type': 'ur5e',
            'use_sim_time': 'true',
            'launch_rviz': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        sim,
        moveit,
    ])
