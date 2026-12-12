"""Bring up UR5e + RG6 gripper + retail shelf + fixed RGB-D camera in Gazebo, with MoveIt2 and RViz."""
import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Camera pose in the world frame: x y z roll pitch yaw (MUST match retail_shelf.sdf)
CAMERA_POSE = ['0.10', '-0.40', '0.80', '0.0', '0.543', '0.612']


def generate_launch_description():
    bringup = FindPackageShare('ur5e_pick_bringup')
    world = PathJoinSubstitution([bringup, 'worlds', 'retail_shelf.sdf'])
    description = PathJoinSubstitution([bringup, 'urdf', 'ur5e_cell.urdf.xacro'])
    controllers = PathJoinSubstitution([bringup, 'config', 'ur_rg6_controllers.yaml'])
    gazebo_gui = LaunchConfiguration('gazebo_gui')

    # Let Gazebo resolve package://rg6_gripper_description/... meshes
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(get_package_prefix('rg6_gripper_description'), 'share'))

    # 1) Gazebo + UR5e (+RG6) + ros2_control controllers (official package)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={
            'ur_type': 'ur5e',
            'world_file': world,
            'description_file': description,
            'controllers_file': controllers,
            'gazebo_gui': gazebo_gui,
            'launch_rviz': 'false',
        }.items(),
    )

    # 2) MoveIt2 move_group + RViz (official package)
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true', 'launch_rviz': 'true'}.items(),
    )

    # 3) RG6 gripper controller (GripperCommand action: /gripper_controller/gripper_cmd)
    gripper_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['gripper_controller', '-c', '/controller_manager'],
        output='screen',
    )

    # 4) Release the shelf items: gz DetachableJoint attaches its child model at start-up
    release_items = TimerAction(period=5.0, actions=[
        Node(package='ur5e_pick_motion', executable='release_items', output='screen')])

    # 5) Camera topics Gazebo -> ROS
    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
        arguments=[
            '/rgbd_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/rgbd_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/rgbd_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 6) Robot-camera transforms: world -> camera_link -> camera_optical_frame
    x, y, z, roll, pitch, yaw = CAMERA_POSE
    world_to_camera = Node(
        package='tf2_ros', executable='static_transform_publisher', name='world_to_camera_link',
        arguments=['--x', x, '--y', y, '--z', z, '--roll', roll, '--pitch', pitch, '--yaw', yaw,
                   '--frame-id', 'world', '--child-frame-id', 'camera_link'],
    )
    camera_to_optical = Node(
        package='tf2_ros', executable='static_transform_publisher', name='camera_link_to_optical',
        arguments=['--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                   '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        gz_resource_path,
        sim,
        moveit,
        gripper_spawner,
        release_items,
        camera_bridge,
        world_to_camera,
        camera_to_optical,
    ])
