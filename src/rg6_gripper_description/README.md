# rg6_gripper_description (ROS 2 Jazzy / Gazebo Harmonic)

OnRobot RG6 two-finger gripper, ported from
[Zhengxuez/rg6_gripper_description](https://github.com/Zhengxuez/rg6_gripper_description) (ROS 1, MIT licence, see `LICENSE`).

Changes from the original:
- catkin → ament_cmake package; meshes unchanged (STL in mm, scaled 0.001).
- Links and joints are prefixed and wrapped in `xacro:rg6_gripper(prefix, parent, *origin)`.
- Gazebo-Classic plugins/transmissions replaced by `xacro:rg6_gripper_ros2_control(prefix)`:
  `${prefix}l_out` is the single position-controlled joint; `r_out`, `l_tip`, `r_tip`,
  `l_passive`, `r_passive` follow it through URDF `<mimic>` tags (supported by gz_ros2_control).
- Joint sign: **positive `l_out` closes**, negative opens (use roughly −0.5 … 0.6 rad so all mimic joints stay within their limits).
- TCP link `${prefix}tcp` ≈ 0.26 m from the mounting face along the gripper z axis.
