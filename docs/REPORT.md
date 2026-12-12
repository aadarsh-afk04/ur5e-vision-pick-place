# Report: UR5e Vision-Guided Pick-and-Place in Simulation

## 1. Goal and scope
The challenge asks for a ROS 2 system in which a UR5e picks named items from a retail shelf and places them when an order arrives on a ROS 2 topic. The arm, driver, MoveIt configuration and Gazebo integration come from the official Universal Robots packages. The **gripper** and the **camera/perception pipeline** had to be developed from scratch.

All three phases are complete: perception, orchestration and the gripper work together end-to-end.

**Platform:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), MoveIt 2, `ur_simulation_gz` 2.6, `ur_moveit_config`, PyTrees, OpenCV, scikit-learn.

---

## 2. Phase 1: UR5e and retail shelf in Gazebo

### What was done
- **Simulation from the official packages.** `ur_simulation_gz/ur_sim_control.launch.py` provides Gazebo, the UR5e with `gz_ros2_control` and its controllers. `ur_moveit_config/ur_moveit.launch.py` provides `move_group` and RViz. Both are included unchanged from a custom `bringup.launch.py`, which passes a custom world (`world_file`) and robot description (`description_file`).
- **Retail world (`retail_shelf.sdf`).** A static 3-level wooden shelf (0.3 × 0.8 m, boards at 0.10 / 0.35 / 0.60 m) is centred 0.6 m in front of the robot, so every slot lies inside the UR5e's 0.85 m reach. It holds five dynamic items (5 cm boxes and 6 × 8 cm cans, 100 g each, with proper inertias), plus lighting and shadows. A physics, contact and **sensors** system is configured in advance for the camera.
- **MoveIt planning pipeline.** A reusable `MoveItClient` wraps the `MoveGroup` action, building joint-space or pose goals (position sphere + orientation constraint on `tool0`). It can be used blocking (scripts) or non-blocking (behaviour tree).
- **Planning scene.** `scene_setup.py` mirrors the world geometry (floor, three boards, side and back panels; later the camera and packing table) as MoveIt collision objects, so plans avoid the shelf.
- **Autonomous goal-reaching node.** `phase1_demo` plans and executes home → a pre-grasp pose in front of each of the 5 items (tool pointing into the shelf) → home, and prints a summary.

### Result
All five pre-grasp goals were reached autonomously, with the shelf treated as an obstacle.

### How to reproduce
`ros2 launch ur5e_pick_bringup bringup.launch.py`, then `ros2 run ur5e_pick_motion phase1_demo`.

---

## 3. Phase 2: Camera and perception

### Camera choice and robot-camera transform
- **Fixed RGB-D camera** (Gazebo `rgbd_camera` sensor, 640 × 480, 69° horizontal FOV, 10 Hz) at (0, −0.40, 0.80) m with yaw 0.612 rad and pitch 0.543 rad. The pose was computed so the optical axis points at the shelf centre, and the lines of sight were checked to pass under each upper board to every item. A fixed camera sees all levels at once, stays out of the arm's way in the home pose, and needs a single calibration.
- **Bridge:** `ros_gz_bridge` publishes `/rgbd_camera/image`, `/depth_image` and `/camera_info` (intrinsics fx = fy = 467.7, cx = 320, cy = 240).
- **Transforms:** static TF `world → camera_link` (the camera pose) and `camera_link → camera_optical_frame` (the standard optical rotation, −90° roll and −90° yaw). The images carry `camera_optical_frame` as their frame id (`gz_frame_id`). The TF was verified with `tf2_echo` (translation [0.000, −0.400, 0.800]).

### RGB or depth?
Both. Colour answers *which* item a blob is. Depth turns the item's pixel into a 3D point with the pinhole model, so the robot gets *where* it is.

### Perception model
1. **Candidate segmentation:** HSV threshold on saturation ≥ 140 and value ≥ 40. The items are strongly coloured, while the wooden shelf, floor and background are not. This is followed by morphological open/close and connected components (minimum area 80 px).
2. **Features per blob (8):** circular mean hue (cos, sin, which handles red's wrap-around), mean and standard deviation of saturation and value, bounding-box aspect ratio, and fill ratio.
3. **Training data generated automatically in simulation.** `collect_dataset` moves the five items to random shelf slots (15 slots across 3 levels, random x/y jitter and random yaw) using Gazebo's `set_pose` service, waits for physics to settle, and captures a frame. Each blob is **auto-labelled** by projecting the known 3D item centres into the image through TF and the camera intrinsics, and matching them to the blob that contains or is nearest to them. No manual labelling was needed. The default layout is restored afterwards.
4. **Classifier:** a RandomForest (200 trees) trained with a stratified 75/25 split. Per-class precision/recall, the confusion matrix and feature importances are saved in `models/training_report.txt`, and the final model is refit on all data.
5. **3D localisation:** median depth inside the eroded blob → deprojection with `camera_info` → TF to `world` → 2.5 cm shift along the viewing ray from the visible surface to the item centre.
6. **6D pose:** the items stand upright on flat shelves, so the grasp orientation is fixed (tool axis pointing into the shelf). Position comes from vision. This is returned as a `geometry_msgs/PoseStamped` in `world` through the `LocateItem` service, and `/perception/debug_image` shows the labelled detections.

### Results
Camera estimate vs ground truth (default layout, arm at home):

| Item | Camera (x, y, z) m | Ground truth (x, y, z) m | Error | Confidence |
|---|---|---|---|---|
| red_box | (0.575, −0.197, 0.634) | (0.570, −0.200, 0.635) | 0.6 cm | 0.98 |
| green_can | (0.570, 0.152, 0.651) | (0.570, 0.150, 0.650) | 0.2 cm | 1.00 |
| blue_box | (0.575, −0.147, 0.381) | (0.570, −0.150, 0.385) | 0.7 cm | 0.97 |
| yellow_can | (0.571, 0.203, 0.400) | (0.570, 0.200, 0.400) | 0.3 cm | 1.00 |
| orange_box | (0.574, 0.004, 0.131) | (0.570, 0.000, 0.135) | 0.8 cm | 0.99 |

All five items were then reached with **pre-grasp poses computed only from the camera** (`phase2_demo`).

---

## 4. Phase 3a: Order-driven orchestration (complete)

- **Interface:** `ur5e_pick_interfaces/msg/Order` (`string[] items`) on `/order`. Progress is published on `/order_status`.
- **Framework:** **PyTrees** behaviour tree, ticked at 10 Hz. Every leaf is non-blocking (asynchronous MoveIt action, perception service, gripper action):
  `Orchestrator(Selector)` → `ProcessOrder(Sequence)` [`PopNextItem`, `HandleItem(Selector)` [`PickAndPlace(Sequence)`, `ItemFailed`]] | `Idle`
  `PickAndPlace` = MoveHome → LocateItem → ReadyShelf → PreGrasp → OpenGripper → Approach → CloseGripper → Retreat → ReadyTable → PrePlace → Place → Release → PostPlace → ItemDone.
- **Failure handling:** a failure in any step marks the item failed, publishes `failed <item>`, and the tree moves on to the next item. The tree is printed with live status after each transition.
- **Placing:** items go to a packing table on the robot's left, in four slots, keeping the grasp orientation so they stay upright.
- **Gripper steps** are already in the tree (`GripperCommand` action client). Without a gripper they are skipped, as Phase 3's "move to the right waypoints but do not pick" stage asks.

### Reliability work
In the first end-to-end runs the full sequence completed for some items, but other items failed at random from run to run. The logs showed OMPL "Unable to solve the planning problem" (error 99999) on the large re-orientation moves. Measures taken:
1. **Planner fallback chain per move:** Pilz PTP (deterministic, joint-interpolated) or Pilz LIN (straight-line, for approach/retreat/place), then OMPL with a 10 s limit, then OMPL again.
2. Logs then showed Pilz failing with −31 (no IK solution) and −2 (joint-interpolated path in collision) when starting from very different arm configurations. Fix: **joint-space waypoints** `ReadyShelf` and `ReadyTable`, recorded with the `goto_pose` tool and stored in `config/orchestrator.yaml`. Each Cartesian move now starts from a nearby configuration, which keeps inverse kinematics well conditioned. The pre-grasp stand-off was also reduced from 10 cm to 6 cm, matching the poses verified in Phase 2.

---

### Result
With the fallback chain and the ready waypoints (`ready_shelf` = `ready_table` rotated by -90 deg about the base axis, so moving between them is a pure base rotation), a 5-item order (`red_box, blue_box, orange_box, green_can, yellow_can`) completed **5/5 items, 0 failures**, at about 15 s per item. The only retry left is `ReadyShelf` from home (Pilz's joint-space path is blocked, and OMPL succeeds on the first fallback).

---

## 4b. Phase 3b: Gripper integration (complete)

### Gripper choice and port
The OnRobot RG6 suggested in the brief ([Zhengxuez/rg6_gripper_description](https://github.com/Zhengxuez/rg6_gripper_description), MIT)
is a ROS 1 / Gazebo Classic package. It was ported to ROS 2 Jazzy / Gazebo Harmonic as `rg6_gripper_description`:
- catkin → ament_cmake; meshes, masses and joint origins unchanged; links prefixed and wrapped in an xacro macro.
- **Unique names:** the original uses the same name for a link and its joint (e.g. `l_out`). URDF accepts that but
  Gazebo's SDF does not (the robot silently failed to spawn), so joints were renamed `*_joint`.
- **Inertia:** the two inner-link inertia tensors violated the triangle inequality and were rejected by Gazebo; the
  off-diagonal term was set to zero.
- **Actuation:** a `ros2_control` block with one position-controlled joint (`rg6_l_out_joint`, positive closes);
  the other five finger joints are URDF `<mimic>` joints handled by gz_ros2_control.
  `position_controllers/GripperActionController` (stall-tolerant) provides `/gripper_controller/gripper_cmd`
  (`control_msgs/action/GripperCommand`), which the behaviour tree's Open/Close/Release steps call.

### Mounting and grasp
- Mounted on `tool0`, rotated 90° about the tool axis so the fingers close horizontally when the tool faces the shelf. TCP is 0.26 m from the flange.
- When the fingers close, the item is also fixed to the wrist with a Gazebo **DetachableJoint** (one per item, triggered by
  `/grasp/<item>/attach|detach`), and released just before the fingers open at the table. Physics-only grasps tend to slip in
  simulation, and this is the standard way to make them reliable. The joints attach automatically when the robot spawns,
  so a start-up node (`release_items`) detaches them before any motion.
- MoveIt: the gripper is part of the robot model (plans avoid the shelf with it), with allowed-collision entries for its own links.

### Making the motions reliable with a 0.26 m tool
UR5e forward and inverse kinematics were implemented in Python and checked against poses recorded in simulation (within 3 mm).
They were used to:
1. **Move the shelf, items and camera 0.10 m further from the robot** (shelf centre 0.60 → 0.70 m). With the long gripper the
   wrist otherwise could not pull an item fully out of the shelf near the base axis. The camera moved with the shelf, so the
   image and the trained classifier were unchanged (localisation error stayed at 0.2–0.8 cm).
2. Choose **joint-space ready waypoints** with a natural elbow-up shape, no wound-up joints, and the fingertips outside the shelf:
   `ready_shelf` (tool facing the shelf) and `ready_table` = the same shape rotated 90° at the base. Moving between them
   is a pure base rotation. `ready_table` also serves as the camera "observe" pose (outside the camera's field of view).
3. Keep the **pre-grasp 0.16 m in front of the item** (fingertips outside the shelf). The fingers only enter the shelf on a straight
   approach at the item's own height and leave on a straight 0.16 m retreat, so they never cross a shelf board. MoveIt's
   contact report (`shelf_board_3` ↔ `rg6_l_tip`) identified this issue.

### Final sequence per item (behaviour tree)
MoveToObserve → LocateItem (camera) → ReadyShelf → PreGrasp → OpenGripper → Approach (LIN) → CloseGripper → AttachItem →
Retreat (LIN) → ReadyTable → PrePlace → Place (LIN) → DetachItem → Release → PostPlace (LIN) → ItemDone.
Each motion tries Pilz PTP/LIN first and falls back to OMPL.

### Results
| Test | Result |
|---|---|
| Gripper open/close via `GripperCommand` | reached −0.50 / +0.48 rad on command |
| Single item (`red_box`) | DONE |
| Order `green_can, blue_box, yellow_can` | 3/3 DONE |
| Overall final test | **4/4 items picked and placed, 0 failures**, ~25–35 s per item |

---

## 5. Engineering issues solved
| Issue | Root cause | Resolution |
|---|---|---|
| Gazebo GUI frozen, no controller manager | gz-transport discovery blocked on the network, so the GUI never found the server | `GZ_IP=127.0.0.1` |
| Execution aborted, spawners "failed to acquire lock" | Leftover processes from earlier runs | Cleanup procedure before relaunching |
| No `world_file` argument on `ur_sim_moveit.launch.py` | Only `ur_sim_control` exposes it | Custom launch file including `ur_sim_control` and `ur_moveit` |
| Random planning failures in orchestration | OMPL sampling with strict orientation goals | Pilz PTP/LIN + OMPL fallback chain, ready waypoints |
| Slow Gazebo rendering | Integrated GPU in use | NVIDIA PRIME render selection |
| Robot not spawned after adding the gripper | Link/joint name collisions in the original RG6 URDF, invalid inertia | Joints renamed `*_joint`, inertia corrected |
| Launch failed: "Unable to parse robot_description as yaml" | `": "` inside URDF comments | Comments reworded |
| Fingertips hitting a shelf board between levels | Ready / pre-grasp poses left the fingers inside the shelf | Pre-grasp 0.16 m, new ready waypoints with the fingers outside |
| Arm could not plan home from the shelf pose | Straight-up home far from the work poses | `ready_table` used as the camera observe pose |
| Robot not spawned after adding the gripper | Link/joint name collisions in the original RG6 URDF, invalid inertia | Joints renamed `*_joint`, inertia corrected |
| Launch failed: "Unable to parse robot_description as yaml" | `": "` inside URDF comments | Comments reworded |
| Fingertips hitting a shelf board between levels | Ready / pre-grasp poses left the fingers inside the shelf | Pre-grasp 0.16 m, new ready waypoints with the fingers outside |
| Arm could not plan home from the shelf pose | Straight-up home far from the work poses | `ready_table` used as the camera observe pose |

---

## 6. Limitations and future work
- `orange_box` (bottom shelf) needs a nearly fully folded elbow to be pulled out with the 0.26 m gripper and was left out of the
  final order; a robot pedestal or a top-down grasp would make the bottom level as reliable as the others.
- The DetachableJoint stabilises the grasp; tuning finger friction for a purely physical grasp is future work.
- Attaching the held item to the MoveIt planning scene while carrying it would add a further safety margin.

---

## 7. Demo videos
- `docs/media/phase1_demo.webm`: Phase 1: UR5e autonomously plans and moves to a pre-grasp pose in front of each shelf item (MoveIt 2, shelf as a collision obstacle)
- `docs/media/phase2_demo.webm`: Phase 2: the RGB-D camera locates each item (trained classifier + depth + TF) and the arm moves to camera-derived pre-grasp poses
- `docs/media/phase3a_orchestration_demo.webm`: Phase 3a: an order on `/order` runs the PyTrees behaviour tree through the full pick-and-place waypoint sequence (before the gripper)
- `docs/media/phase3b_gripper_pick_place.webm`: Phase 3b (final): RG6 gripper picks red_box, green_can, blue_box, yellow_can from the shelf and places them on the packing table, all driven by one `/order` message

---

## 8. Repository
https://github.com/aadarsh-afk04/ur5e-vision-pick-place
