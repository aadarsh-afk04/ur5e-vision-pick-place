# Report: UR5e Vision-Guided Pick-and-Place in Simulation (Preliminary)

## 1. Goal and scope
The challenge asks for a ROS 2 system in which a UR5e picks named items from a retail shelf and places them when an order arrives on a ROS 2 topic. The arm, driver, MoveIt configuration and Gazebo integration come from the official Universal Robots packages. The **gripper** and the **camera/perception pipeline** had to be developed from scratch.

This preliminary report covers the work up to and including the orchestration layer. The gripper (Milestone 3b) is the remaining step.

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

## 5. Engineering issues solved
| Issue | Root cause | Resolution |
|---|---|---|
| Gazebo GUI frozen, no controller manager | gz-transport discovery blocked on the network, so the GUI never found the server | `GZ_IP=127.0.0.1` |
| Execution aborted, spawners "failed to acquire lock" | Leftover processes from earlier runs | Cleanup procedure before relaunching |
| No `world_file` argument on `ur_sim_moveit.launch.py` | Only `ur_sim_control` exposes it | Custom launch file including `ur_sim_control` and `ur_moveit` |
| Random planning failures in orchestration | OMPL sampling with strict orientation goals | Pilz PTP/LIN + OMPL fallback chain, ready waypoints |
| Slow Gazebo rendering | Integrated GPU in use | NVIDIA PRIME render selection |

---

## 6. Remaining work (final submission)
1. **Gripper (M3b):** add a parallel-jaw gripper to `ur5e_cell.urdf.xacro`, actuate it from ROS 2 (`GripperCommand` / joint trajectory controller), use a Gazebo detachable joint for stable grasps if needed, and add the gripper to the MoveIt model. Then set `tcp_offset` to its length.
2. Finish reliability validation with 5-item orders.
3. Demo video, and a final report with complete results.

---

## 7. Demo videos
- `docs/media/phase1_demo.webm`: Phase 1, autonomous goal-reaching in front of every item.
- `docs/media/phase2_demo.webm`: Phase 2, camera-based localisation and camera-driven pre-grasp motion.
