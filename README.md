# UR5e Vision-Guided Pick-and-Place in Simulation

A ROS 2 Jazzy + Gazebo Harmonic system in which a **UR5e** arm finds items on a retail shelf with an **RGB-D camera and a trained classifier**, plans with **MoveIt 2**, and runs pick-and-place sequences ordered on the **`/order`** topic through a **PyTrees behaviour tree**.

> **Status: preliminary submission.** Phase 1 (simulation + planning) and Phase 2 (camera + perception) are complete and tested. Phase 3a (orchestration) is implemented and working end-to-end, and its motion reliability is still being tuned. Phase 3b (gripper) is not in this version yet. See [Status](#status) and [`docs/REPORT.md`](docs/REPORT.md).

---

## Contents
- [Status](#status)
- [System overview](#system-overview)
- [Repository layout](#repository-layout)
- [ROS interfaces](#ros-interfaces)
- [Requirements and installation](#requirements-and-installation)
- [Build](#build)
- [Running](#running)
- [Perception: data collection and training](#perception-data-collection-and-training)
- [Design decisions](#design-decisions)
- [Troubleshooting](#troubleshooting)
- [Roadmap](#roadmap)

---

## Status

| Milestone | Content | State |
|---|---|---|
| **M1** | UR5e in Gazebo (official `ur_simulation_gz`), retail shelf world with 5 items, MoveIt 2 planning, launch files, autonomous goal-reaching node | ✅ Complete |
| **M2** | Fixed RGB-D camera in Gazebo, ROS bridge, robot-camera TF, auto-labelled dataset, trained classifier, 6D pose service | ✅ Complete (localisation error 0.2–0.8 cm) |
| **M3a** | `/order` topic → PyTrees behaviour tree → perception + MoveIt pick-and-place waypoints, per-item failure handling, `/order_status` | 🟡 Implemented; reliability tuning in progress |
| **M3b** | Gripper in URDF, actuated from ROS 2 | ⏳ Next (the tree already contains Open/Close/Release gripper steps) |

---

## System overview

```
                 /order (ur5e_pick_interfaces/Order)
                               │
                               ▼
┌──────────────────────────────────────────────────────────┐
│ pick_orchestrator (PyTrees behaviour tree)               │
│  PopNextItem → MoveHome → LocateItem → [ReadyShelf] →    │
│  PreGrasp → OpenGripper → Approach → CloseGripper →      │
│  Retreat → [ReadyTable] → PrePlace → Place → Release →   │
│  PostPlace → ItemDone   (ItemFailed on any failure)      │
└──────────┬───────────────────────────┬───────────────────┘
           │ /locate_item (srv)        │ /move_action (MoveIt 2)
           ▼                           ▼
┌──────────────────────────┐  ┌───────────────────────────────┐
│ item_locator             │  │ move_group (ur_moveit_config) │
│ RGB-D → segmentation →   │  │ Pilz PTP/LIN → OMPL fallback  │
│ RandomForest classifier →│  │ planning scene: shelf, floor, │
│ depth → 3D → TF → world  │  │ camera, packing table         │
└──────────▲───────────────┘  └──────────────┬────────────────┘
           │ /rgbd_camera/*                   │ scaled_joint_trajectory_controller
┌──────────┴──────────────────────────────────▼──────────────┐
│ Gazebo Harmonic: UR5e (gz_ros2_control), retail shelf with │
│ 5 items, packing table, fixed RGB-D camera                 │
└────────────────────────────────────────────────────────────┘
```

**World layout (world frame = robot `base_link`):**
- UR5e at the origin.
- Shelf centred at x = 0.6 m: 0.3 m deep, 0.8 m wide, boards at z = 0.10 / 0.35 / 0.60 m.
- Items: `red_box`, `green_can` (top), `blue_box`, `yellow_can` (middle), `orange_box` (bottom).
- RGB-D camera at (0, −0.40, 0.80) m, yaw 35°, pitch 31° down, looking at the shelf.
- Packing table (drop-off) at (−0.1, 0.70) m, top at 0.30 m.

---

## Repository layout

```
src/
├── ur5e_pick_bringup/        # launch files, Gazebo world, robot xacro, config
│   ├── launch/bringup.launch.py       # Gazebo + UR5e + controllers + MoveIt + RViz + camera bridge + camera TF
│   ├── launch/pick_system.launch.py   # perception node + orchestrator
│   ├── worlds/retail_shelf.sdf        # shelf, items, camera, packing table
│   ├── urdf/ur5e_cell.urdf.xacro      # robot description (gripper goes here)
│   └── config/orchestrator.yaml       # orchestrator parameters / waypoints
├── ur5e_pick_interfaces/     # Order.msg, LocateItem.srv
├── ur5e_pick_motion/         # MoveIt 2 client, planning scene, demos, goto_pose tool
├── ur5e_pick_perception/     # vision library, dataset collector, trainer, item_locator node
│   ├── dataset/features.csv           # auto-labelled training data
│   └── models/                        # item_classifier.joblib, training_report.txt
└── ur5e_pick_orchestrator/   # PyTrees behaviours + orchestrator node
docs/REPORT.md                # what was done and how
```

---

## ROS interfaces

| Name | Type | Direction | Description |
|---|---|---|---|
| `/order` | `ur5e_pick_interfaces/msg/Order` (`string[] items`) | in | Items to pick, processed in order |
| `/order_status` | `std_msgs/String` | out | `started <item>`, `done <item>`, `failed <item>`, `order complete` |
| `/locate_item` | `ur5e_pick_interfaces/srv/LocateItem` | service | `item_name` → `success`, `message`, `confidence`, `geometry_msgs/PoseStamped pose` (frame `world`) |
| `/perception/debug_image` | `sensor_msgs/Image` | out | Camera image with labelled detections |
| `/rgbd_camera/image`, `/depth_image`, `/camera_info` | `sensor_msgs` | out (Gazebo) | Bridged RGB-D camera streams |
| `/move_action` | `moveit_msgs/action/MoveGroup` | client | Motion planning + execution |
| `/apply_planning_scene` | `moveit_msgs/srv/ApplyPlanningScene` | client | Adds shelf/table/camera obstacles |
| TF `world → camera_link → camera_optical_frame` | static | out | Robot-camera calibration |

Valid item names: `red_box`, `green_can`, `blue_box`, `yellow_can`, `orange_box`.

---

## Requirements and installation

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (through the ROS vendor packages)
- 8–16 GB RAM; no GPU required (a discrete GPU makes the Gazebo GUI smoother)

```bash
# ROS 2 Jazzy desktop + tools assumed installed (docs.ros.org)
sudo apt install -y ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-moveit \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2controlcli \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-py-trees-ros \
  ros-jazzy-cv-bridge ros-jazzy-rqt-image-view \
  python3-opencv python3-sklearn python3-joblib python3-colcon-common-extensions
```

Recommended environment (add to `~/.bashrc` or `~/.zshrc`):
```bash
source /opt/ros/jazzy/setup.bash          # or setup.zsh
export GZ_IP=127.0.0.1                    # keeps Gazebo server/GUI discovery local (see Troubleshooting)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

> Some helper scripts (dataset collector, trainer, `goto_pose`) write to `~/ur5e_ws/src/...`. Clone or extract the workspace to **`~/ur5e_ws`**.

---

## Build

```bash
mkdir -p ~/ur5e_ws && cd ~/ur5e_ws      # place the repository contents here (src/ ...)
colcon build --symlink-install
source install/setup.bash                # or setup.zsh
```

---

## Running

Clean up leftovers from earlier runs first (stale processes can block the controller spawners):
```bash
pkill -9 -f spawner; pkill -9 -f "gz sim"; pkill -9 -f ruby; pkill -9 -f move_group; \
pkill -9 -f rviz2; pkill -9 -f robot_state_publisher; rm -f /tmp/ros2-control-controller-spawner.lock
```

**Terminal 1: simulation, MoveIt, RViz, camera**
```bash
ros2 launch ur5e_pick_bringup bringup.launch.py          # gazebo_gui:=false for headless
ros2 control list_controllers                            # (another terminal) both controllers should be active
```

**Phase 1 demo:** autonomous planning to goals in front of every item (ground-truth poses)
```bash
ros2 run ur5e_pick_motion phase1_demo
```

**Phase 2 demo:** camera-based localisation, then motion to camera-derived pre-grasp poses
```bash
ros2 run ur5e_pick_perception item_locator              # Terminal 2
ros2 run ur5e_pick_motion phase2_demo                   # Terminal 3; prints error vs ground truth
ros2 service call /locate_item ur5e_pick_interfaces/srv/LocateItem "{item_name: 'red_box'}"
ros2 run rqt_image_view rqt_image_view /perception/debug_image
```

**Phase 3: order-driven pick-and-place**
```bash
ros2 launch ur5e_pick_bringup pick_system.launch.py     # Terminal 2: item_locator + orchestrator
ros2 topic echo /order_status                           # Terminal 3
ros2 topic pub --once /order ur5e_pick_interfaces/msg/Order "{items: ['red_box', 'blue_box', 'orange_box']}"
```
The orchestrator prints the behaviour tree with live status after every transition.

**Calibration tool:** move the tool to a pose, print the joint angles, optionally save them as a waypoint
```bash
ros2 run ur5e_pick_motion goto_pose 0.36 0.0 0.45 shelf ready_shelf
ros2 run ur5e_pick_motion goto_pose -0.10 0.42 0.42 table ready_table
```

---

## Perception: data collection and training

1. **Collect** (simulation running, arm at home):
   `ros2 run ur5e_pick_perception collect_dataset --ros-args -p samples:=60`
   This places the 5 items in random shelf slots with random yaw using Gazebo's `set_pose` service, captures RGB-D frames, segments candidate blobs, and **labels each blob automatically** by projecting the known 3D item positions through the camera model and TF. It writes `dataset/features.csv` and restores the default layout afterwards.
2. **Train:** `ros2 run ur5e_pick_perception train_classifier`
   This trains a RandomForest (200 trees) on 8 colour/shape features with a stratified 75/25 split. It writes `models/item_classifier.joblib` and `models/training_report.txt` (per-class precision/recall, confusion matrix, feature importances). Rebuild the package afterwards so the model is installed.
3. **Use:** `item_locator` loads the model. It falls back to hue prototypes if no model is found.

**Localisation pipeline:** HSV saturation/value threshold → morphology → connected components → features → classifier → median depth inside the blob → pinhole deprojection with `camera_info` → TF to `world` → 2.5 cm shift along the viewing ray (surface → item centre) → grasp orientation facing the shelf → `PoseStamped`.

---

## Design decisions

- **Official packages unchanged.** `bringup.launch.py` includes `ur_simulation_gz/ur_sim_control.launch.py` (with `world_file` and `description_file`) and `ur_moveit_config/ur_moveit.launch.py`. All customisation lives in this workspace.
- **Fixed camera rather than wrist-mounted.** It sees all three shelves at once, gives a single static calibration, and stays clear of the arm in the home pose. The viewing angle was chosen so every shelf level is visible under the board above it.
- **RGB + depth.** Colour identifies *which* item; depth gives *where* it is.
- **6D pose.** Items stand upright on flat shelves, so the 3D position comes from vision and the grasp orientation is a fixed "approach into the shelf" orientation.
- **Non-blocking behaviour tree.** Every action (MoveIt goal, service call, gripper command) is asynchronous. The tree ticks at 10 Hz, and a failure on one item is reported and the next item continues.
- **Planner fallback chain.** Large moves use Pilz PTP, then OMPL, then OMPL. Short approach/retreat/place moves use Pilz LIN (straight line), then OMPL, then OMPL. Joint-space ready waypoints (`config/orchestrator.yaml`) make inverse kinematics converge reliably.
- **Planning scene matches the world.** The shelf, floor, camera and packing table are added as MoveIt collision objects.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| Gazebo GUI "not responding" / stuck at "requesting list of world names" | `export GZ_IP=127.0.0.1` (gz-transport discovery blocked on the network) |
| Spawners "Failed to acquire lock", execution aborted | Run the cleanup command above and relaunch once |
| `'NoneType' object has no attribute 'lower'` at launch | `gz` not on PATH; re-source the environment |
| Gazebo slow on laptops with hybrid graphics | `sudo prime-select nvidia` (NVIDIA) |
| Repeated `ODE Message 2: Trimesh-trimesh contact …` | Physics-engine warning, harmless |
| `Semantic description is not specified…`, `No 3D sensor plugin(s)…` | Harmless warnings from the stock UR MoveIt config |

---

## Roadmap
1. Gripper: a parallel-jaw gripper added to `ur5e_cell.urdf.xacro`, actuated through a ROS 2 `GripperCommand` controller; a Gazebo detachable joint as a grasp-stability fallback. Then set `tcp_offset` to the real gripper length and `use_gripper:=true`.
2. Finish reliability tuning of the orchestrator (ready waypoints, retries).
3. Final demo video and final report.

---

## Demo videos (preliminary)
| File | Shows |
|---|---|
| [`docs/media/phase1_demo.webm`](docs/media/phase1_demo.webm) | Phase 1: UR5e autonomously plans and moves to a pre-grasp pose in front of each of the 5 shelf items (MoveIt 2, shelf as collision obstacle) |
| [`docs/media/phase2_demo.webm`](docs/media/phase2_demo.webm) | Phase 2: the RGB-D camera locates each item (trained classifier + depth + TF) and the arm moves to camera-derived pre-grasp poses |

---

## Repository
Source and full commit history: https://github.com/aadarsh-afk04/ur5e-vision-pick-place
