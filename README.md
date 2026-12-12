# UR5e Vision-Guided Pick-and-Place in Simulation

A ROS 2 Jazzy + Gazebo Harmonic system in which a **UR5e** arm finds items on a retail shelf with an **RGB-D camera and a trained classifier**, plans with **MoveIt 2**, and runs pick-and-place sequences ordered on the **`/order`** topic through a **PyTrees behaviour tree**.

> **Status: complete.** All three phases work end-to-end: a single `/order` message makes the UR5e locate each item with the RGB-D camera, pick it with the RG6 gripper and place it on the packing table (4/4 items in the final test). See [`docs/REPORT.md`](docs/REPORT.md).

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
- [Gripper integration](#gripper-integration)
- [Demo videos](#demo-videos)
- [Future work](#future-work)

---

## Status

| Milestone | Content | State |
|---|---|---|
| **M1** | UR5e in Gazebo (official `ur_simulation_gz`), retail shelf world with 5 items, MoveIt 2 planning, launch files, autonomous goal-reaching node | ✅ Complete |
| **M2** | Fixed RGB-D camera in Gazebo, ROS bridge, robot-camera TF, auto-labelled dataset, trained classifier, 6D pose service | ✅ Complete (localisation error 0.2–0.8 cm) |
| **M3a** | `/order` topic → PyTrees behaviour tree → perception + MoveIt pick-and-place waypoints, per-item failure handling, `/order_status` | ✅ Complete |
| **M3b** | OnRobot RG6 gripper (ported to ROS 2) on `tool0`, `GripperActionController`, grasp stabilised with Gazebo DetachableJoint | ✅ Complete (4/4 items picked and placed) |

---

## System overview

```
                 /order (ur5e_pick_interfaces/Order)
                               │
                               ▼
┌──────────────────────────────────────────────────────────┐
│ pick_orchestrator (PyTrees behaviour tree)               │
│  PopNextItem → MoveToObserve → LocateItem → ReadyShelf → │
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
- Shelf centred at x = 0.7 m: 0.3 m deep, 0.8 m wide, boards at z = 0.10 / 0.35 / 0.60 m.
- Items: `red_box`, `green_can` (top), `blue_box`, `yellow_can` (middle), `orange_box` (bottom).
- RGB-D camera at (0.10, −0.40, 0.80) m, yaw 35°, pitch 31° down, looking at the shelf.
- Packing table (drop-off) at (−0.1, 0.70) m, top at 0.30 m.

---

## Repository layout

```
ur5e_ws/
├── src/
│   ├── rg6_gripper_description/  # OnRobot RG6 gripper ported to ROS 2 / Gazebo Harmonic (MIT)
│   │   ├── LICENSE
│   │   ├── README.md
│   │   ├── meshes/  # 8 STL meshes
│   │   └── urdf/
│   │       └── rg6_gripper.urdf.xacro  # gripper macro + ros2_control macro (1 actuated joint, 5 mimic joints)
│   ├── ur5e_pick_bringup/  # launch files, Gazebo world, robot description, config
│   │   ├── config/
│   │   │   ├── orchestrator.yaml  # orchestrator parameters (TCP, distances, gripper angles, ready waypoints)
│   │   │   └── ur_rg6_controllers.yaml  # UR controllers + gripper_controller (GripperActionController)
│   │   ├── launch/
│   │   │   ├── bringup.launch.py  # Gazebo + UR5e + RG6 + controllers + MoveIt + RViz + camera bridge/TF + item release
│   │   │   └── pick_system.launch.py  # perception node + behaviour-tree orchestrator
│   │   ├── src/
│   │   ├── urdf/
│   │   │   └── ur5e_cell.urdf.xacro  # UR5e + RG6 on tool0 + gripper ros2_control + 5 DetachableJoints
│   │   └── worlds/
│   │       └── retail_shelf.sdf  # shelf, 5 items, RGB-D camera, packing table
│   ├── ur5e_pick_interfaces/  # custom ROS interfaces
│   │   ├── msg/
│   │   │   └── Order.msg  # /order: string[] items
│   │   └── srv/
│   │       └── LocateItem.srv  # item name -> 6D PoseStamped in world
│   ├── ur5e_pick_motion/  # MoveIt 2 client, planning scene, demos, tools
│   │   └── ur5e_pick_motion/
│   │       ├── goto_pose.py  # move tool0 to a pose, print/save joint angles
│   │       ├── gripper_cmd.py  # send one GripperCommand (calibration/test)
│   │       ├── moveit_client.py  # MoveGroup action wrapper (joint/pose goals, Pilz/OMPL selection)
│   │       ├── phase1_demo.py  # Phase 1: autonomous goals in front of every item
│   │       ├── phase2_demo.py  # Phase 2: camera-located items -> pre-grasp poses
│   │       ├── release_items.py  # detach all items from the gripper at start-up
│   │       └── scene_setup.py  # collision objects (shelf, floor, camera, table) + gripper ACM
│   ├── ur5e_pick_orchestrator/  # PyTrees behaviour-tree orchestrator
│   │   └── ur5e_pick_orchestrator/
│   │       ├── behaviours.py  # non-blocking behaviours (MoveArm, LocateItem, Gripper, GraspLink, ...)
│   │       └── orchestrator.py  # /order -> behaviour tree -> perception + MoveIt + gripper
│   └── ur5e_pick_perception/  # RGB-D perception
│       ├── dataset/
│       │   └── features.csv  # auto-labelled training data
│       ├── models/
│       │   ├── item_classifier.joblib  # trained model
│       │   └── training_report.txt  # precision/recall, confusion matrix
│       └── ur5e_pick_perception/
│           ├── camera_io.py  # synchronised RGB + depth + camera_info listener
│           ├── collect_dataset.py  # auto-labelled dataset generation in Gazebo
│           ├── item_locator.py  # /locate_item service + /perception/debug_image
│           ├── train_classifier.py  # RandomForest training + report
│           └── vision.py  # segmentation, features, deprojection, transforms
├── docs/  # report and demo videos
│   ├── REPORT.md  # what was done and how
│   └── media/  # demo videos
│       ├── phase1_demo.webm
│       ├── phase2_demo.webm
│       ├── phase3a_orchestration_demo.webm
│       └── phase3b_gripper_pick_place.webm
├── tools/  # helper scripts (cleanup, integration, docs)
│   ├── apply_gripper_update.py  # mount RG6, generate gripper controllers
│   ├── apply_layout_update.py  # shelf/camera layout + waypoints
│   ├── check_and_fix.py  # verify/repair all integration fixes
│   ├── cleanup.sh  # stop leftover simulation processes safely
│   ├── finalize_docs.py  # documentation generator
│   └── readme_final.py
├── LICENSE  # Apache-2.0 (rg6_gripper_description: MIT)
└── README.md
```

Each package keeps its standard ROS 2 files (`package.xml`, `CMakeLists.txt` or `setup.py`) - omitted above for brevity.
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
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gripper-controllers ros-jazzy-py-trees-ros \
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

Three terminals. In each: `cd ~/ur5e_ws && source install/setup.bash` (or `setup.zsh`).

**Terminal 1: simulation, MoveIt, RViz, camera, gripper**
```bash
./tools/cleanup.sh                                       # stop leftovers from earlier runs (never kills terminals)
ros2 launch ur5e_pick_bringup bringup.launch.py          # gazebo_gui:=false for headless
```
Wait for `All items released - ready.` (about 35 s; the items are briefly fixed to the gripper at spawn).

**Terminal 2: perception + behaviour-tree orchestrator**
```bash
ros2 control list_controllers      # joint_state_broadcaster, scaled_joint_trajectory_controller, gripper_controller: active
ros2 launch ur5e_pick_bringup pick_system.launch.py
```
Wait for `Orchestrator ready (gripper: ON, tcp_offset 0.26 m, ready waypoints: yes)`.

**Terminal 3: place an order**
```bash
ros2 topic echo /order_status std_msgs/msg/String &
ros2 topic pub --once /order ur5e_pick_interfaces/msg/Order "{items: ['red_box', 'green_can', 'blue_box', 'yellow_can']}"
```
Each item: observe → locate (camera) → ready_shelf → pre-grasp → open → approach → close + attach → retreat →
ready_table → pre-place → place → detach + open → post-place. The orchestrator prints the live behaviour tree.

**Other entry points**
```bash
ros2 run ur5e_pick_motion gripper_cmd -0.5        # open   (positive closes, e.g. 0.5)
ros2 run ur5e_pick_motion phase1_demo             # Phase 1 demo (ground-truth goals)
ros2 run ur5e_pick_perception item_locator        # perception service alone
ros2 run ur5e_pick_motion phase2_demo             # Phase 2 demo (camera-derived goals, prints error vs ground truth)
ros2 service call /locate_item ur5e_pick_interfaces/srv/LocateItem "{item_name: 'red_box'}"
ros2 run rqt_image_view rqt_image_view /perception/debug_image
ros2 run ur5e_pick_motion goto_pose 0.30 0.0 0.45 shelf   # move tool0, print joint angles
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

## Gripper integration
- **Model:** OnRobot RG6 from [Zhengxuez/rg6_gripper_description](https://github.com/Zhengxuez/rg6_gripper_description) (MIT),
  ported to ROS 2 Jazzy / Gazebo Harmonic in `src/rg6_gripper_description`: ament package, prefixed links,
  unique `*_joint` names (Gazebo requires unique names), corrected inner-link inertia, xacro macro + ros2_control block.
- **Mounting:** on `tool0`, rotated 90° about the tool axis so the fingers close horizontally when facing the shelf; TCP 0.26 m from the flange.
- **Actuation from ROS 2:** one position-controlled joint (`rg6_l_out_joint`, positive = close); the other five finger joints
  follow through URDF `<mimic>` tags (gz_ros2_control). `position_controllers/GripperActionController` exposes
  `control_msgs/action/GripperCommand` on `/gripper_controller/gripper_cmd`.
- **Grasp stabilisation:** physics-only grasps tend to slip in simulation, so when the fingers close the item is also
  fixed to the wrist with a Gazebo `DetachableJoint` (one per item, `/grasp/<item>/attach|detach`), and released before the fingers open.
- **MoveIt:** the gripper is part of the robot model, so plans keep the gripper clear of the shelf; allowed-collision entries
  are added for the gripper's own adjacent links.
- **Layout:** with the gripper's 0.26 m reach the shelf, items and camera were moved 0.10 m further from the robot
  (shelf centre x = 0.70 m) so every item can be pulled fully out of the shelf.

Quick test (simulation running):
```bash
ros2 run ur5e_pick_motion gripper_cmd -0.5   # open
ros2 run ur5e_pick_motion gripper_cmd 0.5    # close
```

---

## Demo videos
| File | Shows |
|---|---|
| [`docs/media/phase1_demo.webm`](docs/media/phase1_demo.webm) | **Phase 1:** UR5e autonomously plans and moves to a pre-grasp pose in front of each shelf item (MoveIt 2, shelf as a collision obstacle) |
| [`docs/media/phase2_demo.webm`](docs/media/phase2_demo.webm) | **Phase 2:** the RGB-D camera locates each item (trained classifier + depth + TF) and the arm moves to camera-derived pre-grasp poses |
| [`docs/media/phase3a_orchestration_demo.webm`](docs/media/phase3a_orchestration_demo.webm) | **Phase 3a:** an order on `/order` runs the PyTrees behaviour tree through the full pick-and-place waypoint sequence (before the gripper) |
| [`docs/media/phase3b_gripper_pick_place.webm`](docs/media/phase3b_gripper_pick_place.webm) | **Phase 3b (final):** RG6 gripper picks red_box, green_can, blue_box, yellow_can from the shelf and places them on the packing table, all driven by one `/order` message |

---

## Future work
- `orange_box` on the bottom shelf needs a nearly fully folded elbow to be pulled out with the 0.26 m gripper; a lower
  robot mount (pedestal) or a top-down grasp would make the bottom level as reliable as the others.
- Physics-only grasping (friction tuning) instead of the DetachableJoint stabilisation.
- Attach the held item to the MoveIt planning scene while carrying it.

---

## Repository
Source code and full commit history: **https://github.com/aadarsh-afk04/ur5e-vision-pick-place**
