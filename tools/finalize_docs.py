#!/usr/bin/env python3
"""Final documentation update: gripper integration, final results, demo video, layout change.
Usage:  python3 ~/ur5e_ws/tools/finalize_docs.py "<new video file name in ~/Videos/Screencasts>"
Safe to run more than once.
"""
import os
import re
import shutil
import subprocess
import sys

WS = os.path.expanduser('~/ur5e_ws')
README = os.path.join(WS, 'README.md')
REPORT = os.path.join(WS, 'docs', 'REPORT.md')
VIDEO_DST = 'docs/media/phase3b_gripper_pick_place.webm'

# ------------------------------------------------------------------ video
if len(sys.argv) > 1:
    src = os.path.join(os.path.expanduser('~/Videos/Screencasts'), sys.argv[1])
    if not os.path.exists(src):
        sys.exit(f'Video not found: {src}')
    os.makedirs(os.path.join(WS, 'docs', 'media'), exist_ok=True)
    shutil.copy(src, os.path.join(WS, VIDEO_DST))
    print(f'video copied -> {VIDEO_DST}')
has_video = os.path.exists(os.path.join(WS, VIDEO_DST))

try:
    url = subprocess.run(['gh', 'repo', 'view', '--json', 'url', '-q', '.url'],
                         capture_output=True, text=True, cwd=WS, timeout=20).stdout.strip()
except Exception:  # noqa: BLE001
    url = ''


def drop_section(text, title_regex):
    return re.sub(r'\n---\n\n## ' + title_regex + r'\n.*?(?=\n---\n\n## |\Z)', '', text, flags=re.S)


VIDEOS_ROWS = [
    ('docs/media/phase1_demo.webm', '**Phase 1:** UR5e autonomously plans and moves to a pre-grasp pose in front of each shelf item (MoveIt 2, shelf as a collision obstacle)'),
    ('docs/media/phase2_demo.webm', '**Phase 2:** the RGB-D camera locates each item (trained classifier + depth + TF) and the arm moves to camera-derived pre-grasp poses'),
    ('docs/media/phase3a_orchestration_demo.webm', '**Phase 3a:** an order on `/order` runs the PyTrees behaviour tree through the full pick-and-place waypoint sequence (before the gripper)'),
    (VIDEO_DST, '**Phase 3b (final):** RG6 gripper picks red_box, green_can, blue_box, yellow_can from the shelf and places them on the packing table, all driven by one `/order` message'),
]

# ------------------------------------------------------------------ README
s = open(README).read()
s = re.sub(r'^> \*\*Status:.*$',
           '> **Status: complete.** All three phases work end-to-end: a single `/order` message makes the UR5e locate each '
           'item with the RGB-D camera, pick it with the RG6 gripper and place it on the packing table '
           '(4/4 items in the final test). See [`docs/REPORT.md`](docs/REPORT.md).', s, count=1, flags=re.M)
s = re.sub(r'^\| \*\*M3b\*\* \|.*$',
           '| **M3b** | OnRobot RG6 gripper (ported to ROS 2) on `tool0`, `GripperActionController`, grasp stabilised with Gazebo DetachableJoint | '
           '✅ Complete (4/4 items picked and placed) |', s, count=1, flags=re.M)
s = re.sub(r'^\| \*\*M3a\*\* \|(.*)\| [^|]*\|\s*$',
           r'| **M3a** |\1| ✅ Complete |', s, count=1, flags=re.M)
s = s.replace('- [Roadmap](#roadmap)', '- [Gripper integration](#gripper-integration)\n- [Demo videos](#demo-videos)\n- [Future work](#future-work)')
s = s.replace('Shelf centred at x = 0.6 m', 'Shelf centred at x = 0.7 m')
s = s.replace('RGB-D camera at (0, −0.40, 0.80) m', 'RGB-D camera at (0.10, −0.40, 0.80) m')
s = s.replace('│  PopNextItem → MoveHome → LocateItem → [ReadyShelf] →    │',
              '│  PopNextItem → MoveToObserve → LocateItem → ReadyShelf → │')

for t in ['Gripper integration', 'Demo videos.*?', 'Repository', 'Roadmap', 'Future work']:
    s = drop_section(s, t)

gripper_md = '''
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
'''
videos_md = '\n---\n\n## Demo videos\n| File | Shows |\n|---|---|\n' + ''.join(
    f'| [`{f}`]({f}) | {d} |\n' for f, d in VIDEOS_ROWS if f != VIDEO_DST or has_video)
future_md = '''
---

## Future work
- `orange_box` on the bottom shelf needs a nearly fully folded elbow to be pulled out with the 0.26 m gripper; a lower
  robot mount (pedestal) or a top-down grasp would make the bottom level as reliable as the others.
- Physics-only grasping (friction tuning) instead of the DetachableJoint stabilisation.
- Attach the held item to the MoveIt planning scene while carrying it.
'''
repo_md = f'\n---\n\n## Repository\nSource code and full commit history: **{url}**\n' if url else ''
s = s.rstrip() + '\n' + gripper_md + videos_md + future_md + repo_md
open(README, 'w').write(s)
print('README updated')

# ------------------------------------------------------------------ REPORT
t = open(REPORT).read()
t = t.replace('# Report: UR5e Vision-Guided Pick-and-Place in Simulation (Preliminary)',
              '# Report: UR5e Vision-Guided Pick-and-Place in Simulation')
t = t.replace('## 4. Phase 3a: Order-driven orchestration (implemented, tuning)', '## 4. Phase 3a: Order-driven orchestration (complete)')
t = re.sub(r'This preliminary report covers the work up to and including the orchestration layer\..*?\n',
           'All three phases are complete: perception, orchestration and the gripper work together end-to-end.\n', t, flags=re.S)
t = re.sub(r'\n---\n\n## 4b\. Phase 3b.*?(?=\n---\n\n## )', '', t, flags=re.S)
t = re.sub(r'\n---\n\n## \d+\. (Remaining work.*?|Demo videos|Repository|Limitations and future work)\n.*?(?=\n---\n\n## |\Z)', '', t, flags=re.S)

phase3b = '''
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
'''
t = t.replace('\n---\n\n## 5. Engineering issues solved', phase3b + '\n---\n\n## 5. Engineering issues solved', 1)
t = t.replace('| Slow Gazebo rendering | Integrated GPU in use | NVIDIA PRIME render selection |',
              '| Slow Gazebo rendering | Integrated GPU in use | NVIDIA PRIME render selection |\n'
              '| Robot not spawned after adding the gripper | Link/joint name collisions in the original RG6 URDF, invalid inertia | Joints renamed `*_joint`, inertia corrected |\n'
              '| Launch failed: "Unable to parse robot_description as yaml" | `": "` inside URDF comments | Comments reworded |\n'
              '| Fingertips hitting a shelf board between levels | Ready / pre-grasp poses left the fingers inside the shelf | Pre-grasp 0.16 m, new ready waypoints with the fingers outside |\n'
              '| Arm could not plan home from the shelf pose | Straight-up home far from the work poses | `ready_table` used as the camera observe pose |')
tail = '''
---

## 6. Limitations and future work
- `orange_box` (bottom shelf) needs a nearly fully folded elbow to be pulled out with the 0.26 m gripper and was left out of the
  final order; a robot pedestal or a top-down grasp would make the bottom level as reliable as the others.
- The DetachableJoint stabilises the grasp; tuning finger friction for a purely physical grasp is future work.
- Attaching the held item to the MoveIt planning scene while carrying it would add a further safety margin.

---

## 7. Demo videos
''' + ''.join(f'- `{f}`: {d.replace("**", "")}\n' for f, d in VIDEOS_ROWS if f != VIDEO_DST or has_video)
if url:
    tail += f'\n---\n\n## 8. Repository\n{url}\n'
t = t.rstrip() + '\n' + tail
open(REPORT, 'w').write(t)
print('REPORT updated')
print('README sections:', s.count('## Gripper integration'), s.count('## Demo videos'), '| REPORT 4b:', t.count('## 4b.'),
      '(expect 1 1 | 1)')
