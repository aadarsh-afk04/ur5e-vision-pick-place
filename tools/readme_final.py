import os, re, subprocess
WS = os.path.expanduser('~/ur5e_ws')
R = os.path.join(WS, 'README.md')
s = open(R).read()

# ---------------------------------------------------------------- 1. Repository layout (generated from the real tree)
NOTES = {
 'src': '', 'docs': 'report and demo videos', 'tools': 'helper scripts (cleanup, integration, docs)',
 'ur5e_pick_bringup': 'launch files, Gazebo world, robot description, config',
 'bringup.launch.py': 'Gazebo + UR5e + RG6 + controllers + MoveIt + RViz + camera bridge/TF + item release',
 'pick_system.launch.py': 'perception node + behaviour-tree orchestrator',
 'retail_shelf.sdf': 'shelf, 5 items, RGB-D camera, packing table',
 'ur5e_cell.urdf.xacro': 'UR5e + RG6 on tool0 + gripper ros2_control + 5 DetachableJoints',
 'orchestrator.yaml': 'orchestrator parameters (TCP, distances, gripper angles, ready waypoints)',
 'ur_rg6_controllers.yaml': 'UR controllers + gripper_controller (GripperActionController)',
 'rg6_gripper_description': 'OnRobot RG6 gripper ported to ROS 2 / Gazebo Harmonic (MIT)',
 'rg6_gripper.urdf.xacro': 'gripper macro + ros2_control macro (1 actuated joint, 5 mimic joints)',
 'ur5e_pick_interfaces': 'custom ROS interfaces',
 'Order.msg': '/order: string[] items', 'LocateItem.srv': 'item name -> 6D PoseStamped in world',
 'ur5e_pick_motion': 'MoveIt 2 client, planning scene, demos, tools',
 'moveit_client.py': 'MoveGroup action wrapper (joint/pose goals, Pilz/OMPL selection)',
 'scene_setup.py': 'collision objects (shelf, floor, camera, table) + gripper ACM',
 'phase1_demo.py': 'Phase 1: autonomous goals in front of every item',
 'phase2_demo.py': 'Phase 2: camera-located items -> pre-grasp poses',
 'goto_pose.py': 'move tool0 to a pose, print/save joint angles',
 'gripper_cmd.py': 'send one GripperCommand (calibration/test)',
 'release_items.py': 'detach all items from the gripper at start-up',
 'ur5e_pick_perception': 'RGB-D perception',
 'vision.py': 'segmentation, features, deprojection, transforms',
 'camera_io.py': 'synchronised RGB + depth + camera_info listener',
 'collect_dataset.py': 'auto-labelled dataset generation in Gazebo',
 'train_classifier.py': 'RandomForest training + report',
 'item_locator.py': '/locate_item service + /perception/debug_image',
 'features.csv': 'auto-labelled training data', 'item_classifier.joblib': 'trained model',
 'training_report.txt': 'precision/recall, confusion matrix',
 'ur5e_pick_orchestrator': 'PyTrees behaviour-tree orchestrator',
 'behaviours.py': 'non-blocking behaviours (MoveArm, LocateItem, Gripper, GraspLink, ...)',
 'orchestrator.py': '/order -> behaviour tree -> perception + MoveIt + gripper',
 'REPORT.md': 'what was done and how', 'media': 'demo videos',
 'cleanup.sh': 'stop leftover simulation processes safely',
 'check_and_fix.py': 'verify/repair all integration fixes',
 'apply_gripper_update.py': 'mount RG6, generate gripper controllers',
 'apply_layout_update.py': 'shelf/camera layout + waypoints',
 'finalize_docs.py': 'documentation generator',
}
SKIP_DIRS = {'__pycache__', 'test', 'resource', 'images', 'build', 'install', 'log', '.git', 'include'}
SKIP_FILES = {'setup.cfg', '__init__.py', 'package.xml', 'CMakeLists.txt', 'setup.py'}
def tree(root, prefix=''):
    lines = []
    entries = sorted(e for e in os.listdir(root) if not e.startswith('.') and e not in SKIP_DIRS)
    entries = [e for e in entries if os.path.isdir(os.path.join(root, e)) or e not in SKIP_FILES]
    for i, e in enumerate(entries):
        p = os.path.join(root, e); last = i == len(entries) - 1
        conn, ext = ('└── ', '    ') if last else ('├── ', '│   ')
        if os.path.isdir(p):
            if e == 'meshes':
                n = len([f for f in os.listdir(p) if f.lower().endswith('.stl')])
                lines.append(f'{prefix}{conn}meshes/  # {n} STL meshes'); continue
            note = '' if e == os.path.basename(root.rstrip('/')) or (e.startswith('ur5e_pick_') and os.path.basename(root) == e) else NOTES.get(e, '')
            if e == os.path.basename(os.path.dirname(p)) : note = ''
            lines.append(f'{prefix}{conn}{e}/' + (f'  # {note}' if note else ''))
            lines += tree(p, prefix + ext)
        else:
            note = NOTES.get(e, '')
            lines.append(f'{prefix}{conn}{e}' + (f'  # {note}' if note else ''))
    return lines
body = ['ur5e_ws/']
tops = [t for t in ['src', 'docs', 'tools'] if os.path.isdir(os.path.join(WS, t))]
for t in ['README.md', 'LICENSE']:
    pass
for i, t in enumerate(tops):
    last = False
    body.append(('├── ' ) + t + '/' + (f'  # {NOTES[t]}' if NOTES.get(t) else ''))
    body += tree(os.path.join(WS, t), '│   ')
body += ['├── LICENSE  # Apache-2.0 (rg6_gripper_description: MIT)', '└── README.md']
layout = ('## Repository layout\n\n```\n' + '\n'.join(body) + '\n```\n\n'
          'Each package keeps its standard ROS 2 files (`package.xml`, `CMakeLists.txt` or `setup.py`) - omitted above for brevity.\n')
s, n1 = re.subn(r'## Repository layout\n.*?(?=\n---\n)', layout.rstrip('\n'), s, count=1, flags=re.S)

# ---------------------------------------------------------------- 2. Install (add gripper controllers)
s = s.replace('ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-py-trees-ros \\',
              'ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gripper-controllers ros-jazzy-py-trees-ros \\')

# ---------------------------------------------------------------- 3. Running (final procedure)
running = r'''## Running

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
'''
s, n2 = re.subn(r'## Running\n.*?(?=\n---\n)', running.rstrip('\n'), s, count=1, flags=re.S)
open(R, 'w').write(s)
print(f'README: layout section replaced={n1}, running section replaced={n2} (expect 1, 1)')
