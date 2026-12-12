#!/usr/bin/env python3
"""Move the shelf, its items and the camera 0.10 m further from the robot (shelf x 0.60 -> 0.70)
so that, with the 0.26 m RG6 gripper, every item can be pulled fully out of the shelf, and set
clean joint-space ready waypoints (verified with UR5e forward/inverse kinematics).
Safe to run more than once. Run:  python3 ~/ur5e_ws/tools/apply_layout_update.py
"""
import os
import re

WS = os.path.expanduser('~/ur5e_ws/src')
results = []


def edit(rel, subs):
    p = os.path.join(WS, rel)
    s = open(p).read()
    total = 0
    for pat, rep in subs:
        s, n = re.subn(pat, rep, s, flags=re.M)
        total += n
    open(p, 'w').write(s)
    results.append(f'{rel}: {total} change(s)')


# 1) Gazebo world: shelf, items, camera  (+0.10 m in x)
edit('ur5e_pick_bringup/worlds/retail_shelf.sdf', [
    (r'<pose>0\.6 0 0 0 0 0</pose>', '<pose>0.7 0 0 0 0 0</pose>'),
    (r'<pose>0\.57 ', '<pose>0.67 '),
    (r'<pose>0 -0\.40 0\.80 0 0\.543 0\.612</pose>', '<pose>0.10 -0.40 0.80 0 0.543 0.612</pose>'),
])
# 2) camera TF in the launch file
edit('ur5e_pick_bringup/launch/bringup.launch.py', [
    (r"CAMERA_POSE = \['0\.0', ", "CAMERA_POSE = ['0.10', "),
])
# 3) MoveIt planning scene
edit('ur5e_pick_motion/ur5e_pick_motion/scene_setup.py', [
    (r'^SHELF_X = 0\.6 ', 'SHELF_X = 0.7 '),
    (r"_box\('camera', \(0\.12, 0\.16, 0\.10\), \(0\.0, -0\.40, 0\.80\)\)",
     "_box('camera', (0.12, 0.16, 0.10), (0.10, -0.40, 0.80))"),
])
# 4) ground truth / demos / dataset collector
edit('ur5e_pick_motion/ur5e_pick_motion/phase1_demo.py', [
    (r'\(0\.57, ', '(0.67, '),
    (r'^PREGRASP_X = 0\.36 .*$', 'PREGRASP_X = 0.35                                      # tool0 x: 0.67 - 0.26 (RG6 TCP) - 0.06'),
])
edit('ur5e_pick_motion/ur5e_pick_motion/phase2_demo.py', [
    (r'^PREGRASP_BACKOFF = 0\.21 .*$', 'PREGRASP_BACKOFF = 0.32   # tool0 stops 0.26 m (RG6 TCP) + 0.06 m in front of the item centre'),
])
edit('ur5e_pick_perception/ur5e_pick_perception/collect_dataset.py', [
    (r'\(0\.57, ', '(0.67, '),
    (r'random\.uniform\(0\.53, 0\.62\)', 'random.uniform(0.63, 0.72)'),
])
# 5) orchestrator: separate (longer) retreat so the held item fully clears the shelf front
edit('ur5e_pick_orchestrator/ur5e_pick_orchestrator/orchestrator.py', [
    (r"^(\s*)self\.pre = p\('pregrasp_distance', 0\.06\)\.value\n(?!\s*self\.retreat)",
     r"\1self.pre = p('pregrasp_distance', 0.06).value\n\1self.retreat = p('retreat_distance', 0.16).value\n"),
    (r'\(x - self\.tcp - self\.pre, y, z \+ 0\.02\)', '(x - self.tcp - self.retreat, y, z + 0.02)'),
])
# 6) orchestrator config: retreat distance + clean ready waypoints (tool0 at (0.26,0,0.45) facing shelf;
#    ready_table = same arm shape rotated +90 deg at the base -> tool0 at (0,0.26,0.45) facing table)
p = os.path.join(WS, 'ur5e_pick_bringup/config/orchestrator.yaml')
s = open(p).read()
if 'retreat_distance' not in s:
    s = s.replace('    grasp_z_offset:', '    retreat_distance: 0.16    # pull-out distance after grasping (item clears the shelf)\n    grasp_z_offset:')
s = re.sub(r'^(\s*ready_shelf:).*$', r'\1 [-0.981, -2.337, 2.129, 0.208, 0.59, -1.571]', s, flags=re.M)
s = re.sub(r'^(\s*ready_table:).*$', r'\1 [0.59, -2.337, 2.129, 0.208, 0.59, -1.571]', s, flags=re.M)
open(p, 'w').write(s)
results.append('ur5e_pick_bringup/config/orchestrator.yaml: retreat_distance + ready waypoints set')

print('\n'.join(results))
print('\nExpected: sdf 7, launch 1, scene_setup 2, phase1 6, phase2 1, collect_dataset 6, orchestrator 2')
