#!/usr/bin/env python3
"""Check (and repair if needed) every fix applied to the UR5e + RG6 workspace.
Safe to run any number of times. Prints OK / FIXED / MISSING for each item.
Run from a sourced terminal:  python3 ~/ur5e_ws/tools/check_and_fix.py
"""
import os
import re

WS = os.path.expanduser('~/ur5e_ws/src')
report = []


def path(rel):
    return os.path.join(WS, rel)


def check(label, rel, ok_test, fixes=()):
    """ok_test(text)->bool; fixes = [(regex, replacement), ...] applied if not ok."""
    p = path(rel)
    if not os.path.exists(p):
        report.append(('MISSING', label, rel))
        return
    s = open(p).read()
    if ok_test(s):
        report.append(('OK', label, ''))
        return
    for pat, rep in fixes:
        s = re.sub(pat, rep, s, flags=re.M)
    if fixes and ok_test(s):
        open(p, 'w').write(s)
        report.append(('FIXED', label, ''))
    else:
        report.append(('PROBLEM', label, f'{rel} - paste this line to Claude'))


# ---------------- gripper description ----------------
G = 'rg6_gripper_description/urdf/rg6_gripper.urdf.xacro'
check('RG6: unique joint names (*_joint)', G,
      lambda s: '<joint name="${prefix}l_out_joint"' in s and '<mimic joint="${prefix}l_out_joint"' in s
      and '<xacro:rg6_mimic_joint name="${prefix}r_tip_joint"/>' in s,
      [(r'<joint name="\$\{prefix\}(g_main|l_out|r_out|l_tip|r_tip)"', r'<joint name="${prefix}\1_joint"'),
       (r'<mimic joint="\$\{prefix\}l_out"', '<mimic joint="${prefix}l_out_joint"'),
       (r'<xacro:rg6_mimic_joint name="\$\{prefix\}(r_out|l_tip|r_tip)"/>', r'<xacro:rg6_mimic_joint name="${prefix}\1_joint"/>')])
check('RG6: valid inner-link inertia', G,
      lambda s: 'ixz="-2.2e-05"' not in s and 'ixz="2.2e-05"' not in s,
      [(r'ixz="-?2\.2e-05"', 'ixz="0.0"')])
check('RG6: no "colon+space" in comments', G,
      lambda s: 'ros2_control: position' not in s and '(MIT, see LICENSE):' not in s,
      [(r'ros2_control: position', 'ros2_control - position'), (r'\(MIT, see LICENSE\):', '(MIT, see LICENSE) -')])

# ---------------- robot cell ----------------
C = 'ur5e_pick_bringup/urdf/ur5e_cell.urdf.xacro'
check('Cell: RG6 mounted + 5 detachable joints', C,
      lambda s: 'xacro:rg6_gripper prefix="rg6_"' in s and s.count('gz-sim-detachable-joint-system') == 5)
check('Cell: no "colon+space" in comments', C,
      lambda s: 'Grasp stabilisation: one' not in s,
      [(r'Grasp stabilisation: one', 'Grasp stabilisation - one')])

# ---------------- controllers ----------------
Y = 'ur5e_pick_bringup/config/ur_rg6_controllers.yaml'
check('Controllers: gripper_controller on rg6_l_out_joint', Y,
      lambda s: re.search(r'joint: rg6_l_out_joint\s*$', s, re.M) is not None and 'GripperActionController' in s,
      [(r'joint: rg6_l_out\s*$', 'joint: rg6_l_out_joint')])
check('Tool: gripper_cmd reads rg6_l_out_joint', 'ur5e_pick_motion/ur5e_pick_motion/gripper_cmd.py',
      lambda s: "'rg6_l_out_joint'" in s or '"rg6_l_out_joint"' in s,
      [(r"'rg6_l_out'", "'rg6_l_out_joint'"), (r'"rg6_l_out"', '"rg6_l_out_joint"')])

# ---------------- layout (shelf at x = 0.70) ----------------
check('World: shelf at x=0.70, items at x=0.67, camera at x=0.10', 'ur5e_pick_bringup/worlds/retail_shelf.sdf',
      lambda s: '<pose>0.7 0 0 0 0 0</pose>' in s and s.count('<pose>0.67 ') == 5
      and '<pose>0.10 -0.40 0.80 0 0.543 0.612</pose>' in s,
      [(r'<pose>0\.6 0 0 0 0 0</pose>', '<pose>0.7 0 0 0 0 0</pose>'), (r'<pose>0\.57 ', '<pose>0.67 '),
       (r'<pose>0 -0\.40 0\.80 0 0\.543 0\.612</pose>', '<pose>0.10 -0.40 0.80 0 0.543 0.612</pose>')])
check('Launch: camera TF x=0.10, gripper spawner, release_items', 'ur5e_pick_bringup/launch/bringup.launch.py',
      lambda s: "CAMERA_POSE = ['0.10'," in s and 'gripper_controller' in s and 'release_items' in s,
      [(r"CAMERA_POSE = \['0\.0', ", "CAMERA_POSE = ['0.10', ")])
check('Scene: SHELF_X=0.7, camera box x=0.10, gripper ACM', 'ur5e_pick_motion/ur5e_pick_motion/scene_setup.py',
      lambda s: re.search(r'^SHELF_X = 0\.7 ', s, re.M) is not None and '(0.10, -0.40, 0.80)' in s
      and 'allow_gripper_collisions' in s,
      [(r'^SHELF_X = 0\.6 ', 'SHELF_X = 0.7 '),
       (r"\(0\.0, -0\.40, 0\.80\)\)", "(0.10, -0.40, 0.80))")])
check('Phase1/2 demos: new ground truth + gripper stand-off', 'ur5e_pick_motion/ur5e_pick_motion/phase1_demo.py',
      lambda s: s.count('(0.67, ') == 5 and re.search(r'^PREGRASP_X = 0\.35', s, re.M) is not None,
      [(r'\(0\.57, ', '(0.67, '), (r'^PREGRASP_X = 0\.36 .*$', 'PREGRASP_X = 0.35   # tool0 x: 0.67 - 0.26 (RG6 TCP) - 0.06')])
check('Phase2 demo: gripper stand-off 0.32', 'ur5e_pick_motion/ur5e_pick_motion/phase2_demo.py',
      lambda s: re.search(r'^PREGRASP_BACKOFF = 0\.32', s, re.M) is not None,
      [(r'^PREGRASP_BACKOFF = 0\.21 .*$', 'PREGRASP_BACKOFF = 0.32   # 0.26 m RG6 TCP + 0.06 m')])
check('Dataset collector: new default poses', 'ur5e_pick_perception/ur5e_pick_perception/collect_dataset.py',
      lambda s: s.count('(0.67, ') == 5 and 'uniform(0.63, 0.72)' in s,
      [(r'\(0\.57, ', '(0.67, '), (r'random\.uniform\(0\.53, 0\.62\)', 'random.uniform(0.63, 0.72)')])

# ---------------- orchestrator ----------------
O = 'ur5e_pick_orchestrator/ur5e_pick_orchestrator/orchestrator.py'
check('Orchestrator: separate retreat distance', O,
      lambda s: "self.retreat = p('retreat_distance', 0.16).value" in s and '(x - self.tcp - self.retreat, y, z + 0.02)' in s,
      [(r"^(\s*)self\.pre = p\('pregrasp_distance', 0\.06\)\.value\n(?!\s*self\.retreat)",
        r"\1self.pre = p('pregrasp_distance', 0.06).value\n\1self.retreat = p('retreat_distance', 0.16).value\n"),
       (r'\(x - self\.tcp - self\.pre, y, z \+ 0\.02\)', '(x - self.tcp - self.retreat, y, z + 0.02)')])
check('Orchestrator: observe pose = ready_table (no straight-up home between items)', O,
      lambda s: "MoveArm('MoveToObserve', n, a, self.g_ready_table if self.ready_table else self.g_home)," in s,
      [(r"MoveArm\('MoveHome', n, a, self\.g_home\),",
        "MoveArm('MoveToObserve', n, a, self.g_ready_table if self.ready_table else self.g_home),")])
check('Orchestrator: gripper attach/detach steps present', O,
      lambda s: "GraspLink('AttachItem'" in s and "GraspLink('DetachItem'" in s)

# ---------------- orchestrator config ----------------
OC = 'ur5e_pick_bringup/config/orchestrator.yaml'
RS = '[-0.588, -2.029, 1.886, 0.144, 0.983, -1.571]'
RT = '[0.983, -2.029, 1.886, 0.144, 0.983, -1.571]'
check('Config: tcp 0.26, gripper ON, ready waypoints', OC,
      lambda s: 'tcp_offset: 0.26' in s and 'use_gripper: true' in s
      and f'ready_shelf: {RS}' in s and f'ready_table: {RT}' in s,
      [(r'^(\s*ready_shelf:).*$', r'\1 ' + RS), (r'^(\s*ready_table:).*$', r'\1 ' + RT)])
# add retreat_distance if it is the only thing missing
p = path(OC)
if os.path.exists(p):
    s = open(p).read()
    if 'retreat_distance' not in s:
        s = s.replace('    grasp_z_offset:', '    retreat_distance: 0.16    # pull-out distance after grasping\n    grasp_z_offset:')
        open(p, 'w').write(s)
        report.append(('FIXED', 'Config: retreat_distance added', ''))

# ---------------- summary ----------------
w = max(len(r[1]) for r in report)
for status, label, note in report:
    print(f'[{status:7s}] {label:{w}s} {note}')
bad = [r for r in report if r[0] in ('MISSING', 'PROBLEM')]
print('\nALL GOOD - rebuild and run.' if not bad else f'\n{len(bad)} item(s) need attention - paste this output to Claude.')
