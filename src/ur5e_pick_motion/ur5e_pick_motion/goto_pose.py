"""Move tool0 to (x, y, z) facing 'shelf' (+x) or 'table' (+y), print the joint angles,
and optionally save them as a waypoint in ur5e_pick_bringup/config/orchestrator.yaml.

Usage: ros2 run ur5e_pick_motion goto_pose X Y Z shelf|table [ready_shelf|ready_table]
"""
import os
import re
import sys

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState

from ur5e_pick_motion.moveit_client import UR_JOINTS, MoveItClient
from ur5e_pick_motion.scene_setup import apply_scene

FACING = {'shelf': (0.0, 0.7071068, 0.0, 0.7071068), 'table': (-0.5, 0.5, 0.5, 0.5)}
CONFIG = os.path.expanduser('~/ur5e_ws/src/ur5e_pick_bringup/config/orchestrator.yaml')


def main():
    args = remove_ros_args(sys.argv)[1:]
    if len(args) < 4 or args[3] not in FACING:
        print(__doc__)
        return
    x, y, z = map(float, args[:3])
    save_as = args[4] if len(args) > 4 else None

    rclpy.init()
    node = Node('goto_pose')
    apply_scene(node)
    arm = MoveItClient(node)
    ok = False
    for attempt in range(1, 4):
        ok = arm.move_to_pose((x, y, z), FACING[args[3]], f'goto ({x}, {y}, {z}) facing {args[3]} [try {attempt}]')
        if ok:
            break
    if not ok:
        node.get_logger().error('Could not reach the pose - try a slightly different point')
    else:
        got, msg = wait_for_message(JointState, node, '/joint_states', time_to_wait=5.0)
        if got:
            pos = dict(zip(msg.name, msg.position))
            joints = [round(pos[j], 4) for j in UR_JOINTS]
            print(f'\nJoint angles: {joints}\n')
            if save_as:
                text = open(CONFIG).read()
                text, n = re.subn(rf'^(\s*{save_as}:).*$', rf'\1 {joints}', text, flags=re.M)
                open(CONFIG, 'w').write(text)
                print(f'Saved as {save_as} in {CONFIG}' if n else f'{save_as} not found in {CONFIG}')
    node.destroy_node()
    rclpy.shutdown()
