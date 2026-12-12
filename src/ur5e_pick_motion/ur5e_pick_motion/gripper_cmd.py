"""Send one GripperCommand and report the result + final rg6_l_out angle (for calibration).

Usage: ros2 run ur5e_pick_motion gripper_cmd POSITION [MAX_EFFORT]
       (positive closes, negative opens; e.g. -0.5 open, 0.25 holding a 5 cm item)
"""
import sys

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState


def main():
    args = remove_ros_args(sys.argv)[1:]
    if not args:
        print(__doc__)
        return
    rclpy.init()
    node = Node('gripper_cmd')
    client = ActionClient(node, GripperCommand, '/gripper_controller/gripper_cmd')
    if not client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error('/gripper_controller/gripper_cmd not available (is gripper_controller active?)')
        return
    goal = GripperCommand.Goal()
    goal.command.position = float(args[0])
    goal.command.max_effort = float(args[1]) if len(args) > 1 else 50.0
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send)
    handle = send.result()
    if handle is None or not handle.accepted:
        node.get_logger().error('Goal rejected')
    else:
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res, timeout_sec=15.0)
        r = res.result()
        if r is not None:
            g = r.result
            print(f'result: position={g.position:.3f} reached_goal={g.reached_goal} stalled={g.stalled}')
    got, js = wait_for_message(JointState, node, '/joint_states', time_to_wait=3.0)
    if got and 'rg6_l_out_joint' in js.name:
        print(f'rg6_l_out = {js.position[js.name.index("rg6_l_out_joint")]:.3f} rad')
    node.destroy_node()
    rclpy.shutdown()
