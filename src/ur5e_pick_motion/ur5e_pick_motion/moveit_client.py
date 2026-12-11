"""Wrapper around MoveIt2's MoveGroup action (/move_action): goal builders + blocking helpers.

Goals can target a specific planning pipeline/planner, e.g.
  pipeline='pilz_industrial_motion_planner', planner='PTP' | 'LIN'   (deterministic)
  pipeline='ompl', planner=''                                         (sampling-based, default)
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, JointConstraint, PositionConstraint,
                             OrientationConstraint, BoundingVolume, MoveItErrorCodes)
from shape_msgs.msg import SolidPrimitive

UR_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


class MoveItClient:
    def __init__(self, node: Node, group='ur_manipulator', ee_link='tool0',
                 frame='world', vel=0.3, acc=0.3, planning_time=10.0):
        self.node = node
        self.group, self.ee_link, self.frame = group, ee_link, frame
        self.vel, self.acc, self.planning_time = vel, acc, planning_time
        self.action_client = ActionClient(node, MoveGroup, 'move_action')

    def wait_for_server(self, timeout=10.0):
        return self.action_client.wait_for_server(timeout_sec=timeout)

    # ---------- goal builders ----------
    def _new_goal(self, pipeline='', planner=''):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = self.group
        r.pipeline_id = pipeline
        r.planner_id = planner
        r.num_planning_attempts = 10
        r.allowed_planning_time = self.planning_time
        r.max_velocity_scaling_factor = self.vel
        r.max_acceleration_scaling_factor = self.acc
        r.start_state.is_diff = True
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    def joint_goal(self, positions, tol=0.01, pipeline='', planner=''):
        goal = self._new_goal(pipeline, planner)
        c = Constraints()
        for name, pos in zip(UR_JOINTS, positions):
            jc = JointConstraint()
            jc.joint_name, jc.position = name, float(pos)
            jc.tolerance_above = jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints = [c]
        return goal

    def pose_goal(self, xyz, quat, pos_tol=0.005, ori_tol=0.05, pipeline='', planner=''):
        goal = self._new_goal(pipeline, planner)
        target = Pose()
        target.position.x, target.position.y, target.position.z = map(float, xyz)
        (target.orientation.x, target.orientation.y,
         target.orientation.z, target.orientation.w) = map(float, quat)

        pc = PositionConstraint()
        pc.header.frame_id, pc.link_name = self.frame, self.ee_link
        region = BoundingVolume()
        region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])]
        region.primitive_poses = [target]
        pc.constraint_region, pc.weight = region, 1.0

        oc = OrientationConstraint()
        oc.header.frame_id, oc.link_name = self.frame, self.ee_link
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = ori_tol
        oc.absolute_z_axis_tolerance = ori_tol
        oc.weight = 1.0

        goal.request.goal_constraints = [Constraints(position_constraints=[pc],
                                                     orientation_constraints=[oc])]
        return goal

    # ---------- blocking helpers (scripts / demos) ----------
    def move_to_joints(self, positions, label='joint goal', tol=0.01):
        return self._execute(self.joint_goal(positions, tol), label)

    def move_to_pose(self, xyz, quat, label='pose goal', pos_tol=0.005, ori_tol=0.05):
        return self._execute(self.pose_goal(xyz, quat, pos_tol, ori_tol), label)

    def _execute(self, goal, label):
        log = self.node.get_logger()
        if not self.wait_for_server():
            log.error('MoveIt /move_action server not available')
            return False
        log.info(f'Planning + executing: {label}')
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            log.error(f'Goal rejected: {label}')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future)
        code = result_future.result().result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            log.info(f'{label}: SUCCESS')
            return True
        log.error(f'{label}: FAILED (code {code})')
        return False
