"""Non-blocking PyTrees behaviours for the pick-and-place orchestrator."""
import collections
import subprocess

import py_trees
from py_trees.common import Status
from control_msgs.action import GripperCommand
from moveit_msgs.msg import MoveItErrorCodes
from std_msgs.msg import String

from ur5e_pick_interfaces.srv import LocateItem

PTP_FIRST = [('pilz_industrial_motion_planner', 'PTP'), ('ompl', ''), ('ompl', '')]
LIN_FIRST = [('pilz_industrial_motion_planner', 'LIN'), ('ompl', ''), ('ompl', '')]


class OrderContext:
    """Shared state between behaviours (queue, current item, perceived pose, stats)."""

    def __init__(self):
        self.queue = collections.deque()
        self.current = None
        self.item_pose = None
        self.attached = None
        self.placed = 0
        self.done, self.failed = [], []


def publish_status(pub, text):
    pub.publish(String(data=text))


def gz_grasp(item, action):
    """Request a Gazebo DetachableJoint 'attach' / 'detach' for an item (non-blocking)."""
    return subprocess.Popen(['gz', 'topic', '-t', f'/grasp/{item}/{action}',
                             '-m', 'gz.msgs.Empty', '-p', 'unused: true'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class PopNextItem(py_trees.behaviour.Behaviour):
    def __init__(self, ctx, node, status_pub):
        super().__init__('PopNextItem')
        self.ctx, self.node, self.pub = ctx, node, status_pub

    def update(self):
        if not self.ctx.queue:
            return Status.FAILURE
        self.ctx.current = self.ctx.queue.popleft()
        self.ctx.item_pose = None
        self.node.get_logger().info(f'=== Next item: {self.ctx.current} ({len(self.ctx.queue)} left in queue)')
        publish_status(self.pub, f'started {self.ctx.current}')
        return Status.SUCCESS


class LocateItemBT(py_trees.behaviour.Behaviour):
    """Calls /locate_item for the current item and stores the perceived pose."""

    def __init__(self, ctx, node, client):
        super().__init__('LocateItem')
        self.ctx, self.node, self.client = ctx, node, client
        self.future = None

    def initialise(self):
        self.future = self.client.call_async(LocateItem.Request(item_name=self.ctx.current))

    def update(self):
        if not self.future.done():
            return Status.RUNNING
        r = self.future.result()
        if r is None or not r.success:
            self.node.get_logger().error(f'LocateItem failed: {r.message if r else "no response"}')
            return Status.FAILURE
        p = r.pose.pose.position
        self.ctx.item_pose = (p.x, p.y, p.z)
        self.node.get_logger().info(f'Located {self.ctx.current} at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}), '
                                    f'conf {r.confidence:.2f}')
        return Status.SUCCESS


class MoveArm(py_trees.behaviour.Behaviour):
    """Sends a MoveIt goal; on failure retries with the next (pipeline, planner) strategy.
    If goal_fn returns None the step is not configured and is skipped (SUCCESS)."""

    def __init__(self, name, node, arm, goal_fn, strategies=None):
        super().__init__(name)
        self.node, self.arm, self.goal_fn = node, arm, goal_fn
        self.strategies = strategies or PTP_FIRST
        self.send_future = self.result_future = None
        self.invalid = self.skip = False
        self.attempt = 0

    def initialise(self):
        self.attempt = 0
        self._send()

    def _send(self):
        self.send_future = self.result_future = None
        pipeline, planner = self.strategies[self.attempt]
        try:
            goal = self.goal_fn(pipeline=pipeline, planner=planner)
        except Exception as e:  # noqa: BLE001
            self.node.get_logger().error(f'{self.name}: could not build goal ({e})')
            self.invalid = True
            return
        self.invalid = False
        self.skip = goal is None
        if self.skip:
            self.node.get_logger().info(f'{self.name}: not configured - skipped')
            return
        label = pipeline + (f'/{planner}' if planner else '')
        self.node.get_logger().info(
            f'{self.name}: planning + executing [attempt {self.attempt + 1}/{len(self.strategies)}: {label}]')
        self.send_future = self.arm.action_client.send_goal_async(goal)

    def _retry_or_fail(self, reason):
        self.attempt += 1
        if self.attempt >= len(self.strategies):
            self.node.get_logger().error(f'{self.name}: all planners failed (last: {reason})')
            return Status.FAILURE
        self.node.get_logger().warn(f'{self.name}: {reason} - retrying with next planner')
        self._send()
        return Status.RUNNING

    def update(self):
        if self.invalid:
            return Status.FAILURE
        if self.skip:
            return Status.SUCCESS
        if self.result_future is None:
            if not self.send_future.done():
                return Status.RUNNING
            handle = self.send_future.result()
            if handle is None or not handle.accepted:
                return self._retry_or_fail('goal rejected')
            self.result_future = handle.get_result_async()
            return Status.RUNNING
        if not self.result_future.done():
            return Status.RUNNING
        code = self.result_future.result().result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            return Status.SUCCESS
        return self._retry_or_fail(f'MoveIt error code {code}')


class GripperBT(py_trees.behaviour.Behaviour):
    """GripperCommand action (gripper_controller). If no gripper is configured, succeeds immediately."""

    def __init__(self, name, node, client, position, max_effort=50.0):
        super().__init__(name)
        self.node, self.client = node, client
        self.position, self.max_effort = position, max_effort
        self.send_future = self.result_future = None

    def initialise(self):
        self.send_future = self.result_future = None
        if self.client is None:
            self.node.get_logger().info(f'{self.name}: no gripper configured - skipped')
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(self.position)
        goal.command.max_effort = float(self.max_effort)
        self.node.get_logger().info(f'{self.name}: gripper -> {self.position:.2f} rad')
        self.send_future = self.client.send_goal_async(goal)

    def update(self):
        if self.client is None:
            return Status.SUCCESS
        if self.result_future is None:
            if not self.send_future.done():
                return Status.RUNNING
            handle = self.send_future.result()
            if handle is None or not handle.accepted:
                self.node.get_logger().error(f'{self.name}: gripper goal rejected')
                return Status.FAILURE
            self.result_future = handle.get_result_async()
            return Status.RUNNING
        if not self.result_future.done():
            return Status.RUNNING
        return Status.SUCCESS   # reached or stalled on the object - both fine


class GraspLink(py_trees.behaviour.Behaviour):
    """Attach / detach the current item to the wrist in Gazebo (DetachableJoint) for a stable grasp."""

    def __init__(self, name, ctx, node, action, enabled):
        super().__init__(name)
        self.ctx, self.node, self.action, self.enabled = ctx, node, action, enabled
        self.proc = None

    def initialise(self):
        self.proc = None
        item = self.ctx.current
        if not self.enabled or item is None:
            return
        if self.action == 'detach' and self.ctx.attached is None:
            return
        self.node.get_logger().info(f'{self.name}: {self.action} {item}')
        self.proc = gz_grasp(item, self.action)

    def update(self):
        if self.proc is None:
            return Status.SUCCESS
        if self.proc.poll() is None:
            return Status.RUNNING
        self.ctx.attached = self.ctx.current if self.action == 'attach' else None
        return Status.SUCCESS


class ReportResult(py_trees.behaviour.Behaviour):
    def __init__(self, name, ctx, node, status_pub, success):
        super().__init__(name)
        self.ctx, self.node, self.pub, self.success = ctx, node, status_pub, success

    def update(self):
        item = self.ctx.current
        if self.success:
            self.ctx.placed += 1
            self.ctx.done.append(item)
            self.node.get_logger().info(f'*** {item}: DONE')
            publish_status(self.pub, f'done {item}')
        else:
            self.ctx.failed.append(item)
            self.node.get_logger().error(f'*** {item}: FAILED - continuing with next item')
            publish_status(self.pub, f'failed {item}')
        if not self.ctx.queue:
            self.node.get_logger().info(f'Order complete. Done: {self.ctx.done}  Failed: {self.ctx.failed}')
            publish_status(self.pub, 'order complete')
        return Status.SUCCESS
