"""Pick-and-place orchestrator: /order -> PyTrees behaviour tree -> perception + MoveIt + RG6 gripper."""
import py_trees
import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from ur5e_pick_interfaces.msg import Order
from ur5e_pick_interfaces.srv import LocateItem
from ur5e_pick_motion.moveit_client import MoveItClient
from ur5e_pick_motion.scene_setup import apply_scene
from ur5e_pick_orchestrator.behaviours import (LIN_FIRST, GraspLink, GripperBT, LocateItemBT,
                                               MoveArm, OrderContext, PopNextItem, ReportResult)

HOME = [0.0, -1.5707, 0.0, -1.5707, 0.0, 0.0]
FACE_SHELF = (0.0, 0.7071068, 0.0, 0.7071068)    # tool0 z -> +x (into shelf), tool0 x -> down
FACE_TABLE = (-0.5, 0.5, 0.5, 0.5)               # tool0 z -> +y (towards table), tool0 x -> down
VALID_ITEMS = {'red_box', 'green_can', 'blue_box', 'yellow_can', 'orange_box'}
HALF_HEIGHT = {'red_box': 0.025, 'blue_box': 0.025, 'orange_box': 0.025,
               'green_can': 0.04, 'yellow_can': 0.04}
PLACE_TABLE_TOP = 0.30
PLACE_ITEM_Y = 0.65                              # item centre on the packing table
PLACE_XS = [-0.25, -0.15, -0.05, 0.05]           # slots along the table


class Orchestrator(Node):
    def __init__(self):
        super().__init__('pick_orchestrator')
        p = self.declare_parameter
        self.tcp = p('tcp_offset', 0.26).value              # tool0 -> grasp point (m)
        self.pre = p('pregrasp_distance', 0.06).value
        self.retreat = p('retreat_distance', 0.16).value
        self.grasp_dz = p('grasp_z_offset', 0.005).value
        self.place_clear = p('place_clearance', 0.015).value
        self.use_gripper = p('use_gripper', True).value
        gripper_action = p('gripper_action', '/gripper_controller/gripper_cmd').value
        self.grip_open = p('gripper_open', -0.5).value
        self.grip_closed = p('gripper_closed', 0.25).value
        rs = list(p('ready_shelf', [0.0]).value)
        rt = list(p('ready_table', [0.0]).value)
        self.ready_shelf = rs if len(rs) == 6 else None
        self.ready_table = rt if len(rt) == 6 else None

        self.ctx = OrderContext()
        self.arm = MoveItClient(self)
        self.locate_cli = self.create_client(LocateItem, 'locate_item')
        self.gripper_cli = ActionClient(self, GripperCommand, gripper_action) if self.use_gripper else None
        self.status_pub = self.create_publisher(String, '/order_status', 10)
        self.create_subscription(Order, '/order', self.on_order, 10)

        self.tree = py_trees.trees.BehaviourTree(self.build_tree())
        self.tree.setup(timeout=15.0)
        self._last_snapshot = ''
        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'Orchestrator ready (gripper: {"ON" if self.use_gripper else "OFF"}, tcp_offset {self.tcp} m, '
            f'ready waypoints: {"yes" if self.ready_shelf and self.ready_table else "no"}). Waiting for /order ...')

    # ---------------- order input ----------------
    def on_order(self, msg):
        accepted = [i for i in msg.items if i in VALID_ITEMS]
        rejected = [i for i in msg.items if i not in VALID_ITEMS]
        self.ctx.queue.extend(accepted)
        self.get_logger().info(f'Order received: {accepted}' + (f'  (unknown, ignored: {rejected})' if rejected else ''))

    # ---------------- goal builders ----------------
    def _item(self):
        if self.ctx.item_pose is None:
            raise RuntimeError('no perceived pose for current item')
        x, y, z = self.ctx.item_pose
        return x, y, z + self.grasp_dz

    def g_home(self, **kw):
        return self.arm.joint_goal(HOME, **kw)

    def g_ready_shelf(self, **kw):
        return self.arm.joint_goal(self.ready_shelf, **kw) if self.ready_shelf else None

    def g_ready_table(self, **kw):
        return self.arm.joint_goal(self.ready_table, **kw) if self.ready_table else None

    def g_pregrasp(self, **kw):
        x, y, z = self._item()
        return self.arm.pose_goal((x - self.tcp - self.pre, y, z), FACE_SHELF, **kw)

    def g_approach(self, **kw):
        x, y, z = self._item()
        return self.arm.pose_goal((x - self.tcp, y, z), FACE_SHELF, **kw)

    def g_retreat(self, **kw):
        x, y, z = self._item()
        return self.arm.pose_goal((x - self.tcp - self.retreat, y, z + 0.02), FACE_SHELF, **kw)

    def _place_xyz(self):
        px = PLACE_XS[self.ctx.placed % len(PLACE_XS)]
        half = HALF_HEIGHT.get(self.ctx.current, 0.04)
        return px, PLACE_ITEM_Y - self.tcp, PLACE_TABLE_TOP + half + self.place_clear + self.grasp_dz

    def g_preplace(self, **kw):
        x, y, z = self._place_xyz()
        return self.arm.pose_goal((x, y - self.pre, z + 0.05), FACE_TABLE, **kw)

    def g_place(self, **kw):
        return self.arm.pose_goal(self._place_xyz(), FACE_TABLE, **kw)

    # ---------------- tree ----------------
    def build_tree(self):
        n, a, c, pub, g = self, self.arm, self.ctx, self.status_pub, self.gripper_cli
        pick_and_place = py_trees.composites.Sequence('PickAndPlace', memory=True, children=[
            MoveArm('MoveToObserve', n, a, self.g_ready_table if self.ready_table else self.g_home),
            LocateItemBT(c, n, self.locate_cli),
            MoveArm('ReadyShelf', n, a, self.g_ready_shelf),
            MoveArm('PreGrasp', n, a, self.g_pregrasp),
            GripperBT('OpenGripper', n, g, self.grip_open),
            MoveArm('Approach', n, a, self.g_approach, LIN_FIRST),
            GripperBT('CloseGripper', n, g, self.grip_closed),
            GraspLink('AttachItem', c, n, 'attach', self.use_gripper),
            MoveArm('Retreat', n, a, self.g_retreat, LIN_FIRST),
            MoveArm('ReadyTable', n, a, self.g_ready_table),
            MoveArm('PrePlace', n, a, self.g_preplace),
            MoveArm('Place', n, a, self.g_place, LIN_FIRST),
            GraspLink('DetachItem', c, n, 'detach', self.use_gripper),
            GripperBT('Release', n, g, self.grip_open),
            MoveArm('PostPlace', n, a, self.g_preplace, LIN_FIRST),
            ReportResult('ItemDone', c, n, pub, success=True),
        ])
        item_failed = py_trees.composites.Sequence('ItemFailed', memory=True, children=[
            GraspLink('DropIfHeld', c, n, 'detach', self.use_gripper),
            ReportResult('ReportFailure', c, n, pub, success=False),
        ])
        handle_item = py_trees.composites.Selector('HandleItem', memory=True, children=[
            pick_and_place, item_failed])
        process_order = py_trees.composites.Sequence('ProcessOrder', memory=True, children=[
            PopNextItem(c, n, pub), handle_item])
        return py_trees.composites.Selector('Orchestrator', memory=False, children=[
            process_order, py_trees.behaviours.Running('Idle')])

    def tick(self):
        self.tree.tick()
        if self.ctx.current is None and not self.ctx.queue:
            return
        snapshot = py_trees.display.unicode_tree(self.tree.root, show_status=True)
        if snapshot != self._last_snapshot:
            print(snapshot, flush=True)
            self._last_snapshot = snapshot


def main():
    rclpy.init()
    node = Orchestrator()
    apply_scene(node)
    if not node.arm.wait_for_server(15.0):
        node.get_logger().error('MoveIt not available')
    if not node.locate_cli.wait_for_service(timeout_sec=15.0):
        node.get_logger().warn('/locate_item not available yet - is item_locator running?')
    if node.gripper_cli is not None and not node.gripper_cli.wait_for_server(timeout_sec=10.0):
        node.get_logger().warn('Gripper action not available - is gripper_controller active?')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
