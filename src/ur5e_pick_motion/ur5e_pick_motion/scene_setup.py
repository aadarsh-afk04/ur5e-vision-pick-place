"""Adds the retail shelf + floor to MoveIt's planning scene as collision objects."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

SHELF_X = 0.6          # must match retail_shelf.sdf
BOARD_Z = (0.10, 0.35, 0.60)


def _box(oid, size, xyz, frame='world'):
    co = CollisionObject()
    co.header.frame_id, co.id = frame, oid
    co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    p = Pose()
    p.position.x, p.position.y, p.position.z = xyz
    p.orientation.w = 1.0
    co.primitive_poses = [p]
    co.operation = CollisionObject.ADD
    return co


def shelf_collision_objects():
    objs = [_box('floor', (2.0, 2.0, 0.02), (0.0, 0.0, -0.02))]
    for i, z in enumerate(BOARD_Z, start=1):
        objs.append(_box(f'shelf_board_{i}', (0.3, 0.8, 0.02), (SHELF_X, 0.0, z)))
    objs += [
        _box('shelf_left', (0.3, 0.02, 0.72), (SHELF_X, 0.41, 0.36)),
        _box('shelf_right', (0.3, 0.02, 0.72), (SHELF_X, -0.41, 0.36)),
        _box('shelf_back', (0.02, 0.84, 0.72), (SHELF_X + 0.16, 0.0, 0.36)),
        _box('camera', (0.12, 0.16, 0.10), (0.0, -0.40, 0.80)),
        _box('place_table', (0.6, 0.3, 0.30), (-0.1, 0.70, 0.15)),
    ]
    return objs


def apply_scene(node: Node) -> bool:
    cli = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
    if not cli.wait_for_service(timeout_sec=15.0):
        node.get_logger().error('apply_planning_scene service not available (is move_group running?)')
        return False
    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = shelf_collision_objects()
    future = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future)
    ok = future.result() is not None and future.result().success
    node.get_logger().info('Shelf added to planning scene' if ok else 'Failed to add shelf')
    return ok


def main():
    rclpy.init()
    node = Node('shelf_scene_setup')
    apply_scene(node)
    node.destroy_node()
    rclpy.shutdown()
