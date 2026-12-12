"""MoveIt planning scene: shelf, floor, camera and packing table as collision objects,
plus allowed-collision entries for the RG6 gripper links (not covered by the stock UR SRDF)."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

SHELF_X = 0.7          # must match retail_shelf.sdf
BOARD_Z = (0.10, 0.35, 0.60)

GRIPPER_LINKS = ['rg6_base_link', 'rg6_g_main', 'rg6_l_out', 'rg6_r_out', 'rg6_l_tip',
                 'rg6_r_tip', 'rg6_l_inner', 'rg6_r_inner']
GRIPPER_NEIGHBOURS = ['wrist_3_link', 'wrist_2_link', 'flange', 'tool0']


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
        _box('camera', (0.12, 0.16, 0.10), (0.10, -0.40, 0.80)),
        _box('place_table', (0.6, 0.3, 0.30), (-0.1, 0.70, 0.15)),
    ]
    return objs


def _call(node, client, request, timeout=10.0):
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def allow_gripper_collisions(node: Node) -> bool:
    """Allow RG6 links to touch each other and the wrist (adjacent / always-in-contact parts)."""
    get_cli = node.create_client(GetPlanningScene, 'get_planning_scene')
    apply_cli = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    res = _call(node, get_cli, req)
    if res is None:
        node.get_logger().error('get_planning_scene not available')
        return False
    acm = res.scene.allowed_collision_matrix
    names = list(acm.entry_names)
    rows = [list(e.enabled) for e in acm.entry_values]

    def index(name):
        if name not in names:
            names.append(name)
            for r in rows:
                r.append(False)
            rows.append([False] * len(names))
        return names.index(name)

    for a in GRIPPER_LINKS:
        for b in GRIPPER_LINKS + GRIPPER_NEIGHBOURS:
            if a != b:
                i, j = index(a), index(b)
                rows[i][j] = rows[j][i] = True
    acm.entry_names = names
    acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
    scene = PlanningScene(is_diff=True)
    scene.allowed_collision_matrix = acm
    ok = _call(node, apply_cli, ApplyPlanningScene.Request(scene=scene))
    ok = ok is not None and ok.success
    node.get_logger().info('Gripper allowed-collision entries applied' if ok else 'Failed to update ACM')
    return ok


def apply_scene(node: Node) -> bool:
    cli = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = shelf_collision_objects()
    res = _call(node, cli, ApplyPlanningScene.Request(scene=scene), timeout=15.0)
    ok = res is not None and res.success
    if ok:
        node.get_logger().info('Shelf added to planning scene')
    else:
        node.get_logger().error('Failed to add shelf (is move_group running?)')
    allow_gripper_collisions(node)
    return ok


def main():
    rclpy.init()
    node = Node('shelf_scene_setup')
    apply_scene(node)
    node.destroy_node()
    rclpy.shutdown()
