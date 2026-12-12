"""Phase 1 demo: autonomously plan + execute to a sequence of goals in front of the shelf."""
import rclpy
from rclpy.node import Node
from ur5e_pick_motion.moveit_client import MoveItClient
from ur5e_pick_motion.scene_setup import apply_scene

HOME = [0.0, -1.5707, 0.0, -1.5707, 0.0, 0.0]          # arm straight up
FACE_SHELF = (0.0, 0.7071068, 0.0, 0.7071068)          # tool0 z-axis -> world +x
PREGRASP_X = 0.35                                      # tool0 x: 0.67 - 0.26 (RG6 TCP) - 0.06

# Item positions in the world frame (ground truth from retail_shelf.sdf).
# In Phase 2 these come from the camera instead.
ITEMS = {
    'red_box':    (0.67, -0.20, 0.635),
    'green_can':  (0.67,  0.15, 0.650),
    'blue_box':   (0.67, -0.15, 0.385),
    'yellow_can': (0.67,  0.20, 0.400),
    'orange_box': (0.67,  0.00, 0.135),
}


def main():
    rclpy.init()
    node = Node('phase1_demo')
    log = node.get_logger()
    apply_scene(node)
    arm = MoveItClient(node)

    arm.move_to_joints(HOME, 'home')
    results = {}
    for name, (_, y, z) in ITEMS.items():
        results[name] = arm.move_to_pose((PREGRASP_X, y, z), FACE_SHELF, f'pre-grasp {name}')
    arm.move_to_joints(HOME, 'home')

    log.info('---- Phase 1 summary ----')
    for name, ok in results.items():
        log.info(f'{name:12s}: {"reached" if ok else "FAILED"}')
    node.destroy_node()
    rclpy.shutdown()
