"""Phase 2 demo: locate items with the camera (LocateItem), then move to camera-derived pre-grasp poses."""
import math

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from ur5e_pick_interfaces.srv import LocateItem
from ur5e_pick_motion.moveit_client import MoveItClient
from ur5e_pick_motion.phase1_demo import FACE_SHELF, HOME, ITEMS
from ur5e_pick_motion.scene_setup import apply_scene

PREGRASP_BACKOFF = 0.32   # tool0 stops 0.26 m (RG6 TCP) + 0.06 m in front of the item centre


def main():
    import sys
    args = remove_ros_args(sys.argv)[1:]
    rclpy.init()
    node = Node('phase2_demo')
    log = node.get_logger()
    names = args or list(ITEMS)

    apply_scene(node)
    arm = MoveItClient(node)
    cli = node.create_client(LocateItem, 'locate_item')
    if not cli.wait_for_service(timeout_sec=15.0):
        log.error('/locate_item not available - is item_locator running?')
        return
    arm.move_to_joints(HOME, 'home (clear camera view)')

    found = {}
    for name in names:                                   # perceive everything first
        fut = cli.call_async(LocateItem.Request(item_name=name))
        rclpy.spin_until_future_complete(node, fut)
        r = fut.result()
        if r is None or not r.success:
            log.error(f'{name}: {r.message if r else "service call failed"}')
            continue
        p = r.pose.pose.position
        found[name] = (p.x, p.y, p.z)
        if name in ITEMS:
            gx, gy, gz = ITEMS[name]
            err = math.dist((p.x, p.y, p.z), (gx, gy, gz)) * 100
            log.info(f'{name:11s} camera=({p.x:.3f},{p.y:.3f},{p.z:.3f}) truth=({gx:.3f},{gy:.3f},{gz:.3f}) '
                     f'error={err:.1f} cm conf={r.confidence:.2f}')

    results = {}
    for name, (x, y, z) in found.items():                # then act on the perceived poses
        results[name] = arm.move_to_pose((x - PREGRASP_BACKOFF, y, z), FACE_SHELF,
                                         f'pre-grasp {name} (from camera)')
    arm.move_to_joints(HOME, 'home')

    log.info('---- Phase 2 summary ----')
    for name in names:
        status = 'reached' if results.get(name) else ('FAILED' if name in found else 'NOT FOUND')
        log.info(f'{name:11s}: {status}')
    node.destroy_node()
    rclpy.shutdown()
