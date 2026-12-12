"""Auto-labelled dataset collection: randomise item poses in Gazebo, capture, label blobs by projection."""
import csv
import math
import os
import random
import subprocess
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from ur5e_pick_perception import vision
from ur5e_pick_perception.camera_io import CameraListener

WORLD = 'retail_world'
BOARD_TOPS = [0.11, 0.36, 0.61]
HALF_HEIGHT = {'red_box': 0.025, 'blue_box': 0.025, 'orange_box': 0.025,
               'green_can': 0.04, 'yellow_can': 0.04}
DEFAULT_POSES = {'red_box': (0.67, -0.20, 0.635), 'green_can': (0.67, 0.15, 0.650),
                 'blue_box': (0.67, -0.15, 0.385), 'yellow_can': (0.67, 0.20, 0.400),
                 'orange_box': (0.67, 0.00, 0.135)}
Y_SLOTS = [-0.30, -0.15, 0.0, 0.15, 0.30]


def set_pose(name, x, y, z, yaw=0.0):
    req = (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
           f'orientation: {{z: {math.sin(yaw / 2):.4f}, w: {math.cos(yaw / 2):.4f}}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
                        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '2000', '--req', req], capture_output=True, text=True)
    return 'true' in r.stdout


def spin_for(node, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def label_blobs(blobs, truth, R, t, K, max_px=40.0):
    """Match each item's projected centre to the blob that contains / is nearest to it."""
    out, used = [], set()
    for name, p_world in truth.items():
        p_opt = R @ np.array(p_world) + t
        if p_opt[2] <= 0.05:
            continue
        u, v = vision.project(p_opt, K)
        best, best_d = None, max_px
        for i, b in enumerate(blobs):
            if i in used:
                continue
            x, y, w, h = b['bbox']
            if not (x - 10 <= u <= x + w + 10 and y - 10 <= v <= y + h + 10):
                continue
            d = math.hypot(u - b['centroid'][0], v - b['centroid'][1])
            if d < best_d:
                best, best_d = i, d
        if best is not None:
            used.add(best)
            out.append((blobs[best], name))
    return out


def main():
    rclpy.init()
    node = Node('dataset_collector')
    samples = node.declare_parameter('samples', 60).value
    out_dir = node.declare_parameter(
        'out_dir', os.path.expanduser('~/ur5e_ws/src/ur5e_pick_perception/dataset')).value
    log = node.get_logger()
    os.makedirs(os.path.join(out_dir, 'images'), exist_ok=True)

    cam = CameraListener(node)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    log.info('Waiting for camera + TF ...')
    while not cam.ready() or not tf_buffer.can_transform('camera_optical_frame', 'world', rclpy.time.Time()):
        spin_for(node, 0.5)
    R, t = vision.tf_to_Rt(tf_buffer.lookup_transform('camera_optical_frame', 'world', rclpy.time.Time()))

    rows = []
    slots_all = [(lvl, y) for lvl in range(3) for y in Y_SLOTS]
    for k in range(samples):
        truth = {}
        for name, (lvl, ys) in zip(vision.ITEM_NAMES, random.sample(slots_all, len(vision.ITEM_NAMES))):
            x = random.uniform(0.63, 0.72)
            y = ys + random.uniform(-0.03, 0.03)
            z = BOARD_TOPS[lvl] + HALF_HEIGHT[name] + 0.003
            set_pose(name, x, y, z, random.uniform(-math.pi, math.pi))
            truth[name] = (x, y, z)
        spin_for(node, 1.5)                      # let physics settle + get a fresh frame
        bgr = cam.bgr.copy()
        blobs = vision.segment(bgr)
        labelled = label_blobs(blobs, truth, R, t, cam.K)
        rows += [[name] + [float(f) for f in b['features']] for b, name in labelled]
        cv2.imwrite(os.path.join(out_dir, 'images', f'sample_{k:03d}.png'), bgr)
        log.info(f'sample {k + 1}/{samples}: {len(blobs)} blobs, {len(labelled)} labelled')

    csv_path = os.path.join(out_dir, 'features.csv')
    with open(csv_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['label'] + vision.FEATURE_NAMES)
        w.writerows(rows)
    log.info(f'Saved {len(rows)} labelled blobs to {csv_path}')

    for name, (x, y, z) in DEFAULT_POSES.items():   # put the shelf back as it was
        set_pose(name, x, y, z)
    log.info('Items restored to their default positions')
    node.destroy_node()
    rclpy.shutdown()
