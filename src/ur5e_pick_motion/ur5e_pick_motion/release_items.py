"""Detach all shelf items from the gripper at start-up.

Gazebo's DetachableJoint system attaches its child model as soon as the robot is spawned.
This node repeatedly publishes the detach request for every item for `duration` seconds
(detaching an already-detached item is a no-op), so the shelf starts in its normal state.
"""
import subprocess
import time

import rclpy
from rclpy.node import Node

ITEMS = ['red_box', 'green_can', 'blue_box', 'yellow_can', 'orange_box']


def gz_grasp(item, action):
    """action: 'attach' | 'detach'. Returns the Popen handle (non-blocking)."""
    return subprocess.Popen(['gz', 'topic', '-t', f'/grasp/{item}/{action}',
                             '-m', 'gz.msgs.Empty', '-p', 'unused: true'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    rclpy.init()
    node = Node('release_items')
    duration = node.declare_parameter('duration', 30.0).value
    log = node.get_logger()
    log.info(f'Releasing shelf items for {duration:.0f} s ...')
    end = time.time() + duration
    while time.time() < end:
        procs = [gz_grasp(item, 'detach') for item in ITEMS]
        for p in procs:
            p.wait(timeout=10)
        time.sleep(2.0)
    log.info('All items released - ready.')
    node.destroy_node()
    rclpy.shutdown()
