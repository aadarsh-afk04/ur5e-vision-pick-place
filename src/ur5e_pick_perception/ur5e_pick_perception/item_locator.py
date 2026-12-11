"""LocateItem service: camera RGB-D + trained classifier -> 6D grasp pose of a named item in 'world'."""
import os

import cv2
import joblib
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from ur5e_pick_interfaces.srv import LocateItem
from ur5e_pick_perception import vision
from ur5e_pick_perception.camera_io import CameraListener

FACE_SHELF = (0.0, 0.7071068, 0.0, 0.7071068)   # tool0 z-axis -> world +x (into the shelf)


class ItemLocator(Node):
    def __init__(self):
        super().__init__('item_locator')
        self.min_conf = self.declare_parameter('min_confidence', 0.5).value
        self.center_offset = self.declare_parameter('center_offset', 0.025).value
        model_path = self.declare_parameter('model_path', '').value
        self.cam = CameraListener(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bridge = CvBridge()
        self.model = self._load_model(model_path)
        self.create_service(LocateItem, 'locate_item', self.handle_locate)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 1)
        self.create_timer(0.5, self.publish_debug)
        self.get_logger().info('item_locator ready: service /locate_item')

    def _load_model(self, path):
        if not path:
            path = os.path.join(get_package_share_directory('ur5e_pick_perception'),
                                'models', 'item_classifier.joblib')
        try:
            model = joblib.load(path)['model']
            self.get_logger().info(f'Loaded classifier {path} (classes: {list(model.classes_)})')
            return model
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'No trained model ({e}); using hue fallback')
            return None

    def detect(self):
        blobs = vision.segment(self.cam.bgr)
        if not blobs:
            return []
        if self.model is not None:
            proba = self.model.predict_proba(np.stack([b['features'] for b in blobs]))
            return [{'blob': b, 'label': str(self.model.classes_[p.argmax()]), 'conf': float(p.max())}
                    for b, p in zip(blobs, proba)]
        return [{'blob': b, 'label': vision.hue_fallback(b['features']), 'conf': 1.0} for b in blobs]

    def handle_locate(self, req, res):
        if not self.cam.ready():
            res.success, res.message = False, 'No camera data yet'
            return res
        dets = [d for d in self.detect() if d['label'] == req.item_name and d['conf'] >= self.min_conf]
        if not dets:
            res.success, res.message = False, f'{req.item_name} not found in camera image'
            self.get_logger().warn(res.message)
            return res
        best = max(dets, key=lambda d: d['conf'])
        z = vision.blob_depth(self.cam.depth, best['blob']['mask'])
        if z is None:
            res.success, res.message = False, 'No valid depth for detection'
            return res
        u, v = best['blob']['centroid']
        p_opt = vision.deproject(u, v, z, self.cam.K)
        try:
            tf = self.tf_buffer.lookup_transform('world', self.cam.frame, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'TF world<-{self.cam.frame} unavailable: {e}'
            return res
        R, t = vision.tf_to_Rt(tf)
        p_surface = R @ p_opt + t                     # visible surface point in world
        ray = p_surface - t
        p_center = p_surface + self.center_offset * ray / np.linalg.norm(ray)

        res.pose.header.frame_id = 'world'
        res.pose.header.stamp = self.get_clock().now().to_msg()
        res.pose.pose.position.x, res.pose.pose.position.y, res.pose.pose.position.z = map(float, p_center)
        q = res.pose.pose.orientation
        q.x, q.y, q.z, q.w = FACE_SHELF
        res.success, res.confidence = True, best['conf']
        res.message = (f'{req.item_name} at ({p_center[0]:.3f}, {p_center[1]:.3f}, {p_center[2]:.3f}) '
                       f'conf {best["conf"]:.2f}, pixel ({u:.0f},{v:.0f}), depth {z:.3f} m')
        self.get_logger().info(res.message)
        return res

    def publish_debug(self):
        if not self.cam.ready():
            return
        img = self.cam.bgr.copy()
        for d in self.detect():
            x, y, w, h = d['blob']['bbox']
            cv2.rectangle(img, (x, y), (x + w, y + h), (255, 255, 255), 2)
            cv2.putText(img, f"{d['label']} {d['conf']:.2f}", (x, max(y - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))


def main():
    rclpy.init()
    node = ItemLocator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
