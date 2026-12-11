"""Keeps the latest synchronised RGB + depth frame and camera intrinsics."""
import numpy as np
import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo


class CameraListener:
    def __init__(self, node, ns='/rgbd_camera'):
        self.bridge = CvBridge()
        self.K = None
        self.frame = 'camera_optical_frame'
        self.bgr = None
        self.depth = None
        self.count = 0
        node.create_subscription(CameraInfo, f'{ns}/camera_info', self._on_info, 10)
        img = message_filters.Subscriber(node, Image, f'{ns}/image')
        dep = message_filters.Subscriber(node, Image, f'{ns}/depth_image')
        self._sync = message_filters.ApproximateTimeSynchronizer([img, dep], 10, 0.05)
        self._sync.registerCallback(self._on_frames)

    def _on_info(self, msg):
        self.K = list(msg.k)
        if msg.header.frame_id:
            self.frame = msg.header.frame_id

    def _on_frames(self, img, dep):
        self.bgr = self.bridge.imgmsg_to_cv2(img, 'bgr8')
        d = self.bridge.imgmsg_to_cv2(dep, desired_encoding='passthrough')
        if d.dtype == np.uint16:
            d = d.astype(np.float32) / 1000.0
        self.depth = d.astype(np.float32)
        self.count += 1

    def ready(self):
        return self.K is not None and self.bgr is not None and self.depth is not None
