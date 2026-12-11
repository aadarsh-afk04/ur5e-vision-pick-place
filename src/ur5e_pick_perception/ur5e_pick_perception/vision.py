"""Pure image-processing helpers (no ROS): segmentation, features, 3D deprojection, transforms."""
import cv2
import numpy as np

ITEM_NAMES = ['red_box', 'green_can', 'blue_box', 'yellow_can', 'orange_box']
FEATURE_NAMES = ['hue_cos', 'hue_sin', 'sat_mean', 'val_mean', 'sat_std', 'val_std', 'aspect', 'extent']

# Items are strongly coloured; shelf wood (S~70-110), floor and background (S~0-30) are not.
S_MIN, V_MIN = 140, 40
MIN_AREA = 80   # pixels

# Only used if no trained model is found (OpenCV hue scale 0-179)
HUE_PROTOTYPES = {'red_box': 0, 'orange_box': 14, 'yellow_can': 28, 'green_can': 60, 'blue_box': 118}


def features(hsv, mask, w, h, area):
    hue = hsv[..., 0][mask].astype(np.float32) * (2.0 * np.pi / 180.0)   # circular hue (red wraps)
    sat = hsv[..., 1][mask].astype(np.float32) / 255.0
    val = hsv[..., 2][mask].astype(np.float32) / 255.0
    return np.array([np.cos(hue).mean(), np.sin(hue).mean(), sat.mean(), val.mean(),
                     sat.std(), val.std(), h / max(w, 1), area / float(max(w * h, 1))],
                    dtype=np.float32)


def segment(bgr):
    """Return candidate item blobs: mask, bbox, centroid, area, feature vector."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, S_MIN, V_MIN), (179, 255, 255))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    blobs = []
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < MIN_AREA:
            continue
        x, y, w, h = (int(v) for v in stats[i, :4])
        blob_mask = labels == i
        blobs.append({'mask': blob_mask, 'bbox': (x, y, w, h),
                      'centroid': (float(centroids[i][0]), float(centroids[i][1])),
                      'area': area, 'features': features(hsv, blob_mask, w, h, area)})
    return blobs


def hue_fallback(feat):
    hue = (np.degrees(np.arctan2(feat[1], feat[0])) % 360.0) / 2.0
    dist = {k: min(abs(hue - v), 180 - abs(hue - v)) for k, v in HUE_PROTOTYPES.items()}
    return min(dist, key=dist.get)


def blob_depth(depth, mask):
    """Median valid depth (m) inside the (slightly eroded) blob."""
    inner = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    if inner.sum() < 10:
        inner = mask
    d = depth[inner]
    d = d[np.isfinite(d) & (d > 0.05)]
    return float(np.median(d)) if d.size else None


def deproject(u, v, z, K):
    """Pixel (u, v) + depth z -> 3D point in the camera optical frame (pinhole model)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


def project(p_opt, K):
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    return fx * p_opt[0] / p_opt[2] + cx, fy * p_opt[1] / p_opt[2] + cy


def quat_to_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_Rt(tf_msg):
    """geometry_msgs/TransformStamped -> (R, t) so that p_target = R @ p_source + t."""
    t, q = tf_msg.transform.translation, tf_msg.transform.rotation
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])
