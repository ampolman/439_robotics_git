"""Pure numpy/OpenCV helpers (no ROS imports) so they can be unit tested."""

import pickle
from pathlib import Path

import cv2
import numpy as np
from cv2 import aruco


# ---------------------------------------------------------------- calibration
def load_calibration(calibration_dir):
    """Load cam_matrix.p and dist_matrix.p (same files the original script used)."""
    d = Path(calibration_dir)
    with open(d / 'cam_matrix.p', 'rb') as f:
        cam = pickle.load(f, encoding='bytes')
    with open(d / 'dist_matrix.p', 'rb') as f:
        dist = pickle.load(f, encoding='bytes')
    return np.asarray(cam, dtype=np.float64), np.asarray(dist, dtype=np.float64)


# ---------------------------------------------------------------- ArUco
class ArucoDetector:
    """Wraps both the old (<4.7) and new (>=4.7) OpenCV ArUco APIs."""

    def __init__(self, dictionary_name='DICT_6X6_250'):
        dict_id = getattr(aruco, dictionary_name)
        if hasattr(aruco, 'ArucoDetector'):
            dictionary = aruco.getPredefinedDictionary(dict_id)
            self._detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
            self._detect = self._detector.detectMarkers
        else:
            dictionary = aruco.Dictionary_get(dict_id)
            params = aruco.DetectorParameters_create()
            self._detect = lambda g: aruco.detectMarkers(g, dictionary, parameters=params)

    def detect(self, gray):
        corners, ids, _rejected = self._detect(gray)
        return corners, ids


def marker_object_points(side):
    """Marker corners in the marker frame, in OpenCV's detection order (TL, TR, BR, BL).
    Marker frame: origin at marker center, x right, y up (as seen on the printed
    marker), z pointing out of the marker face toward the camera."""
    h = side / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)


def estimate_marker_pose(corners, side, cam_matrix, dist):
    """Return (R, t): marker->camera rotation (3x3) and translation (3,), or None."""
    img_pts = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    ok, rvec, tvec = cv2.solvePnP(marker_object_points(side), img_pts, cam_matrix, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.reshape(3)


# ---------------------------------------------------------------- quaternions
def rot_to_quat(R):
    """3x3 rotation matrix -> (x, y, z, w)."""
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_to_rot(q):
    """(x, y, z, w) -> 3x3 rotation matrix."""
    x, y, z, w = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# ---------------------------------------------------------------- pixel -> marker frame
def pixel_to_marker_frame(pixel, R, t, cam_matrix, dist, height=0.0):
    """Convert an image pixel to a 3D point in the marker frame.

    The pixel defines a ray from the camera center. We intersect that ray with the
    plane z = `height` in the marker frame (height = 0 is the marker/ground plane;
    use the ball radius to get the ball's center instead of its ground projection).

    R, t : marker->camera transform (X_cam = R @ X_marker + t)
    Returns a (3,) array in the marker frame, or None if the ray is parallel to
    the plane or the intersection is behind the camera.
    """
    pt = np.array([[[pixel[0], pixel[1]]]], dtype=np.float64)
    xn, yn = cv2.undistortPoints(pt, cam_matrix, dist).reshape(2)
    d = np.array([xn, yn, 1.0])            # ray direction in camera frame (s=depth)
    r3 = R[:, 2]                           # marker z-axis expressed in camera frame
    denom = r3 @ d
    if abs(denom) < 1e-9:
        return None
    s = (height + r3 @ t) / denom          # scale along ray where it meets the plane
    if s <= 0:
        return None
    p_cam = s * d
    return R.T @ (p_cam - t)
