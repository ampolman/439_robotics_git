"""Synthetic end-to-end check of the pixel -> marker-frame math (no camera or ROS needed)."""

import cv2
import numpy as np

from aruco_ball_picker.geometry import (marker_object_points, pixel_to_marker_frame,
                                        quat_to_rot, rot_to_quat)

K = np.array([[900.0, 0, 640], [0, 900.0, 480], [0, 0, 1]])
DIST = np.array([-0.2, 0.05, 0.001, -0.001, 0.0])


def _project(points_marker, R, t):
    rvec, _ = cv2.Rodrigues(R)
    px, _ = cv2.projectPoints(np.asarray(points_marker, dtype=np.float64).reshape(-1, 1, 3),
                              rvec, t, K, DIST)
    return px.reshape(-1, 2)


def _look_down_pose(tilt_deg=0.0, yaw_deg=30.0, height=0.5):
    # Camera looking straight down: marker z axis points back at the camera (cam -z... i.e. R z-col = -cam_z)
    base = np.diag([1.0, -1.0, -1.0])
    yaw = cv2.Rodrigues(np.array([0, 0, np.deg2rad(yaw_deg)]))[0]
    tilt = cv2.Rodrigues(np.array([np.deg2rad(tilt_deg), 0, 0]))[0]
    R = tilt @ base @ yaw
    t = np.array([0.05, -0.03, height])
    return R, t


def test_quaternion_roundtrip():
    for tilt in (0, 10, 170):
        R, _ = _look_down_pose(tilt_deg=tilt)
        assert np.allclose(quat_to_rot(rot_to_quat(R)), R, atol=1e-9)


def test_ground_point_recovered():
    R, t = _look_down_pose()
    truth = np.array([0.12, -0.08, 0.0])
    px = _project([truth], R, t)[0]
    got = pixel_to_marker_frame(px, R, t, K, DIST, height=0.0)
    assert np.allclose(got, truth, atol=1e-6)


def test_elevated_center_recovered():
    R, t = _look_down_pose(tilt_deg=5.0)
    truth = np.array([-0.10, 0.07, 0.02])        # ball center 2 cm above ground
    px = _project([truth], R, t)[0]
    got = pixel_to_marker_frame(px, R, t, K, DIST, height=0.02)
    assert np.allclose(got, truth, atol=1e-6)


def test_pnp_pose_matches():
    R, t = _look_down_pose(tilt_deg=3.0)
    obj = marker_object_points(0.061).astype(np.float64)
    img = _project(obj, R, t).astype(np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj.astype(np.float32), img, K, DIST,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    assert ok
    assert np.allclose(cv2.Rodrigues(rvec)[0], R, atol=1e-3)
    assert np.allclose(tvec.reshape(3), t, atol=1e-3)
