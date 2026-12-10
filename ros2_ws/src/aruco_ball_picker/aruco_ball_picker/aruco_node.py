#!/usr/bin/env python3
"""ArUco node: owns the camera, publishes the image and the marker pose.

Publishes
  /camera/image_raw  (sensor_msgs/Image, bgr8)   raw frames (shared with the ball node,
                                                   because only one process can open the camera)
  /aruco/pose        (geometry_msgs/PoseStamped) pose of the marker in the camera frame
                                                   (i.e. the marker->camera transform),
                                                   same header stamp as the image it came from
"""

import traceback

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np

from aruco_ball_picker.geometry import (ArucoDetector, estimate_marker_pose,
                                        load_calibration, quat_to_rot, rot_to_quat)


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 960)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('marker_side_length', 0.061)   # meters
        self.declare_parameter('marker_id', -1)               # -1 = use any marker (lowest id)
        self.declare_parameter('dictionary', 'DICT_6X6_250')
        self.declare_parameter('calibration_dir', '')         # '' = <package share>/config
        self.declare_parameter('camera_frame', 'camera')
        self.declare_parameter('publish_image', True)
        self.declare_parameter('show_image', False)
        self.declare_parameter('hold_last_pose', True)
        self.declare_parameter('smoothing_alpha', 0.2)   # 1.0 = no smoothing, lower = smoother

        p = self.get_parameter
        self.side = p('marker_side_length').value
        self.target_id = p('marker_id').value
        self.camera_frame = p('camera_frame').value
        self.publish_image = p('publish_image').value
        self.show_image = p('show_image').value
        self.hold_last_pose = p('hold_last_pose').value
        self.alpha = p('smoothing_alpha').value
        self.last_q = None
        self.last_t = None

        cal_dir = p('calibration_dir').value or \
            get_package_share_directory('aruco_ball_picker') + '/config'
        self.cam_matrix, self.dist = load_calibration(cal_dir)
        self.get_logger().info(f'Loaded camera calibration from {cal_dir}')

        self.detector = ArucoDetector(p('dictionary').value)

        self.cap = cv2.VideoCapture(p('camera_index').value)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, p('width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, p('height').value)
        if not self.cap.isOpened():
            raise RuntimeError('Could not open camera')

        self.pub_img = self.create_publisher(Image, '/camera/image_raw', 1)
        self.pub_pose = self.create_publisher(PoseStamped, '/aruco/pose', 1)
        self.timer = self.create_timer(1.0 / p('rate_hz').value, self.tick)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Failed to grab frame', throttle_duration_sec=2.0)
            return
        stamp = self.get_clock().now().to_msg()

        # Publish the raw frame for the ball node (before anything is drawn on it)
        if self.publish_image:
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = self.camera_frame
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = 'bgr8'
            msg.step = msg.width * 3
            msg.data = frame.tobytes()
            self.pub_img.publish(msg)

        # Detect markers
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detector.detect(gray)

        chosen = None
        if ids is not None and len(ids) > 0:
            ids_flat = ids.flatten()
            if self.target_id < 0:
                chosen = int(ids_flat.argmin())
            else:
                matches = (ids_flat == self.target_id).nonzero()[0]
                chosen = int(matches[0]) if len(matches) else None

        # Update the smoothed pose from a new reading, if there is one
        if chosen is None:
            self.get_logger().warn('Marker not visible', throttle_duration_sec=2.0)
        else:
            pose = estimate_marker_pose(corners[chosen], self.side, self.cam_matrix, self.dist)
            if pose is not None:
                self.update_pose(*pose)

        # Publish the newest smoothed pose, or hold the last one if the marker dropped out
        if self.last_q is not None and (chosen is not None or self.hold_last_pose):
            out = PoseStamped()
            out.header.stamp = stamp
            out.header.frame_id = self.camera_frame
            out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, self.last_t)
            (out.pose.orientation.x, out.pose.orientation.y,
             out.pose.orientation.z, out.pose.orientation.w) = map(float, self.last_q)
            self.pub_pose.publish(out)

            if self.show_image:
                rvec, _ = cv2.Rodrigues(quat_to_rot(self.last_q))
                cv2.drawFrameAxes(frame, self.cam_matrix, self.dist, rvec, self.last_t, self.side)

        # Debug window
        if self.show_image:
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            cv2.imshow("aruco - press 'q' to exit", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise SystemExit


    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()
        
    def update_pose(self, R, t):
        """Exponentially smooth the marker pose (translation and quaternion)."""
        q = rot_to_quat(R)
        if self.last_q is None:
            self.last_q, self.last_t = q, np.asarray(t, dtype=float)
        else:
            if np.dot(q, self.last_q) < 0:      # keep both quaternions on the same side
                q = -q
            a = self.alpha
            self.last_q = (1 - a) * self.last_q + a * q
            self.last_q /= np.linalg.norm(self.last_q)
            self.last_t = (1 - a) * self.last_t + a * np.asarray(t, dtype=float)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception:
        traceback.print_exc()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
