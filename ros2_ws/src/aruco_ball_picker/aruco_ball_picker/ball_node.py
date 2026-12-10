#!/usr/bin/env python3
"""Ball node: finds the blue ball and publishes its center in the marker and robot frames.

Subscribes
  /camera/image_raw  (sensor_msgs/Image)         from aruco_node
  /aruco/pose        (geometry_msgs/PoseStamped) marker pose in camera frame, from aruco_node

Publishes
  /ball/position        (geometry_msgs/PointStamped) ball center in the marker frame ('aruco_marker')
  /ball/position_robot  (geometry_msgs/PointStamped) ball center in the robot frame ('robot')
"""

import traceback

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image

from aruco_ball_picker.geometry import load_calibration, pixel_to_marker_frame, quat_to_rot


class BallNode(Node):
    def __init__(self):
        super().__init__('ball_node')

        self.declare_parameter('calibration_dir', '')
        self.declare_parameter('marker_frame', 'aruco_marker')
        self.declare_parameter('robot_frame', 'robot')
        # Robot frame origin, expressed in the marker frame (meters)
        self.declare_parameter('robot_origin', [0.0, 0.1, 0.0])
        # Rotation of the robot axes about the marker z-axis (degrees); 0 = axes parallel to marker's
        self.declare_parameter('robot_yaw_deg', 0.0)
        self.declare_parameter('hsv_lower', [40, 200, 30])
        self.declare_parameter('hsv_upper', [85, 255, 800])
        self.declare_parameter('min_area', 500.0)
        self.declare_parameter('ball_center_height', 0.0)
        self.declare_parameter('max_pose_age', 1.0)
        self.declare_parameter('show_image', False)

        p = self.get_parameter
        self.marker_frame = p('marker_frame').value
        self.robot_frame = p('robot_frame').value
        self.lower = np.array(p('hsv_lower').value, dtype=np.uint8)
        self.upper = np.array(p('hsv_upper').value, dtype=np.uint8)
        self.min_area = p('min_area').value
        self.height = p('ball_center_height').value
        self.max_age = p('max_pose_age').value
        self.show_image = p('show_image').value

        # Robot frame relative to marker frame: x_marker = R_mr @ x_robot + o_mr
        yaw = np.deg2rad(p('robot_yaw_deg').value)
        c, s = np.cos(yaw), np.sin(yaw)
        self.R_mr = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        self.o_mr = np.array(p('robot_origin').value, dtype=float)

        cal_dir = p('calibration_dir').value or \
            get_package_share_directory('aruco_ball_picker') + '/config'
        self.cam_matrix, self.dist = load_calibration(cal_dir)

        self.kernel = np.ones((5, 5), np.uint8)
        self.latest_pose = None   # (stamp_sec, R, t)

        self.create_subscription(PoseStamped, '/aruco/pose', self.on_pose, 1)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.pub = self.create_publisher(PointStamped, '/ball/position', 1)
        self.pub_robot = self.create_publisher(PointStamped, '/ball/position_robot', 1)

    @staticmethod
    def _sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_pose(self, msg):
        o, pos = msg.pose.orientation, msg.pose.position
        R = quat_to_rot([o.x, o.y, o.z, o.w])
        t = np.array([pos.x, pos.y, pos.z])
        self.latest_pose = (self._sec(msg.header.stamp), R, t)

    def _draw_frame(self, frame, R, t, name, length=0.05):
        """Draw a coordinate frame (red=x, green=y, blue=z) with a text label at its origin."""
        rvec, _ = cv2.Rodrigues(R)
        t = np.asarray(t, dtype=float).reshape(3, 1)
        cv2.drawFrameAxes(frame, self.cam_matrix, self.dist, rvec, t, length)
        pts, _ = cv2.projectPoints(np.zeros((1, 3)), rvec, t, self.cam_matrix, self.dist)
        u, v = pts.reshape(2)
        cv2.putText(frame, name, (int(u) + 8, int(v) + 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 255, 255), 2)

    def on_image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8'):
            self.get_logger().error(f'Unsupported encoding {msg.encoding}',
                                    throttle_duration_sec=5.0)
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        frame = frame.reshape(msg.height, msg.width, 3).copy()
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        # --- find the blue ball
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [c for c in contours if cv2.contourArea(c) > self.min_area]

        center = None
        if contours:
            c = max(contours, key=cv2.contourArea)
            m = cv2.moments(c)
            center = (m['m10'] / m['m00'], m['m01'] / m['m00'])

        p_marker = None
        p_robot = None
        pose = None

        # --- convert to marker frame, then robot frame
        if center is not None:
            if self.latest_pose is None:
                self.get_logger().warn('No marker pose received yet', throttle_duration_sec=2.0)
            else:
                pose_t, R, t = self.latest_pose
                if abs(self._sec(msg.header.stamp) - pose_t) > self.max_age:
                    self.get_logger().warn('Marker pose is stale (marker not visible?)',
                                           throttle_duration_sec=2.0)
                else:
                    pose = (R, t)
                    p_marker = pixel_to_marker_frame(center, R, t, self.cam_matrix, self.dist,
                                                     self.height)
                    if p_marker is not None:
                        p_robot = self.R_mr.T @ (p_marker - self.o_mr)

                        out = PointStamped()
                        out.header.stamp = msg.header.stamp
                        out.header.frame_id = self.marker_frame
                        out.point.x, out.point.y, out.point.z = map(float, p_marker)
                        self.pub.publish(out)

                        out_r = PointStamped()
                        out_r.header.stamp = msg.header.stamp
                        out_r.header.frame_id = self.robot_frame
                        out_r.point.x, out_r.point.y, out_r.point.z = map(float, p_robot)
                        self.pub_robot.publish(out_r)

        # --- debug display
        if self.show_image:
            if pose is None and self.latest_pose is not None:
                # still draw the frames when no ball is visible
                pose_t, R, t = self.latest_pose
                if abs(self._sec(msg.header.stamp) - pose_t) <= self.max_age:
                    pose = (R, t)
            if pose is not None:
                R, t = pose
                self._draw_frame(frame, R, t, 'marker')
                # Robot frame pose in camera: R_cr = R_cm @ R_mr, t_cr = R_cm @ o_mr + t_cm
                self._draw_frame(frame, R @ self.R_mr, R @ self.o_mr + t, 'robot')
            if center is not None:
                x, y, w, h = cv2.boundingRect(max(contours, key=cv2.contourArea))
                cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)
                cv2.circle(frame, (int(center[0]), int(center[1])), 4, (0, 255, 0), -1)
                if p_marker is not None:
                    cv2.putText(frame, 'robot:  %.3f %.3f %.3f' % tuple(p_robot),
                                (x, max(y - 10, 46)), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (0, 200, 255), 2)
            cv2.imshow("ball - press 'q' to exit", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BallNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception:
        traceback.print_exc()
    finally:
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()