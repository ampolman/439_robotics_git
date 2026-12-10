#!/usr/bin/env python3

# ROS node to pick up a ball located by the camera and return to the start-up position
# with the HiWonder xArm 1S.
#
# Listens to  /ball/position_robot  (geometry_msgs/PointStamped, ball center in the ROBOT frame, meters)
# Publishes   /endpoint_desired     (xarmrob_interfaces/ME439PointXYZ)  -> xarm_kinematics -> command_xarm
#             /gripper_desired      (example_interfaces/Float32)        gripper angle, 0 = open
#
# Sequence:
#   WAIT      hold at the start-up position (gripper open) until the ball position is steady
#   APPROACH  move to a point above the ball
#   DESCEND   move down to the grasp height
#   GRASP     close the gripper and wait
#   LIFT      raise back to the hover height, carrying the ball
#   RETURN    move to the start-up position
#   DONE      stay there (optionally release the ball)

import time
import traceback
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from example_interfaces.msg import Float32
from xarmrob_interfaces.msg import ME439PointXYZ

import xarmrob.smooth_interpolation as smoo

WAIT, APPROACH, DESCEND, GRASP, LIFT, RETURN, DONE = range(7)
STATE_NAMES = ['WAIT', 'APPROACH', 'DESCEND', 'GRASP', 'LIFT', 'RETURN', 'DONE']
MOVING_STATES = (APPROACH, DESCEND, LIFT, RETURN)


class ColorBallPicker(Node):
    def __init__(self):
        super().__init__('color_ball_picker')

        # ---- Parameters
        self.command_frequency = float(self.declare_parameter('command_frequency', 5).value)
        self.endpoint_speed = float(self.declare_parameter('endpoint_speed', 0.05).value)  # m/s
        self.descend_speed = float(self.declare_parameter('descend_speed', 0.02).value)
        # Start-up position (same as the neutral endpoint used by the endpoint_* nodes)
        self.home_xyz = np.array(self.declare_parameter('home_xyz', [0.165, 0.0, 0.155]).value, dtype=float)
        self.hover_height = float(self.declare_parameter('hover_height', 0.08).value)    # z above the ball for approach/lift
        self.grasp_height = float(self.declare_parameter('grasp_height', 0.05).value)    # z of the endpoint when grasping
        self.gripper_open = float(self.declare_parameter('gripper_open', 0.0).value)     # rad
        self.gripper_closed = float(self.declare_parameter('gripper_closed', 0.5).value)  # rad (0 to 1.571)
        self.grasp_time = float(self.declare_parameter('grasp_time', 1.0).value)         # s to wait for the gripper
        self.release_at_home = bool(self.declare_parameter('release_at_home', False).value)
        # Reachable radius of the endpoint from the robot base (m); balls outside are ignored
        self.r_min = float(self.declare_parameter('reach_min', 0.08).value)
        self.r_max = float(self.declare_parameter('reach_max', 0.36).value)
        # Ball must be steady: this many samples, all within this tolerance (m), none older than the timeout (s)
        self.stable_samples = int(self.declare_parameter('stable_samples', 5).value)
        self.stable_tol = float(self.declare_parameter('stable_tolerance', 0.025).value)
        self.sample_timeout = float(self.declare_parameter('sample_timeout', 2.0).value)
        self.start_delay = float(self.declare_parameter('start_delay', 3.0).value)       # s before looking for the ball
        ball_topic = self.declare_parameter('ball_topic', '/ball/position_robot').value

        # ---- State
        self.state = WAIT
        self.samples = deque(maxlen=self.stable_samples)   # (time_sec, xyz)
        self.ball_xy = None
        self.goal = self.home_xyz.copy()      # endpoint currently being commanded
        self.gripper = self.gripper_open
        self.traj = np.zeros((0, 3))
        self.idx = 0
        self.grasp_start = 0.0
        self.t_start = self.now_sec()

        # ---- Publishers / subscribers
        self.pub_endpoint = self.create_publisher(ME439PointXYZ, '/endpoint_desired', 1)
        self.pub_gripper = self.create_publisher(Float32, '/gripper_desired', 1)
        self.endpoint_msg = ME439PointXYZ()
        self.gripper_msg = Float32()
        self.create_subscription(PointStamped, ball_topic, self.on_ball, 1)

        # Publish commands continuously at the command frequency (xarm_kinematics only
        # sends joint angles when it receives an endpoint, so this also carries the gripper).
        self.timer = self.create_timer(1.0 / self.command_frequency, self.tick)
        self.get_logger().info('Color ball picker ready. Waiting for a steady ball position on ' + ball_topic)

    # ------------------------------------------------------------------ helpers
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.state = state
        self.get_logger().info('State: ' + STATE_NAMES[state])

    def begin_move(self, state, target, speed = None):
        """Start a minimum-jerk move from the current goal to target."""
        target = np.asarray(target, dtype=float)
        speed = self.endpoint_speed if speed is None else speed
        t, traj = smoo.minimum_jerk_interpolation(self.goal, target, speed, self.command_frequency)
        # The interpolation stops one step short of the end point, so append it.
        self.traj = np.vstack((np.reshape(traj, (-1, 3)), target))
        self.idx = 0
        self.set_state(state)

    # ------------------------------------------------------------------ ball input
    def on_ball(self, msg):
        if self.state != WAIT:
            return      # ignore the ball (and our own arm) once a pick has started
        self.samples.append((self.now_sec(), np.array([msg.point.x, msg.point.y, msg.point.z])))

    def try_latch_ball(self):
        now = self.now_sec()
        if now - self.t_start < self.start_delay:
            return
        if len(self.samples) < self.stable_samples:
            return
        if now - self.samples[0][0] > self.sample_timeout:
            return      # samples too old / ball not currently visible
        xy = np.array([s[1][0:2] for s in self.samples])
        if np.max(np.ptp(xy, axis=0)) > self.stable_tol:
            return      # still moving or flickering
        ball_xy = xy.mean(axis=0)
        r = float(np.hypot(*ball_xy))
        if not (self.r_min <= r <= self.r_max):
            self.get_logger().warn('Ball at x=%.3f y=%.3f (radius %.3f m) is outside the reachable range '
                                   '[%.2f, %.2f] m. Not picking.' % (ball_xy[0], ball_xy[1], r, self.r_min, self.r_max),
                                   throttle_duration_sec=3.0)
            return
        self.ball_xy = ball_xy
        self.get_logger().info('Ball found at x=%.3f y=%.3f (robot frame). Starting pick.' % tuple(ball_xy))
        self.begin_move(APPROACH, [ball_xy[0], ball_xy[1], self.hover_height])

    # ------------------------------------------------------------------ main loop
    def tick(self):
        if self.state == WAIT:
            self.try_latch_ball()

        elif self.state in MOVING_STATES:
            if self.idx < len(self.traj):
                self.goal = self.traj[self.idx]
                self.idx += 1
            else:
                self.finish_move()

        elif self.state == GRASP:
            if self.now_sec() - self.grasp_start >= self.grasp_time:
                self.begin_move(LIFT, [self.ball_xy[0], self.ball_xy[1], self.hover_height])

        self.publish_commands()

    def finish_move(self):
        if self.state == APPROACH:
            self.begin_move(DESCEND, [self.ball_xy[0], self.ball_xy[1], self.grasp_height],speed = self.descend_speed)
        elif self.state == DESCEND:
            self.gripper = self.gripper_closed
            self.grasp_start = self.now_sec()
            self.set_state(GRASP)
        elif self.state == LIFT:
            self.begin_move(RETURN, self.home_xyz)
        elif self.state == RETURN:
            if self.release_at_home:
                self.gripper = self.gripper_open
            self.set_state(DONE)
            self.get_logger().info('Pick complete: back at the start-up position.')

    def publish_commands(self):
        self.gripper_msg.data = float(self.gripper)
        self.pub_gripper.publish(self.gripper_msg)
        self.endpoint_msg.xyz = [float(v) for v in self.goal]
        self.pub_endpoint.publish(self.endpoint_msg)


def main(args=None):
    try:
        rclpy.init(args=args)
        picker = ColorBallPicker()
        rclpy.spin(picker)
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()


if __name__ == '__main__':
    main()
