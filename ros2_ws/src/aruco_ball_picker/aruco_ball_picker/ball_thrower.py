#!/usr/bin/env python3

# ROS node: pick up a ball located by the camera, THROW it, and go look for the next ball.
# HiWonder xArm 1S.
#
# Listens to  /ball/position_robot   (geometry_msgs/PointStamped, ball center in the ROBOT frame, meters)
#             /joint_angles_desired  (sensor_msgs/JointState)  only to learn the IK solutions xarm_kinematics
#                                    computes (used as the start/end poses of the joint-space moves)
# Publishes   /endpoint_desired      (xarmrob_interfaces/ME439PointXYZ) -> xarm_kinematics -> command_xarm
#             /joint_angles_desired  (sensor_msgs/JointState) directly, during the joint-space states
#             /gripper_desired       (example_interfaces/Float32)  gripper angle, 0 = open
#
# Sequence (same as ColorBallPicker up to LIFT):
#   WAIT            hold at home_xyz (gripper open) until the ball position is steady
#   APPROACH        move to a point above the ball
#   DESCEND         move down to the grasp height
#   GRASP           close the gripper and wait
#   LIFT            raise back to the hover height, carrying the ball
#   THROWER_HOMING  (joint space, slow) move to the thrower_homing joint angles, ball still gripped
#   THROW           (joint space, FAST) sweep ONLY the shoulder (servo 2) toward throw_end_shoulder
#   RELEASE         the shoulder passed release_shoulder: open the gripper, finish the sweep
#   HOMING          (joint space, slow) return to the home_xyz pose
#   WAIT            clear the old ball samples and look for the next ball

import traceback
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from example_interfaces.msg import Float32
from xarmrob_interfaces.msg import ME439PointXYZ

import xarmrob.smooth_interpolation as smoo

(WAIT, APPROACH, DESCEND, GRASP, LIFT,
 THROWER_HOMING, THROW, RELEASE, HOMING) = range(9)
STATE_NAMES = ['WAIT', 'APPROACH', 'DESCEND', 'GRASP', 'LIFT',
               'THROWER_HOMING', 'THROW', 'RELEASE', 'HOMING']
ENDPOINT_STATES = (WAIT, APPROACH, DESCEND, GRASP, LIFT)       # commanded through xarm_kinematics (IK)
MOVING_STATES = (APPROACH, DESCEND, LIFT)                      # follow a Cartesian trajectory
JOINT_STATES = (THROWER_HOMING, THROW, RELEASE, HOMING)        # joint trajectories sent directly

JOINT_NAMES = ['base_joint', 'shoulder_joint', 'elbow_joint', 'forearm_joint',
               'wrist_joint', 'fingers_joint', 'gripper']


def min_jerk(s):
    """Minimum-jerk blend, s in [0, 1] -> [0, 1]."""
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class BallThrower(Node):
    def __init__(self):
        super().__init__('ball_thrower')

        # ---- Parameters: picking (same meaning as in color_ball_picker)
        # Must equal the command_frequency of command_xarm and xarm_kinematics (see the launch file).
        self.command_frequency = float(self.declare_parameter('command_frequency', 20).value)
        self.endpoint_speed = float(self.declare_parameter('endpoint_speed', 0.05).value)   # m/s
        self.descend_speed = float(self.declare_parameter('descend_speed', 0.02).value)     # m/s
        self.home_xyz = np.array(self.declare_parameter('home_xyz', [0.1, -0.165, 0.155]).value, dtype=float)
        self.hover_height = float(self.declare_parameter('hover_height', 0.08).value)
        self.grasp_height = float(self.declare_parameter('grasp_height', 0.05).value)
        self.gripper_open = float(self.declare_parameter('gripper_open', 0.0).value)        # rad
        self.gripper_closed = float(self.declare_parameter('gripper_closed', 1.0).value)    # rad
        self.grasp_time = float(self.declare_parameter('grasp_time', 1.5).value)            # s
        self.r_min = float(self.declare_parameter('reach_min', 0.11).value)
        self.r_max = float(self.declare_parameter('reach_max', 0.36).value)
        self.stable_samples = int(self.declare_parameter('stable_samples', 5).value)
        self.stable_tol = float(self.declare_parameter('stable_tolerance', 0.025).value)
        self.sample_timeout = float(self.declare_parameter('sample_timeout', 2.0).value)
        self.start_delay = float(self.declare_parameter('start_delay', 3.0).value)          # s before looking for a ball
        ball_topic = self.declare_parameter('ball_topic', '/ball/position_robot').value

        # ---- Parameters: throwing (all angles are JOINT angles in radians, as in /joint_angles_desired)
        # thrower_homing_joints: [base, shoulder, elbow, forearm, wrist, fingers, gripper].
        # The gripper entry is ignored: the gripper stays closed until the release, then opens.
        self.homing_joints = np.array(self.declare_parameter(
            'thrower_homing_joints', [0.0, -2.36, 0.07, 0.0, 0.0, 0.0, 0.0]).value, dtype=float)
        self.throw_speed = float(self.declare_parameter('throw_speed', 4.0).value)           # rad/s, shoulder, FAST
        self.homing_speed = float(self.declare_parameter('homing_speed', 0.5).value)         # rad/s, slow joint moves
        self.release_shoulder = float(self.declare_parameter('release_shoulder', -1.3).value)  # rad
        # Open the gripper this many rad BEFORE release_shoulder, to make up for the gripper's opening time
        self.release_lead = float(self.declare_parameter('release_lead', 0.0).value)
        self.throw_end_shoulder = float(self.declare_parameter('throw_end_shoulder', -0.5).value)  # rad, end of sweep
        self.homing_hold = float(self.declare_parameter('homing_hold', 1.0).value)           # s to settle before throwing
        self.post_throw_hold = float(self.declare_parameter('post_throw_hold', 0.3).value)   # s to wait after the sweep
        # Joint limits enforced here (rad): tighter than xarm_kinematics because command_xarm also rejects
        # servo commands outside command_mins/maxs (elbow < 0.062 rad and shoulder < -3.12 rad are rejected).
        self.j_min = np.array(self.declare_parameter(
            'joint_min_rad', [-2.0, -3.10, 0.07, -1.9, -1.7, -1.9, 0.0]).value, dtype=float)
        self.j_max = np.array(self.declare_parameter(
            'joint_max_rad', [2.0, 0.0, 3.10, 1.9, 1.7, 1.9, 1.57]).value, dtype=float)

        if len(self.homing_joints) != 7:
            raise ValueError('thrower_homing_joints needs 7 values')
        clipped = self.limit(self.homing_joints)
        if not np.allclose(clipped, self.homing_joints):
            self.get_logger().warn('thrower_homing_joints %s is outside the joint limits; using %s'
                                   % (np.round(self.homing_joints, 3), np.round(clipped, 3)))
        self.homing_joints = clipped

        # ---- State
        self.state = WAIT
        self.samples = deque(maxlen=self.stable_samples)   # (time_sec, xyz)
        self.ball_xy = None
        self.goal = self.home_xyz.copy()          # endpoint currently being commanded (endpoint states)
        self.gripper = self.gripper_open
        self.traj = np.zeros((0, 3))              # Cartesian trajectory (moving states)
        self.jtraj = np.zeros((0, 7))             # joint trajectory (joint states), 7 columns incl. gripper
        self.release_rows = np.zeros((0, 7))      # the part of the throw after the release point
        self.idx = 0
        self.q_cmd = np.zeros(7)                  # joint command being sent in joint states
        self.q_latest = None                      # latest IK joint solution seen while in an endpoint state
        self.q_home_open = None                   # IK solution for home_xyz with the gripper open
        self.grasp_start = 0.0
        self.t_start = self.now_sec()

        # ---- Publishers / subscribers
        self.pub_endpoint = self.create_publisher(ME439PointXYZ, '/endpoint_desired', 1)
        self.pub_gripper = self.create_publisher(Float32, '/gripper_desired', 1)
        self.pub_joints = self.create_publisher(JointState, '/joint_angles_desired', 1)
        self.endpoint_msg = ME439PointXYZ()
        self.gripper_msg = Float32()
        self.joint_msg = JointState()
        self.joint_msg.name = JOINT_NAMES
        self.create_subscription(PointStamped, ball_topic, self.on_ball, 1)
        self.create_subscription(JointState, '/joint_angles_desired', self.on_joint_cmd, 10)

        self.timer = self.create_timer(1.0 / self.command_frequency, self.tick)
        self.get_logger().info('Ball thrower ready (%.0f Hz). Waiting for a steady ball position on %s'
                               % (self.command_frequency, ball_topic))

    # ------------------------------------------------------------------ helpers
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.state = state
        self.get_logger().info('State: ' + STATE_NAMES[state])

    def limit(self, q):
        return np.clip(np.asarray(q, dtype=float), self.j_min, self.j_max)

    def begin_move(self, state, target, speed=None):
        """Start a minimum-jerk Cartesian move from the current goal to target."""
        target = np.asarray(target, dtype=float)
        speed = self.endpoint_speed if speed is None else speed
        t, traj = smoo.minimum_jerk_interpolation(self.goal, target, speed, self.command_frequency)
        # The interpolation stops one step short of the end point, so append it.
        self.traj = np.vstack((np.reshape(traj, (-1, 3)), target))
        self.idx = 0
        self.set_state(state)

    def joint_ramp(self, q0, q1, speed):
        """Slow minimum-jerk joint-space ramp from q0 to q1; the duration follows from the largest joint
        change and `speed` (rad/s). Rows are the successive commands, ending exactly at q1."""
        dmax = float(np.max(np.abs((q1 - q0)[0:6])))
        duration = max(0.5, dmax / speed)
        n = max(1, int(round(duration * self.command_frequency)))
        s = np.array([min_jerk((k + 1) / n) for k in range(n)])
        return q0 + np.outer(s, q1 - q0)

    def hold_rows(self, q, seconds):
        n = int(round(seconds * self.command_frequency))
        return np.tile(q, (n, 1)) if n > 0 else np.zeros((0, 7))

    def begin_joint_move(self, state, rows):
        self.jtraj = rows
        self.idx = 0
        self.set_state(state)

    # ------------------------------------------------------------------ inputs
    def on_ball(self, msg):
        if self.state != WAIT:
            return      # ignore the ball (and our own arm) once a pick has started
        self.samples.append((self.now_sec(), np.array([msg.point.x, msg.point.y, msg.point.z])))

    def on_joint_cmd(self, msg):
        """Remember the IK solutions xarm_kinematics publishes; our own joint commands are ignored."""
        if self.state not in ENDPOINT_STATES:
            return
        q = np.array(msg.position, dtype=float)
        if len(q) != 7 or not np.all(np.isfinite(q)):
            return
        self.q_latest = q
        if self.state == WAIT:
            self.q_home_open = q.copy()     # in WAIT the gripper is open and the endpoint is home_xyz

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

        elif self.state in JOINT_STATES:
            if self.idx < len(self.jtraj):
                self.q_cmd = self.jtraj[self.idx]
                self.gripper = float(self.q_cmd[6])
                self.idx += 1
            else:
                self.finish_joint_move()

        self.publish_commands()

    def finish_move(self):
        if self.state == APPROACH:
            self.begin_move(DESCEND, [self.ball_xy[0], self.ball_xy[1], self.grasp_height], speed=self.descend_speed)
        elif self.state == DESCEND:
            self.gripper = self.gripper_closed
            self.grasp_start = self.now_sec()
            self.set_state(GRASP)
        elif self.state == LIFT:
            self.start_thrower_homing()

    # ------------------------------------------------------------------ throw sequence
    def start_thrower_homing(self):
        q = self.q_latest
        if q is None or not np.all(np.isfinite(q)):
            self.get_logger().error('No valid IK solution for the lift pose. Dropping the ball instead of throwing.')
            self.reset_for_next_ball()
            return
        q0 = self.limit(q)
        q0[6] = self.gripper_closed
        q1 = self.homing_joints.copy()
        q1[6] = self.gripper_closed                     # keep gripping the ball
        rows = np.vstack((self.joint_ramp(q0, q1, self.homing_speed), self.hold_rows(q1, self.homing_hold)))
        self.q_cmd = q0
        self.begin_joint_move(THROWER_HOMING, rows)

    def start_throw(self):
        q = self.jtraj[-1].copy()                       # thrower_homing pose, gripper closed
        s0, s1 = q[1], self.throw_end_shoulder
        step = self.throw_speed / self.command_frequency
        n = max(2, int(np.ceil(abs(s1 - s0) / step)))
        shoulder = np.linspace(s0, s1, n + 1)[1:]       # constant-speed sweep of the shoulder only
        shoulder = np.clip(shoulder, self.j_min[1], self.j_max[1])
        rows = np.tile(q, (n, 1))
        rows[:, 1] = shoulder
        # First step at/after the release angle (minus the lead). Works for either sweep direction.
        sign = 1.0 if s1 >= s0 else -1.0
        trigger = self.release_shoulder - sign * self.release_lead
        crossed = np.flatnonzero(sign * (shoulder - trigger) >= 0)
        if len(crossed) == 0:
            self.get_logger().warn('release_shoulder %.2f is never reached by the sweep (%.2f -> %.2f); '
                                   'releasing on the last step.' % (self.release_shoulder, s0, s1))
            release_idx = n - 1
        else:
            release_idx = int(crossed[0])
        release_part = rows[release_idx:].copy()
        release_part[:, 6] = self.gripper_open          # gripper open from here on
        self.release_rows = release_part
        self.begin_joint_move(THROW, rows[:release_idx])
        self.get_logger().info('Throw: %d steps of %.0f ms, release at step %d (shoulder %.2f rad)'
                               % (n, 1000.0 / self.command_frequency, release_idx, shoulder[release_idx]))

    def start_homing(self):
        q_end = self.jtraj[-1].copy()                   # end of the sweep, gripper open
        q_end[6] = self.gripper_open
        if self.q_home_open is None:
            self.get_logger().warn('No stored IK solution for home_xyz; letting xarm_kinematics drive the arm home.')
            self.reset_for_next_ball()
            return
        q_home = self.limit(self.q_home_open)
        q_home[6] = self.gripper_open
        rows = np.vstack((self.hold_rows(q_end, self.post_throw_hold),
                          self.joint_ramp(q_end, q_home, self.homing_speed)))
        self.begin_joint_move(HOMING, rows)

    def finish_joint_move(self):
        if self.state == THROWER_HOMING:
            self.start_throw()
        elif self.state == THROW:
            self.get_logger().info('Release!')
            self.begin_joint_move(RELEASE, self.release_rows)
        elif self.state == RELEASE:
            self.start_homing()
        elif self.state == HOMING:
            self.get_logger().info('Throw complete: back at home_xyz.')
            self.reset_for_next_ball()

    def reset_for_next_ball(self):
        """Forget the previous ball and start looking for a new one (gripper open, at home)."""
        self.gripper = self.gripper_open
        self.goal = self.home_xyz.copy()
        self.samples.clear()
        self.ball_xy = None
        self.t_start = self.now_sec()      # start_delay applies again, so the arm settles first
        self.set_state(WAIT)
        self.get_logger().info('Ready for the next ball.')

    def publish_commands(self):
        self.gripper_msg.data = float(self.gripper)
        self.pub_gripper.publish(self.gripper_msg)
        if self.state in JOINT_STATES:
            # Bypass the IK: send joint angles directly. No endpoint is published, so xarm_kinematics stays quiet.
            self.joint_msg.position = [float(v) for v in self.q_cmd]
            self.joint_msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_joints.publish(self.joint_msg)
        else:
            self.endpoint_msg.xyz = [float(v) for v in self.goal]
            self.pub_endpoint.publish(self.endpoint_msg)


def main(args=None):
    try:
        rclpy.init(args=args)
        thrower = BallThrower()
        rclpy.spin(thrower)
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()


if __name__ == '__main__':
    main()