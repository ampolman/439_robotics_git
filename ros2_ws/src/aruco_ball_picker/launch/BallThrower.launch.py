import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Vision + thrower parameters live in the aruco_ball_picker package (config/params.yaml)
    vision_params = os.path.join(get_package_share_directory('aruco_ball_picker'),
                                 'config', 'params.yaml')
    # Arm calibration / kinematics parameters live in the xarmrob package
    xarm_params = os.path.join(get_package_share_directory('xarmrob'),
                               'config', 'robot_xarm_info.yaml')

    launch_arm = LaunchConfiguration('launch_arm_nodes')
    # command_xarm sends each servo command with a duration of 1000/command_frequency ms, so the
    # fast throw needs a high rate. command_xarm, xarm_kinematics and ball_thrower must all match.
    cmd_freq = ParameterValue(LaunchConfiguration('command_frequency'), value_type=int)

    return LaunchDescription([
        # Set to false if the arm nodes (command_xarm, xarm_kinematics) are already running
        # (they must then also be running at the same command_frequency)
        DeclareLaunchArgument('launch_arm_nodes', default_value='true',
                              description='Also start command_xarm and xarm_kinematics'),
        DeclareLaunchArgument('command_frequency', default_value='20',
                              description='Hz, integer. Used by command_xarm, xarm_kinematics and ball_thrower'),

        # ---- Arm nodes (calibration YAML first, then the faster command_frequency overrides it)
        Node(package='xarmrob', executable='command_xarm', name='command_xarm',
             output='screen', parameters=[xarm_params, {'command_frequency': cmd_freq}],
             condition=IfCondition(launch_arm)),
        Node(package='xarmrob', executable='xarm_kinematics', name='xarm_kinematics',
             output='screen', parameters=[xarm_params, {'command_frequency': cmd_freq}],
             condition=IfCondition(launch_arm)),

        # ---- Vision: marker pose, then ball position in the marker and robot frames
        Node(package='aruco_ball_picker', executable='aruco_node', name='aruco_node',
             parameters=[vision_params], output='screen'),
        Node(package='aruco_ball_picker', executable='ball_node', name='ball_node',
             parameters=[vision_params], output='screen'),

        # ---- Thrower: params.yaml first (ball_thrower section), then the values below
        Node(package='aruco_ball_picker', executable='ball_thrower', name='ball_thrower',
             output='screen',
             parameters=[vision_params, {
                 'command_frequency': cmd_freq,
                 'endpoint_speed': 0.05,            # m/s (approach / lift)
                 'home_xyz': [0.1, -0.165, 0.155],  # start-up / return position (same as ColorBallPicker)
                 'hover_height': 0.08,              # m, z above the ball for approach and lift
                 # grasp_height and descend_speed come from params.yaml
                 'gripper_open': 0.0,               # rad
                 'gripper_closed': 1.0,             # rad (max 1.571); tune to your ball size
                 'grasp_time': 2.5,                 # s
                 'reach_min': 0.11,                 # m, closest radius from the base
                 'reach_max': 0.36,                 # m, farthest radius from the base
                 'start_delay': 3.0,                # s after launch / after each throw before looking for a ball
             }]),
    ])