import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Vision parameters (camera, marker, ball color, robot frame offset) live in the aruco_ball_picker package
    vision_params = os.path.join(get_package_share_directory('aruco_ball_picker'),
                                 'config', 'params.yaml')

    launch_arm = LaunchConfiguration('launch_arm_nodes')

    return LaunchDescription([
        # Set to false if the arm nodes (command_xarm, xarm_kinematics) are already running
        DeclareLaunchArgument('launch_arm_nodes', default_value='true',
                              description='Also start command_xarm and xarm_kinematics'),

        # ---- Arm nodes (executable names: check they match the entry points in your setup.py)
        #xarm_params = os.path.join(get_package_share_directory('xarmrob'), 'config', 'robot_xarm_info.yaml')
        Node(package='xarmrob', executable='command_xarm', output='screen',
             condition=IfCondition(launch_arm)),
        Node(package='xarmrob', executable='xarm_kinematics', output='screen',
             condition=IfCondition(launch_arm)),

        # ---- Vision: marker pose, then ball position in the marker and robot frames
        Node(package='aruco_ball_picker', executable='aruco_node', name='aruco_node',
             parameters=[vision_params], output='screen'),
        Node(package='aruco_ball_picker', executable='ball_node', name='ball_node',
             parameters=[vision_params], output='screen'),

        # ---- Picker
        Node(package='aruco_ball_picker', executable='color_ball_picker', name='color_ball_picker',
             output='screen',
             parameters=[
                 vision_params,{
                 'command_frequency': 5,            # keep equal to the arm nodes' command_frequency
                 'endpoint_speed': 0.05,            # m/s
                 'home_xyz': [0.1, -0.165, 0.155],   # start-up position
                 'hover_height': 0.08,              # m, z above the ball for approach and lift
                 #'grasp_height': 0.02,              # m, z of the endpoint when grasping
                 'gripper_open': 0.0,               # rad
                 'gripper_closed': 1.0,             # rad (max 1.571); tune to your ball size
                 'grasp_time': 2.5,                 # s
                 'release_at_home': True,          # True = drop the ball after returning
                 'reach_min': 0.11,                 # m, closest radius from the base
                 'reach_max': 0.36,                 # m, farthest radius from the base
                 'start_delay': 0.20,                # s after launch before looking for the ball
             }]),
    ])
