#!/usr/bin/env python3

# ROS node to command the "xArm 1S" through the HiWonder Bus servo controller 
# Peter Adamczyk, University of Wisconsin - Madison
# Updated 2026-11-05

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup 
from rclpy.executors import MultiThreadedExecutor
import traceback 
import numpy as np
from scipy import interpolate
# IMPORT the messages: 
from sensor_msgs.msg import JointState
from xarmrob_interfaces.msg import ME439JointCommand
# IMPORT the arm controller
import xarm


class CommandXArm(Node): 
    def __init__(self): 
        super().__init__('command_arm')
                    
        # =============================================================================
        #   Subscribe to "/joint_angles_desired" to get joint angle values. 
        # =============================================================================
        ## This will come from joint angle sliders or anything else that specifies Angles rather than direct commands. 
        self.sub_joint_angles = self.create_subscription(JointState, '/joint_angles_desired', self.compute_commands, 1, callback_group=ReentrantCallbackGroup())
        #   NOTE the Callback to the "self.compute_commands" method, which will compute the commands that should be sent to each specific motor. 
        
        # =============================================================================
        #   Subscribe to "/bus_servo_commands" to get commands for direct use with the digital bus servo motors. 
        # =============================================================================
        ## This will come from command sliders or anything else that specifies Commands directly rather than joint angles.
        ## Note the message type "JointState" -- this maintains the structure of a JointState object even though the position[] field will be specified by command value rather than angle. 
        self.sub_bus_servo_commands = self.create_subscription(ME439JointCommand, '/bus_servo_commands', self.set_servos, 1, callback_group=ReentrantCallbackGroup())
        #   NOTE the Callback to the "self.set_servos" method, which will command the motors directly and also compute what joint angle the system model thinks that is. 
        
        # =============================================================================
        #   # Publisher for the digital servo motor commands. 
        # =============================================================================
        self.pub_bus_servo_commands = self.create_publisher(ME439JointCommand,'/bus_servo_commands',1)
        self.bus_servo_commands_msg = ME439JointCommand()

        # =============================================================================
        #   # Publisher for the Joint States. 
        # =============================================================================
        self.pub_joint_states = self.create_publisher(JointState,'/joint_states',1)
        self.joint_state_msg = JointState()
        

        
        # Load parameters to keep handy for the functions below: 

        # Matched Lists of Servo Indices and ID Numbers
        self.bus_servo_indices_base_to_tip = self.declare_parameter('bus_servo_indices_base_to_tip',[0,1,2,3,4,5,6]).value
        self.bus_servo_IDs_base_to_tip = self.declare_parameter('bus_servo_IDs_base_to_tip',[6,5,4,7,3,2,1]).value    
        self.bus_servo_startup_cmds_base_to_tip = self.declare_parameter('bus_servo_startup_cmds_base_to_tip', [500,500,500,500,500,500,500]).value
        
        self.cmd_all = self.bus_servo_startup_cmds_base_to_tip
        self.servo_pos = self.bus_servo_startup_cmds_base_to_tip
        

        # Try to set up the "xarm" library to commend the digital servo motors at the joints. 
        # If it fails, assume there's no arm present and just publish the commands instead. 
        try: 
            # arm is the first xArm detected which is connected to USB
            # Note: under the hood it is using "hid" API ("sudo pip3 install hidapi") to get access to the controller. 
            # self.arm = xarm.Controller('USB',debug=True)
            self.arm = xarm.Controller('USB')
            IDs = self.bus_servo_IDs_base_to_tip
            self.servos=[xarm.Servo(x) for x in IDs]
            self.arm_is_present = True
            
        except: 
            self.get_logger().info('No xArm controller Detected. Publishing only!')
            self.arm_is_present = False

        # command frequency parameter: how often we expect it to be updated    
        self.command_frequency = self.declare_parameter('command_frequency',5).value
        self.movement_time_ms = round(1000/self.command_frequency)  # milliseconds for movement time. 

        # Parameters of the specific XArm
        self.ref_angs = np.array(self.declare_parameter('reference_angles_0_to_6',[0., -1.57, 1.57, 0., 0., 0., 0.]).value)
        self.ref_cmds = np.array(self.declare_parameter('reference_commands_0_to_6',[500,500,500,500,500,500,90]).value)
        self.gains = np.array(self.declare_parameter('calibration_gains_rad_to_cmd_0_to_6',[238.7324,238.7324,238.7324,238.7324,238.7324,238.7324,331.0436]).value)
        self.signs = np.array(self.declare_parameter('calibration_signs_rad_to_cmd_0_to_6',[1,-1,1,-1,1,1,1]).value)
        self.cmd_mins = np.array(self.declare_parameter('command_mins_0_to_6',[0,120,140,0,0,0,90]).value)
        self.cmd_maxs = np.array(self.declare_parameter('command_maxs_0_to_6',[1000,870,880,1000,1000,1000,610]).value)
        self.ang_mins = np.array(self.declare_parameter('angle_mins_0_to_6',[-2.62, -3.14, 0., -1.92, -1.75, -1.92,  0.]).value)
        self.ang_maxs = np.array(self.declare_parameter('angle_maxs_0_to_6',[2.62, 0., 3.14, 1.92, 1.75, 1.92, 1.57]).value)

        # Initialize arm position, slowly: 
        self.initializing = True
        if self.arm_is_present:
            self.command_bus_servos(self.bus_servo_indices_base_to_tip , self.bus_servo_startup_cmds_base_to_tip)
        
        self.timer = self.create_timer(self.movement_time_ms/1000, self.set_joint_state)


    # =============================================================================
    #   # Callback function: receives a desired joint angle, computes servo commands. 
    def compute_commands(self, msg_in): 
        # unpack joint angle settings
        jt_all = msg_in.position
        
        # Test for clipping, pack, and send 
        try: 
            # test joint angles for clipping
            jt_all_clipped = [np.clip(x,mn,mx) for x, mn, mx in zip(jt_all, self.ang_mins, self.ang_maxs)]
            jt_i_clipped = np.flatnonzero(~np.equal(jt_all,jt_all_clipped))  # indices of elements where clipping affected the value. 
            if len(jt_i_clipped)>0:
                raise ValueError(f'Clipping Joint(s) Angles {jt_i_clipped}')
                
            # convert the joint angles to bus servo commands
            # For each angle, use its calibration parameters (reference angle, matched reference command, gain, sign) to compute a bus servo command
            cmd_all = list(map(self.ang_rad_to_cmd, zip(jt_all, self.ref_angs, self.ref_cmds, self.gains, self.signs) ) )
            
            # test commands for clipping
            cmd_all_clipped = [np.clip(x,mn,mx) for x, mn, mx in zip(cmd_all, self.cmd_mins, self.cmd_maxs)]
            cmd_i_clipped = np.flatnonzero(~np.equal(cmd_all,cmd_all_clipped))  # indices of elements where clipping affected the value. 
            if len(cmd_i_clipped)>0:
                raise ValueError(f'Clipping Joint(s) Commands {cmd_i_clipped}')
                
            # IF it gets here, all the angles are good.
            # Pack the Commands message and publish it. 
            self.bus_servo_commands_msg.command = cmd_all
            self.bus_servo_commands_msg.name = ['cmd00','cmd01','cmd02','cmd03','cmd04','cmd05','cmd06']
            self.bus_servo_commands_msg.enable = True
            self.bus_servo_commands_msg.header.stamp = self.get_clock().now().to_msg()
            # Publish the bus servo commands, and let the handler for that message receive it. 
            self.pub_bus_servo_commands.publish(self.bus_servo_commands_msg)

        except ValueError: 
            # traceback.print_exc(limit=1)
            # self.get_logger().error('ERROR: Value out of range. Not Publishing Joint State.')
            exc = traceback.format_exc(limit=1)
            self.get_logger().error(exc.splitlines()[-1])
        
    # =============================================================================
    #   # Callback function: receives servo commands and publishes /joint_states, e.g. for an RVIZ simulation
    def set_servos(self, msg_in):
        # look for a bunch of NaNs to indicate the Shutdown command. 
        # if all(np.isnan(msg_in.command)):
        
        if not(msg_in.enable):
            self.shutdown_arm()
            return
        
        # unpack the commands coming in. 
        self.cmd_all = msg_in.command 
                    
        # # send the servo commands if (and only if) there's an arm attached. 
        # if self.arm_is_present:
            # self.command_bus_servos( self.bus_servo_indices_base_to_tip, self.cmd_all)

        # # Pack the Joint State and publish it. 
        # try:
        #     # convert the joint state to bus servo commands
        #     jt_all = self.convert_commands_to_joint_state(cmd_all)
        #     self.joint_state_msg.position = jt_all
        #     self.joint_state_msg.name = ['base_joint', 'shoulder_joint', 'elbow_joint', 'forearm_joint', 'wrist_joint', 'fingers_joint', 'gripper']
        #     self.joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        #     self.pub_joint_states.publish(self.joint_state_msg)
        # except ValueError: 
        #     # traceback.print_exc(limit=1)
        #     # self.get_logger().error('ERROR: Value out of range. Not Publishing Joint State.')
        #     exc = traceback.format_exc(limit=1)
        #     self.get_logger().error(exc.splitlines()[-1])
        
    
    # Utility function to convert a single joint's angle into its associated command 
    def ang_rad_to_cmd(self, tup):
        # tup is a tuple of (ang, ref_ang, ref_cmd, gain, sign)
        cmd = int((tup[0]-tup[1])*tup[3]*tup[4] + tup[2])
        return cmd
        
    # Utility function to convert a single joint's command into its associated angle 
    def cmd_to_ang_rad(self, tup): 
        # tup is a tuple of (cmd, ref_ang, ref_cmd, gain, sign)
        ang = (tup[0]-tup[2])/tup[3]/tup[4]+tup[1]
        return ang
        

    # Utility function to Read the current positions of all the servos, convert to Joint State, and publish the Joint State. 
    # Added: actually move the servos.
    def set_joint_state(self): 
        if self.arm_is_present:
            # Take the opportunity before sending commands to read current state. 
            self.read_bus_servos()
        else:
            self.servo_pos = self.cmd_all 
        # print(pos_all)
        # if not pos_all == None:
        # Pack the Joint State and publish it. 
        try:
            # convert the bus servo commands to joint state 
            # For each command, use its calibration parameters (reference angle, matched reference command, gain, sign) to compute a joint angle
            jt_all = list(map(self.cmd_to_ang_rad, zip(self.cmd_all, self.ref_angs, self.ref_cmds, self.gains, self.signs) ) )
            
            self.joint_state_msg.position = jt_all
            self.joint_state_msg.name = ['base_joint', 'shoulder_joint', 'elbow_joint', 'forearm_joint', 'wrist_joint', 'fingers_joint', 'gripper']
            self.joint_state_msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_joint_states.publish(self.joint_state_msg)
        except : 
            # traceback.print_exc()
            # self.get_logger().error('ERROR: Value out of range. Not Publishing Joint State.')
            exc = traceback.format_exc(limit=1)
            self.get_logger().error(exc.splitlines()[-1])
            
            
        # send the servo commands if (and only if) there's an arm attached. 
        if self.arm_is_present:
            self.command_bus_servos( self.bus_servo_indices_base_to_tip, self.cmd_all)
        
        
    # Function to command any Hiwonder Bus Servo with a given command
    def command_bus_servo(self, servo_index, cmd):
        if self.arm_is_present:
            servo_ID = self.bus_servo_IDs_base_to_tip[servo_index]
            self.arm.setPosition([ [servo_ID, cmd] ], duration=self.movement_time_ms )

    # Function to command all Hiwonder Bus Servos with individual commands
    def command_bus_servos(self, servo_indices, cmds):
        if self.arm_is_present:
            # print(cmds)
            servo_IDs = [self.bus_servo_IDs_base_to_tip[x] for x in servo_indices]
            if self.initializing: 
                self.arm.setPosition( list(zip(servo_IDs, cmds)), duration=1000 )
                self.initializing = False
            else: 
                self.arm.setPosition( list(zip(servo_IDs, cmds)), duration=self.movement_time_ms )
        
    # Function to shut down all the servos by sending them the shutdown command.
    def shutdown_arm(self):
        if self.arm_is_present:
            self.arm.servoOff()
            print('Attempting to Power Down XArm.')

    # Function to read the values of all Hiwonder Bus Servos with individual commands
    def read_bus_servos(self):
        return
        # try:
        #     self.servo_pos = [self.arm.getPosition(s) for s in self.servos]
        #     # return servo_pos
        # except:
        #     # traceback.print_exc()
        #     self.get_logger().error('Bad servo read.')




def main(args=None):
    rclpy.init(args=args)
    command_xarm_instance = CommandXArm()
    executor = MultiThreadedExecutor()
    
    try: 
        rclpy.spin(command_xarm_instance, executor=executor)
        
        
    except: 
        traceback.print_exc()
        command_xarm_instance.shutdown_arm()
        


if __name__ == '__main__':
    main()
