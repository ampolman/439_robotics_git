#!/usr/bin/env python3

# ROS node to command the "xArm 1S" using manually typed joint angles.  
# Peter Adamczyk, University of Wisconsin - Madison
# Updated 2026-11-05
 
import rclpy
from rclpy.node import Node
import traceback 
import numpy as np
# IMPORT the messages: 
from sensor_msgs.msg import JointState
# from xarmrob_interfaces.msg import ME439JointCommand




class AngleKeyboard(Node): 
    def __init__(self): 
        super().__init__('angle_keyboard')

        # =============================================================================
        #   # Publisher for the joint angles. 
        # =============================================================================
        self.pub_joint_angles_desired = self.create_publisher(JointState,'/joint_angles_desired',1)
        
        # Create the message, with a nominal pose
        self.joint_startup_angs_base_to_tip = self.declare_parameter('joint_startup_angs_base_to_tip', [0., -1.5707, 1.5707, 0., 0., 0., 0.]).value
        self.ang_all = self.joint_startup_angs_base_to_tip
        self.joint_angles_desired_msg = JointState()
        self.joint_angles_desired_msg.name = ['base_joint', 'shoulder_joint', 'elbow_joint', 'forearm_joint', 'wrist_joint', 'fingers_joint', 'gripper'];
        self.joint_angles_desired_msg.position = self.ang_all      # upright neutral position
        # command frequency parameter: how often we expect it to be updated    
        self.command_frequency = self.declare_parameter('command_frequency',5).value
        self.movement_time_ms = round(1000/self.command_frequency)  # milliseconds for movement time. 

        # limits for each of the joints
        self.ang_mins = np.array(self.declare_parameter('angle_mins_0_to_6',[-2.62, -3.14, 0., -1.92, -1.75, -1.92,  0.]).value)
        self.ang_maxs = np.array(self.declare_parameter('angle_maxs_0_to_6',[2.62, 0., 3.14, 1.92, 1.75, 1.92, 1.57]).value)


        # Run a loop that gets input from the user
        while True:
            
            try: 
                in_string = input('Enter the 7 joint angles (float in Radians), formatted as a list:\n  [alpha0, beta1, beta2, gamma3, beta4, gamma5, gripper]   Enter to exit.\n')
                in_floats = list(map(float, in_string.strip('[]').split(',')))
                assert len(in_floats) == 7
            except: 
                retry = input('Bad Input. Try again? [y]/n: ')
                if (retry=='y') or (retry=='Y') or (retry==''):
                    continue
                else: 
                    return
                    
            prnttmpl = 'Input was [' + '{:.2f}, '*6 + '{:.2f}]\n'
            print(prnttmpl.format(*in_floats))
            self.ang_all = in_floats
            
            # Clip to allowed angles.
            self.ang_all = [np.clip(x,mn,mx) for x, mn, mx in zip(self.ang_all, self.ang_mins, self.ang_maxs)]
            
            ####    CODE HERE
            ## For continuous motion, put the 'send' command below inside another While loop  
            ## that moves to the new angles gradually. 
            ## Use 'self.movement_time_ms' to regulate the timing. 
            ####    END CODE
            
            prnttmpl = 'Moving to [' + '{:.2f}, '*6 + '{:.2f}]\n'
            self.get_logger().info(prnttmpl.format(*self.ang_all))

            self.send_joint_angles_desired()
            # else: 
                # print('Bad list of joint angles')            
                
    
    def send_joint_angles_desired(self):
        self.joint_angles_desired_msg.position = self.ang_all
        self.joint_angles_desired_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub_joint_angles_desired.publish(self.joint_angles_desired_msg)



def main(args=None):
    try: 
        rclpy.init(args=args)
        angle_keyboard_instance = AngleKeyboard()  
        # No need to "rclpy.spin(angle_keyboard_instance)" here because there's a while() loop blocking and keeping it alive. 
        
    except: 
        traceback.print_exc()
        


if __name__ == '__main__':
    main()


