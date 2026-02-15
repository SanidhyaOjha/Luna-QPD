#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from quadruped_interfaces.msg import LegJointStates #type: ignore
from std_msgs.msg import Float64MultiArray
import math
import sympy as sp
import numpy as np
import time

# works for gazebo, needs joint state offsets to be fixed, doesn't publish control angles on its own

class GazeboLoopClosure(Node):
    def __init__(self):
        super().__init__('gazebo_loop_closer')
        self.publisher = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.control_subscriber = self.create_subscription(Float64MultiArray, '/control_angles', self.closer_callback, 10)
        self.phase_offsets = {
            'FL': 1.2*math.pi,
            'FR': 0.0,
            'RL': 0.0,
            'RR': 1.2*math.pi
        }
        
    def closer_callback(self, msg: Float64MultiArray):
        output_angle = []
        control_angles = msg.data
        for i in range(0,len(control_angles),2):
            control_angle_diff = round(control_angles[i+1] - control_angles[i], 2)
            control_angle_sum = round(control_angles[i+1] + control_angles[i], 2)
            output_angle.append(control_angles[i])
            output_angle.append(-control_angle_sum) # fix offset, -0.4 is the max position of tibia joints, find limits of motor connnect joint and make it according to that
            output_angle.append(-control_angle_sum)
            output_angle.append(-control_angles[i+1]-0.5)
            output_angle.append(-1.2) 
            output_angle.append(control_angles[i+1]-0.3)
            output_angle.append(-control_angle_sum)
        # output_angle = output_angle*4
        gazebo_command = Float64MultiArray()
        gazebo_command.data = output_angle
        self.publisher.publish(gazebo_command)
    
def main(args=None):
    rclpy.init(args=args)
    node = GazeboLoopClosure()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
