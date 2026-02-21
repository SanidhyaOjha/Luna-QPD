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

# Sanidhya's code, works for gazebo

class GazeboLoopClosurePublisher(Node):
    def __init__(self):
        super().__init__('gazebo_loop_closer_publisher')
        self.publisher = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.timer_period = 0.1
        self.timer_ = self.create_timer(self.timer_period, self.timer_callback)  # 10 Hz
        self.phase_offsets = {
            'FL': 0.0,
            'FR': math.pi/2,
            'RL': math.pi/2,
            'RR': 0.0,
        }
        self.start_time = time.time()


    def leg_gait(self,phase):
        t = time.time() - self.start_time
        freq = 1.0  # gait frequency (1 Hz = 1 full trot cycle per second)

        # Motion amplitude per joint
        hip_amp = 0.6
        knee_amp = 0.8

        # Base angles (to keep knees bent, not fully extended)
        hip_base = 0.0
        knee_base = 0.8

        hip_angle = hip_base + hip_amp * math.sin(2 * math.pi * freq * t + phase)
        knee_angle = knee_base + knee_amp * math.sin(2 * math.pi * freq * t + phase )  # slight lag for realism
        return hip_angle, knee_angle


    def timer_callback(self):
        # control_angles = [0.0, 0.0]
        # control_angles[1] += 0.54
        output_angle = []
        for leg, phase in self.phase_offsets.items():

            control_angles = list(self.leg_gait(phase))
            control_angles[1] -= ((math.pi)/4)
            control_angle_diff = round(control_angles[1] - control_angles[0], 2)
            control_angle_sum = round(control_angles[1] + control_angles[0], 2)
            output_angle.append(control_angles[0])
            output_angle.append(-control_angle_sum) # fix offset, -0.4 is the max position of tibia joints, find limits of motor connnect joint and make it according to that
            output_angle.append(-control_angle_sum)
            output_angle.append(-control_angles[1]-0.78)
            output_angle.append(-control_angles[1]-0.78) 
            output_angle.append(control_angles[1]-0.51)
            output_angle.append(-control_angle_sum)
            if leg == 'FR' or leg =='FL':
                output_angle.append(0.0)
        # self.get_logger().info(str(output_angle))
        msg = Float64MultiArray()
        msg.data = output_angle
        self.publisher.publish(msg)
    
def main(args=None):
    rclpy.init(args=args)
    node = GazeboLoopClosurePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
