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

# publishes control_angles, can be used for hardware too

class ControlAnglesPublisher(Node):
    def __init__(self):
        super().__init__('control_angles_publisher')
        self.timer_period = 0.1
        self.control_pub = self.create_publisher(Float64MultiArray, '/control_angles', 10)
        self.timer_ = self.create_timer(self.timer_period, self.timer_callback)  # 10 Hz  
        self.phase_offsets = {
            'FL': 1.2*math.pi,
            'FR': 0.0,
            'RL': 0.0,
            'RR': 1.2*math.pi
        }
        self.start_time = time.time()

    def leg_gait(self,phase):
        t = time.time() - self.start_time
        freq = 1.0  # gait frequency (1 Hz = 1 full trot cycle per second)

        # Motion amplitude per joint
        hip_amp = 0.8
        knee_amp = 1.0

        # Base angles (to keep knees bent, not fully extended)
        hip_base = 0.0
        knee_base = 0.0

        hip_angle = hip_base + hip_amp * math.sin(2 * math.pi * freq * t + phase)
        knee_angle = knee_base + knee_amp * math.sin(2 * math.pi * freq * t + phase )  # slight lag for realism
        return hip_angle, knee_angle
    
    def timer_callback(self):
        command = Float64MultiArray()
        angles = []
        for i in self.phase_offsets.values():
            hip_angle, knee_angle = self.leg_gait(i)
            angles += [hip_angle, knee_angle]
        command.data = angles
        self.control_pub.publish(command)        
    
def main(args=None):
    rclpy.init(args=args)
    node = ControlAnglesPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
