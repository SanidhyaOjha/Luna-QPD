#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from quadruped_interfaces.msg import LegCommands
import math
import time

class ControlAnglesPublisher(Node):
    def __init__(self):
        super().__init__('control_angles_publisher')
        self.timer_period = 0.1
        self.control_pub = self.create_publisher(LegCommands, '/control_angles', 10)
        self.timer_ = self.create_timer(self.timer_period, self.timer_callback)  # 10 Hz
        self.legs = ["front_left", "front_right", "rear_left", "rear_right"]
        self.start_delay = 3.0   # seconds
        self.node_start_time = time.time()

        self.phase_offsets = {
            'front_left': math.pi, 
            'front_right': 0.0,
            'rear_left': 0.0, 
            'rear_right': math.pi
            }
        
        self.start_time = time.time()

    def leg_gait(self, phase):
        t = time.time() - self.start_time
        freq = 1.0
        hip_amp = 0.8
        knee_amp = 1.0
        hip_base = 0.0
        knee_base = 0.0
        hip_angle = hip_base + hip_amp * math.sin(2 * math.pi * freq * t + phase)
        knee_angle = knee_base + knee_amp * math.sin(2 * math.pi * freq * t + phase )  # slight lag for realism
        return hip_angle, knee_angle
    
    def timer_callback(self):
        if time.time() - self.node_start_time > self.start_delay:
            command = LegCommands()
            command.bot_name = 'Quadruped'
            for leg in self.legs:
                phase = self.phase_offsets[leg]
                hip_angle, knee_angle = self.leg_gait(phase)

                leg_msg = getattr(command, leg)
                if leg.startswith("front"):
                    leg_msg.hip_roll = 0.0
                    leg_msg.hip_pitch = hip_angle
                    leg_msg.knee_pitch = knee_angle
                else:
                    leg_msg.hip_pitch = hip_angle
                    leg_msg.knee_pitch = knee_angle
            self.control_pub.publish(command)
    
def main(args=None):
    rclpy.init(args=args)
    node = ControlAnglesPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
