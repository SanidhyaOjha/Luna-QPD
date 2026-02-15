#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import numpy as np
import time

# Publishes controllable(hip, knee) joint states directly, works for rviz2, not for gazebo

class RvizPatternController(Node):
    def __init__(self):
        super().__init__('rviz_pattern_controller')
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.005, self.timer_callback)  # 20 Hz loop

        self.start_time = time.time()
        self.joint_names = [
            "front_right_motor_connect_base_joint",
            "front_left_motor_connect_base_joint",
            "rear_right_motor_connect_base_joint",
            "rear_left_motor_connect_base_joint"
        ]
        self.other_joint_names = []
        for i in ["front_right", "front_left", "rear_right", "rear_left"]:
            self.other_joint_names += [
                f"{i}_shoulder_disk_base_joint",
                f"{i}_motor_extension_28mm_link_joint",
                f"{i}_femur_outer_tibia_joint",
                f"{i}_shoulder_disk_base_joint",
                f"{i}_femur_tibia_joint",
                f"{i}_femur_outer_tibia_joint",
                f"{i}_leg_joint"
            ]

    def timer_callback(self):
        t = time.time() - self.start_time

        # Example gait: sine waves with phase offsets
        amplitudes = [0.3 for _ in range(4)]  # radians
        frequencies = [0.1, 0.1, 0.1, 0.1]  # Hz
        # phases = [0, math.pi, math.pi/2, 3*math.pi/2]  # staggered\
        phases = [math.pi*0.6, math.pi*0.6, math.pi*0.6, math.pi*0.6]  # all same phase

        positions = [
            amplitudes[i] * math.sin(2*math.pi*frequencies[i]*t + phases[i])
            for i in range(len(self.joint_names))
        ]
        for i in range(4):
            positions += [0.0 for _ in range(len(self.other_joint_names))]

         # Publish joint states
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names+self.other_joint_names
        msg.position = positions

        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RvizPatternController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
