#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from quadruped_description.msg import SingleLegJointState # type: ignore
import math
import sympy as sp
import numpy as np

class LoopClosureJointStatePublisher(Node):
    def __init__(self):
        super().__init__('custom_joint_state_publisher')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        self.publisher = self.create_publisher(SingleLegJointState, '/joint_states_modified_test', 10)
        self.joint_positions = {}

    def joint_state_callback(self, msg):
        # Store the joint values
        new_msg = SingleLegJointState()
        new_msg.leg_pitch_control_motor_angle = 0.0
        new_msg.leg_roll_control_motor_angle = 0.0
        new_msg.knee_control_motor_angle = 0.0

        self.publisher.publish(new_msg)
    
def main(args=None):
    rclpy.init(args=args)
    node = LoopClosureJointStatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()