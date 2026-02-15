#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from quadruped_interfaces.msg import SingleLegJointState, LegJointStates # type: ignore
import math
import sympy as sp
import numpy as np

# Meant for scalability, doesn't work, can't complete it now since have forgotten the workflow planned for it

class LoopClosureJointStatePublisher(Node):
    def __init__(self):
        super().__init__('gazebo_joint_state_publisher')
        self.subscription = self.create_subscription(
            LegJointStates,
            '/quadleg_joint_states',
            self.joint_state_callback,
            10
        )
        self.publisher = self.create_publisher(SingleLegJointState, '/leg_angles_test', 10)
        self.joint_positions = {}
        self.leg_names = ['front_left', 'front_right', 'rear_left', 'rear_right']

    def joint_state_callback(self, msg):
        # Store the joint values
        for i, leg in enumerate(msg.leg_joint_states):
            self.joint_positions[f'leg_{self.leg_names[i]}_leg_pitch_control_motor_angle'] = leg.leg_pitch_control_motor_angle
            self.joint_positions[f'leg_{self.leg_names[i]}_leg_roll_control_motor_angle'] = leg.leg_roll_control_motor_angle
            self.joint_positions[f'leg_{self.leg_names[i]}_knee_control_motor_angle'] = leg.knee_control_motor_angle 
        for i in range(len(self.leg_names)):
            new_msg = SingleLegJointState()
            new_msg.leg_name = self.leg_names[i]  # Example for front_left leg
            new_msg.leg_pitch_control_motor_angle = self.joint_positions[f'leg_{self.leg_names[i]}_leg_pitch_control_motor_angle']
            new_msg.leg_roll_control_motor_angle = self.joint_positions[f'leg_{self.leg_names[i]}_leg_roll_control_motor_angle']
            new_msg.knee_control_motor_angle = self.joint_positions[f'leg_{self.leg_names[i]}_knee_control_motor_angle']
            self.publisher.publish(new_msg)
    
def main(args=None):
    rclpy.init(args=args)
    node = LoopClosureJointStatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()