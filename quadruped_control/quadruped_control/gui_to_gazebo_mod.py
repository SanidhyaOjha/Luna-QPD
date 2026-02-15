#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from quadruped_interfaces.msg import LegJointStates #type: ignore
from std_msgs.msg import Float64MultiArray
import math
import sympy as sp
import numpy as np

# Publishes closed joint states received to Gazebo, doesn't work, needs joint_state_publisher_gui and joint_state_closer

class LoopClosureJointStatePublisher(Node):
    def __init__(self):
        super().__init__('gui_to_gazebo_mod')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states_modified',
            self.joint_state_callback,
            10
        )
        self.publisher = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)

        self.joint_positions = {}

    def joint_state_callback(self, msg):
        # Store the joint values
        for i, name in enumerate(msg.name):
            self.joint_positions[name] = msg.position[i]

        
        # Republish
        new_msg = Float64MultiArray()
        forward_commands = []
        leg_names = ['front_left', 'front_right', 'rear_left', 'rear_right']
        joint_names = ['_leg_joint', '_femur_tibia_joint', 
                       '_femur_outer_tibia_joint', '_motor_connect_base_joint', 
                       '_shoulder_disk_base_joint', '_motor_extension_28mm_link_joint', 
                       '_shoulder_disk_100mm_link_joint']
        for i in leg_names:
            for j in joint_names:
                joint_name = i + j
                forward_commands.append(float(self.joint_positions[joint_name]))
            # self.get_logger().info(str(forward_commands))
        new_msg.data = forward_commands

        self.publisher.publish(new_msg) 
    
def main(args=None):
    rclpy.init(args=args)
    node = LoopClosureJointStatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()