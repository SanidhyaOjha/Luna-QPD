#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import sympy as sp
import numpy as np

# Publishes closed joint states, works with rviz2, joint_state_publisher_gui or rviz_gait_controller

class LoopClosureModifier(Node):
    def __init__(self):
        super().__init__('closed_joint_states_modifier')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        self.publisher = self.create_publisher(JointState, '/joint_states_modified', 10)
        self.joint_positions = {}

    def joint_state_callback(self, msg):
        # Store the joint values
        for i, name in enumerate(msg.name):
            self.joint_positions[name] = msg.position[i]

        # Compute dependent joints (example: tertiary_link_joint = hip_joint - some_offset)
        # You must define this logic based on your robot kinematics

        # dependent_joint_name = "front_right_shoulder_disk_base_joint"
        # if 'front_right_motor_connect_base_joint' in self.joint_positions:
        #     hip_angle = self.joint_positions['front_right_shoulder_disk_base_joint']
        #     dependent_angle = hip_angle
        #     self.joint_positions[dependent_joint_name] = dependent_angle

        self.apply_initial_offsets_to_all_legs()
        for i in ["front_right", "front_left", "rear_right", "rear_left"]:
            self.modify_joint_state(dependent_joint_name=f"{i}_shoulder_disk_base_joint", 
                                    control_joint_name=f"{i}_motor_connect_base_joint",
                                    mod= lambda theta: theta+0.0) # 0.9
            self.modify_joint_state(dependent_joint_name=f"{i}_motor_extension_28mm_link_joint",
                                    control_joint_name=f"{i}_motor_connect_base_joint", 
                                    mod = lambda theta: -theta-0.8) # -0.784 
            # self.modify_joint_state(dependent_joint_name=f"{i}_femur_tibia_joint", 
            # control_joint_name=f"{i}_motor_connect_base_joint", 
            # mod = lambda theta: theta+0.89)
            # self.modify_joint_state(dependent_joint_name=f"{i}_femur_tibia_joint", 
            # control_joint_name=f"{i}_leg_joint", 
            # mod = lambda theta: -theta)
            self.mutli_modify_joint_state(
                dependent_joint_name=f"{i}_femur_tibia_joint", 
                control_joint_list=[f"{i}_motor_connect_base_joint", f"{i}_leg_joint"], 
                mod_list=[lambda theta: theta+0.89, lambda theta: -theta]) # 0.89, 0
            # self.modify_joint_state(dependent_joint_name=f"{i}_femur_outer_tibia_joint", 
            # control_joint_name=f"{i}_motor_connect_base_joint", 
            # mod = lambda theta: theta+0.89)
            # self.modify_joint_state(dependent_joint_name=f"{i}_femur_outer_tibia_joint", 
            # control_joint_name=f"{i}_leg_joint", 
            # mod = lambda theta: -theta)
            self.mutli_modify_joint_state(
                dependent_joint_name=f"{i}_femur_outer_tibia_joint", 
                control_joint_list=[f"{i}_motor_connect_base_joint", f"{i}_leg_joint"], 
                mod_list=[lambda theta: theta+0.89, lambda theta: -theta]) # 0.89, 0
            # self.modify_joint_state(dependent_joint_name=f"{i}_shoulder_disk_100mm_link_joint", 
            # control_joint_name=f"{i}_motor_connect_base_joint", 
            # mod = lambda theta: -theta-0.268)
            # self.modify_joint_state(dependent_joint_name=f"{i}_shoulder_disk_100mm_link_joint", 
            # control_joint_name=f"{i}_leg_joint", 
            # mod = lambda theta: theta+0.31)
            self.mutli_modify_joint_state(
                dependent_joint_name=f"{i}_shoulder_disk_100mm_link_joint", 
                control_joint_list=[f"{i}_motor_connect_base_joint", f"{i}_leg_joint"], 
                mod_list=[lambda theta: -theta-0.268, lambda theta: theta]) # -0.268, 0

        # Republish
        new_msg = JointState()
        new_msg.header.stamp = self.get_clock().now().to_msg()
        new_msg.name = list(self.joint_positions.keys())
        new_msg.position = [float(self.joint_positions[n]) for n in new_msg.name]

        self.publisher.publish(new_msg)

    def modify_joint_state(self, dependent_joint_name, control_joint_name, mod=lambda x:x):
        if control_joint_name in self.joint_positions:
            hip_angle = self.joint_positions[control_joint_name]
            dependent_angle = mod(hip_angle)
            self.joint_positions[dependent_joint_name] = dependent_angle

    def mutli_modify_joint_state(self, dependent_joint_name, control_joint_list, mod_list):
        control_angles_list = []
        for i in control_joint_list:
            if i in self.joint_positions:
                control_angles_list.append(self.joint_positions[i])
        for i in range(len(mod_list)):
            control_angles_list[i] = mod_list[i](control_angles_list[i])
        output_angle = sum(control_angles_list)
        dependent_angle = output_angle
        self.joint_positions[dependent_joint_name] = dependent_angle

    def apply_initial_offset(self, joint_name, offset):
        if joint_name in self.joint_positions:
            self.joint_positions[joint_name] += offset

    def apply_initial_offsets_to_all_legs(self):
        for i in ["front_right", "front_left", "rear_right", "rear_left"]:
            self.apply_initial_offset(f"{i}_motor_connect_base_joint", -0.58)
            self.apply_initial_offset(f"{i}_motor_extension_28mm_link_joint", -0.178)
            self.apply_initial_offset(f"{i}_shoulder_disk_100mm_link_joint", 0.31)
            self.apply_initial_offset(f"{i}_shoulder_disk_base_joint", -0.58)    
    
def main(args=None):
    rclpy.init(args=args)
    node = LoopClosureModifier()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()