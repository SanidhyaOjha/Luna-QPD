#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from quadruped_interfaces.msg import LegCommands
from std_msgs.msg import Float64MultiArray
import time

class GazeboLoopCloser(Node):
    def __init__(self):
        super().__init__('gazebo_loop_closer')
        self.publisher = self.create_publisher(Float64MultiArray,'/forward_position_controller/commands',10)
        self.subscriber_ = self.create_subscription(LegCommands, "/control_angles", self.closer_callback, 10)
        self.last_msg_time = time.time()
        self.timeout = 2.0
        self.timer = self.create_timer(0.05, self.safety_timer)

        self.base_joints = ["leg_joint", "femur_tibia_joint", "femur_outer_tibia_joint", "motor_connect_base_joint",
                             "shoulder_disk_base_joint", "motor_extension_28mm_link_joint", "shoulder_disk_100mm_link_joint",]
        self.front_extra_joint = "hip_joint"
        self.legs = ["front_left", "front_right", "rear_left", "rear_right"]

        self.joint_order = []
        for prefix in self.legs:
            self.joint_order += [f"{prefix}_{suffix}" for suffix in self.base_joints]
            if prefix in ["front_left", "front_right"]:
                self.joint_order.append(f"{prefix}_{self.front_extra_joint}")

    def close_angles(self, msg):
        joint_commands = {}
        for leg in self.legs:
            leg_msg = getattr(msg, leg)
            hip = leg_msg.hip_pitch
            knee = leg_msg.knee_pitch
            control_angle_sum = round(knee + hip, 2)

            joint_commands[f"{leg}_leg_joint"] = -hip
            joint_commands[f"{leg}_femur_tibia_joint"] = -control_angle_sum + 0.1
            joint_commands[f"{leg}_femur_outer_tibia_joint"] = -control_angle_sum + 0.1
            joint_commands[f"{leg}_motor_connect_base_joint"] = -knee - 0.78
            joint_commands[f"{leg}_shoulder_disk_base_joint"] = -knee - 0.78
            joint_commands[f"{leg}_motor_extension_28mm_link_joint"] = knee 
            joint_commands[f"{leg}_shoulder_disk_100mm_link_joint"] = 0.53 

            if leg in ["front_left", "front_right"]:
                joint_commands[f"{leg}_hip_joint"] = leg_msg.hip_roll

        return joint_commands

    def closer_callback(self, msg: LegCommands):
        self.last_msg_time = time.time()
        joint_commands = self.close_angles(msg)
        output_angle = [joint_commands[name] for name in self.joint_order]
        msg = Float64MultiArray()
        msg.data = output_angle
        self.publisher.publish(msg)

    def safety_timer(self):
        empty_command = LegCommands()
        empty_command.bot_name = 'Quadruped'
        for leg in self.legs:
            leg_msg = getattr(empty_command, leg)
            if leg.startswith("front"):
                leg_msg.hip_roll = 0.0
                leg_msg.hip_pitch = 0.0
                leg_msg.knee_pitch = 0.0
            else:
                leg_msg.hip_pitch = 0.0
                leg_msg.knee_pitch = 0.0
        joint_commands = self.close_angles(empty_command)

        if time.time() - self.last_msg_time > self.timeout:
            init_data = Float64MultiArray()
            init_data.data = [joint_commands[name] for name in self.joint_order]
            self.publisher.publish(init_data)

def main(args=None):
    rclpy.init(args=args)
    node = GazeboLoopCloser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
