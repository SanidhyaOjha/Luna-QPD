#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import math
import time

class GazeboLoopClosurePublisher(Node):
    def __init__(self):
        super().__init__('gazebo_loop_closer_publisher')
        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/forward_position_controller/commands',
            10
        )
        self.control_angle_publisher = self.create_publisher(Float64MultiArray,'/control_angles',10)
        self.timer_ = self.create_timer(0.1, self.timer_callback)
        self.phase_offsets = {
            'FL': 0.0,
            'FR': math.pi,
            'RL': math.pi,
            'RR': 0.0,
        }
        self.start_time = time.time()
        self.base_suffixes = [
            "leg_joint",
            "femur_tibia_joint",
            "femur_outer_tibia_joint",
            "motor_connect_base_joint",
            "shoulder_disk_base_joint",
            "motor_extension_28mm_link_joint",
            "shoulder_disk_100mm_link_joint",
        ]
        self.front_extra_suffix = "hip_joint"
        self.leg_map = {
            "FL": "front_left",
            "FR": "front_right",
            "RL": "rear_left",
            "RR": "rear_right"
        }
        self.joint_order = []
        for leg in ["FL", "FR", "RL", "RR"]:
            prefix = self.leg_map[leg]
            self.joint_order += [
                f"{prefix}_{suffix}" for suffix in self.base_suffixes
            ]
            if leg in ["FL", "FR"]:
                self.joint_order.append(f"{prefix}_{self.front_extra_suffix}")

    def leg_gait(self, phase):
        t = time.time() - self.start_time
        freq = 1.0

        hip_amp = 0.6
        knee_amp = 0.8

        hip_base = 0.0
        knee_base = 0.8

        hip_angle = hip_base + hip_amp * math.sin(2 * math.pi * freq * t + phase)
        knee_angle = knee_base + knee_amp * math.sin(2 * math.pi * freq * t + phase)

        return hip_angle, knee_angle

    def timer_callback(self):
        joint_commands = {}
        control_commands = {}
        for leg, phase in self.phase_offsets.items():
            hip, knee = self.leg_gait(phase)
            knee -= (math.pi / 4)
            control_angle_sum = round(knee + hip, 2)
            prefix = self.leg_map[leg]
            control_commands[f"{prefix}_hip"] = hip
            control_commands[f"{prefix}_knee"] = knee

            joint_commands[f"{prefix}_leg_joint"] = -hip
            joint_commands[f"{prefix}_femur_tibia_joint"] = -control_angle_sum + 0.1
            joint_commands[f"{prefix}_femur_outer_tibia_joint"] = -control_angle_sum + 0.1
            joint_commands[f"{prefix}_motor_connect_base_joint"] = -knee - 0.78
            joint_commands[f"{prefix}_shoulder_disk_base_joint"] = -knee - 0.78
            joint_commands[f"{prefix}_motor_extension_28mm_link_joint"] = knee 
            joint_commands[f"{prefix}_shoulder_disk_100mm_link_joint"] = 0.57 #- control_angle_sum

            if leg in ["FL", "FR"]:
                joint_commands[f"{prefix}_hip_joint"] = 0.0

        self.control_angle_publisher.publish(Float64MultiArray(data=list(control_commands.values())))   
        output_angle = [joint_commands[name] for name in self.joint_order]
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
