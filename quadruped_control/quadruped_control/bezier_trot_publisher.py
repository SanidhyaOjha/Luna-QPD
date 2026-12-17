#!/usr/bin/env python3
"""Bezier-curve trot for Luna in Gazebo.

Foot trajectories are generated in each leg's sagittal plane:
  * swing  : 12-control-point Bezier curve (lift-off -> apex -> touch-down)
  * stance : sinusoidal push-back with a small ground penetration depth
Diagonal pairs (FL+RR, FR+RL) are half a cycle apart.

Foot positions go through 2-link leg IK. The IK angles are applied as offsets
around the nominal standing pose, then mapped onto all 30 joints of the
closed-chain legs (same mapping as gazebo_control_publisher) and published to
/forward_position_controller/commands. The commanded actuator angles are also
published on /control_angles.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def bezier(points, s):
    """Evaluate a Bezier curve (list of (y, z) points) at s in [0, 1]."""
    n = len(points) - 1
    y = z = 0.0
    for i, (py, pz) in enumerate(points):
        b = math.comb(n, i) * (s ** i) * ((1 - s) ** (n - i))
        y += b * py
        z += b * pz
    return y, z


def swing_control_points(step_length, step_height):
    """12 control points, symmetric about the apex (normalised shape)."""
    L, H = step_length / 2.0, step_height
    shape = [
        (-1.0, 0.0), (-1.4, 0.0), (-1.5, 0.9), (-1.5, 0.9), (-1.5, 0.9),
        (0.0, 0.9), (0.0, 0.9), (0.0, 1.36),
        (1.5, 1.36), (1.5, 1.36), (1.4, 0.0), (1.0, 0.0),
    ]
    return [(L * y, H * z / 1.36) for y, z in shape]


class BezierTrotPublisher(Node):
    def __init__(self):
        super().__init__('bezier_trot_publisher')

        # Gait and geometry parameters (lengths in metres, time in seconds)
        self.declare_parameter('l1', 0.10)              # upper leg
        self.declare_parameter('l2', 0.10)              # lower leg
        self.declare_parameter('stand_height', 0.15)    # hip-to-foot, standing
        self.declare_parameter('step_length', 0.05)
        self.declare_parameter('step_height', 0.03)
        self.declare_parameter('penetration', 0.005)    # stance ground depth
        self.declare_parameter('period', 0.6)           # full gait cycle
        self.declare_parameter('swing_fraction', 0.5)
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('hip_nominal', 0.0)      # actuator angles at stand
        self.declare_parameter('knee_nominal', 0.8 - math.pi / 4)

        p = lambda name: self.get_parameter(name).value
        self.l1, self.l2 = p('l1'), p('l2')
        self.stand_height = p('stand_height')
        self.step_length, self.step_height = p('step_length'), p('step_height')
        self.penetration = p('penetration')
        self.period, self.swing_fraction = p('period'), p('swing_fraction')
        self.hip_nominal, self.knee_nominal = p('hip_nominal'), p('knee_nominal')

        self.swing_points = swing_control_points(self.step_length, self.step_height)
        self.hip0, self.knee0 = self.leg_ik(0.0, -self.stand_height)

        self.phase_offsets = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}
        self.leg_map = {'FL': 'front_left', 'FR': 'front_right',
                        'RL': 'rear_left', 'RR': 'rear_right'}
        base_suffixes = [
            'leg_joint', 'femur_tibia_joint', 'femur_outer_tibia_joint',
            'motor_connect_base_joint', 'shoulder_disk_base_joint',
            'motor_extension_28mm_link_joint', 'shoulder_disk_100mm_link_joint',
        ]
        self.joint_order = []
        for leg in ['FL', 'FR', 'RL', 'RR']:
            prefix = self.leg_map[leg]
            self.joint_order += [f'{prefix}_{s}' for s in base_suffixes]
            if leg in ['FL', 'FR']:
                self.joint_order.append(f'{prefix}_hip_joint')

        self.cmd_pub = self.create_publisher(
            Float64MultiArray, '/forward_position_controller/commands', 10)
        self.angle_pub = self.create_publisher(Float64MultiArray, '/control_angles', 10)
        self.start = self.get_clock().now()
        self.timer = self.create_timer(1.0 / p('rate'), self.step)
        self.get_logger().info('Bezier trot started')

    def leg_ik(self, y, z):
        """2-link planar IK. y forward, z up (negative below hip). Knee-back solution."""
        d = (y * y + z * z - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        d = max(-1.0, min(1.0, d))
        knee = math.atan2(-math.sqrt(1 - d * d), d)
        hip = math.atan2(z, y) - math.atan2(self.l2 * math.sin(knee),
                                            self.l1 + self.l2 * math.cos(knee))
        return hip, knee

    def foot_position(self, phase):
        """Foot (y, z) relative to the hip for a leg phase in [0, 1)."""
        if phase < self.swing_fraction:
            s = phase / self.swing_fraction
            y, dz = bezier(self.swing_points, s)
        else:
            s = (phase - self.swing_fraction) / (1.0 - self.swing_fraction)
            y = self.step_length / 2.0 * (1.0 - 2.0 * s)
            dz = -self.penetration * math.sin(math.pi * s)
        return y, -self.stand_height + dz

    def step(self):
        t = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        cycle = (t / self.period) % 1.0
        joints, angles = {}, []
        for leg, offset in self.phase_offsets.items():
            y, z = self.foot_position((cycle + offset) % 1.0)
            hip_ik, knee_ik = self.leg_ik(y, z)
            hip = self.hip_nominal + (hip_ik - self.hip0)
            knee = self.knee_nominal + (knee_ik - self.knee0)
            angles += [hip, knee]

            prefix = self.leg_map[leg]
            closure = hip + knee
            joints[f'{prefix}_leg_joint'] = -hip
            joints[f'{prefix}_femur_tibia_joint'] = -closure + 0.1
            joints[f'{prefix}_femur_outer_tibia_joint'] = -closure + 0.1
            joints[f'{prefix}_motor_connect_base_joint'] = -knee - 0.78
            joints[f'{prefix}_shoulder_disk_base_joint'] = -knee - 0.78
            joints[f'{prefix}_motor_extension_28mm_link_joint'] = knee
            joints[f'{prefix}_shoulder_disk_100mm_link_joint'] = 0.57
            if leg in ['FL', 'FR']:
                joints[f'{prefix}_hip_joint'] = 0.0

        self.angle_pub.publish(Float64MultiArray(data=angles))
        self.cmd_pub.publish(Float64MultiArray(data=[joints[n] for n in self.joint_order]))


def main(args=None):
    rclpy.init(args=args)
    node = BezierTrotPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
