# Luna-QPD: 10-DoF Quadruped with a ROS 2 Digital Twin

> **JRD301: Mini Project in Robotics, IIT Delhi (2026)**, under **Prof. Shubhendu Bhasin**.
> Part of a digital-twin project: model an in-house robot accurately enough that locomotion and control algorithms can be developed in simulation before they run on the physical robot.

<p align="center">
  <img src="docs/media/luna_2.jpg" width="48%" alt="Luna quadruped, assembled">
  <img src="docs/media/luna_rviz.png" width="30%" alt="Luna digital twin in RViz">
</p>

Luna is a small 3D-printed quadruped. Each leg is a **closed-chain linkage** driven by servos: 10 actuators in total (hip and knee pitch on all four legs, plus hip roll on the front legs). This repository contains its ROS 2 digital twin (URDF/xacro, Gazebo, `ros2_control`) and the gait and inverse-kinematics code. It also includes the Raspberry Pi scripts that run the same gait on the real robot.

---

## Contents

- [Highlights](#highlights)
- [Robot](#robot)
- [Repository layout](#repository-layout)
- [Building](#building)
- [Running](#running)
- [Results and lessons](#results-and-lessons)
- [Team](#team)

---

## Highlights

- **Digital twin of a closed-chain leg.** URDF/xacro model with 30 joints under `ros2_control`, with mass, inertia and offsets tuned to match the real robot.
- **Loop-closure node.** URDF can only describe trees, so the passive links of each leg's linkage are modelled as joints and driven by `gazebo_loop_closure`. That node maps the 10 actuated angles (`hip_pitch`, `knee_pitch` and, on the front legs, `hip_roll`) onto all 30 joints, which keeps the linkage closed in simulation.
- **Leg IK and trot gait.** Closed-form 2-link leg IK with per-leg calibration offsets (`test_codes/ik.py`, `ind_ik.py`). The trot moves diagonal pairs together (FL + RR, then FR + RL). A periodic hip/knee gait runs in Gazebo, and a foot-space trot with a cosine stance and an elliptical swing is in `test_codes/gait.py`.
- **Sim → hardware.** The same gait runs on the robot from a Raspberry Pi, which drives the servos through a PCA9685 PWM board over I²C at 50 Hz (`quadruped_hardware/`).

<p align="center">
  <img src="docs/media/luna_walking_test.gif" width="45%" alt="Hardware gait test">
</p>

---

## Robot

| | |
|---|---|
| Structure | 4 legs, mostly 3D-printed, closed-chain (parallel-link) knee drive |
| Actuation | 10 servos: hip pitch + knee pitch × 4 legs, hip roll × 2 (front legs) |
| Compute | Raspberry Pi |
| Servo driver | PCA9685 16-channel PWM, I²C, 50 Hz |
| Software | Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress, `ros2_control` / `gz_ros2_control`, Python |

<p align="center">
  <img src="docs/media/luna_1.jpg" width="32%" alt="Luna, front view">
  <img src="docs/media/luna_3.jpg" width="32%" alt="Luna, side view">
</p>

---

## Repository layout

The repository root is a ROS 2 workspace `src/` folder.

| Path | Contents |
|---|---|
| `quadruped_description/` | URDF/xacro (`quadruped.xacro`, `quadruped_ros2_control.xacro`, Gazebo plugins), `ros2_control.yaml`, RViz configs, `display.launch.xml` |
| `quadruped_control/` | Python nodes: `gazebo_control_publisher` (gait), `gazebo_loop_closure`, `control_angles_publisher`, `rviz_gait_controller`, `rviz_joint_state_closer`, `gui_to_gazebo_mod`, `gazebo_joint_states_modifier` |
| `quadruped_interfaces/` | `LegCommands`, `FrontCommand` (hip roll + hip pitch + knee pitch), `RearCommand` (hip pitch + knee pitch) |
| `quadruped_bringup/` | `sim.launch.py`, `trot.launch.py`, `gazebo_joint_states_test.launch.xml` |
| `quadruped_hardware/` | Raspberry Pi + PCA9685 scripts: `servo_raspi_test.py` (servo check), `forward_test.py` (trot on hardware) |
| `test_codes/` | IK, gait and plotting prototypes |
| `docs/media/` | Photos, GIF and screenshots used in this README |

---

## Building

```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-control \
                 ros-humble-ros2-controllers ros-humble-xacro ros-humble-joint-state-publisher-gui
mkdir -p ~/quadruped_ws/src && cd ~/quadruped_ws/src
git clone https://github.com/Nitye/Luna-QPD.git
cd ~/quadruped_ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
```

Sourcing the workspace also sets the Gazebo plugin path for `gz_ros2_control` (through an environment hook in `quadruped_description`), so no manual exports are needed.

---

## Running

```bash
# Model only: RViz + joint sliders (passive links follow through the closure node)
ros2 launch quadruped_description display.launch.xml

# Gazebo + ros2_control + loop-closure node (send LegCommands on /control_angles)
ros2 launch quadruped_bringup sim.launch.py            # gui:=false for headless
ros2 run quadruped_control control_angles_publisher    # example joint-angle commands

# Gazebo + ros2_control + trot gait + RViz
ros2 launch quadruped_bringup trot.launch.py           # gui:=false for headless
```

`trot.launch.py` also starts a standalone `ros2_control_node` that exits on startup. Gazebo's own controller manager (`gz_ros2_control`) runs the robot, and `joint_state_broadcaster` and `forward_position_controller` both come up active.

**On the robot** (Raspberry Pi with `adafruit-circuitpython-pca9685`):

```bash
python3 quadruped_hardware/servo_raspi_test.py   # check servo channels and range
python3 quadruped_hardware/forward_test.py       # trot
```

---

## Results and lessons

The gait walks in simulation. On hardware the robot stepped but did not walk steadily: friction and actuator effects that the model does not capture were enough to unsettle a hand-designed, open-loop gait with no force sensing. The natural next step is a controller that can adapt, for example a learned policy trained with domain randomisation in this digital twin, rather than a more detailed model.

---

## Team

- Nitye Gupta ([@Nitye](https://github.com/Nitye))
- Sanidhya Ojha ([@SanidhyaOjha](https://github.com/SanidhyaOjha))
- Manashvi Garg ([@Manashvi1205](https://github.com/Manashvi1205))

Forked from [SanidhyaOjha/Luna-QPD](https://github.com/SanidhyaOjha/Luna-QPD).
