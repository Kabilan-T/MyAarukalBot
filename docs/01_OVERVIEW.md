# Overview

MyAarukalBot is a six-legged robot in simulation. "Aarukal" is Tamil for "six
legs". The project builds the whole software stack for such a robot, from the
leg kinematics up to autonomous navigation, and then teaches it to keep
walking when one or two of its joints break.

It serves two purposes: to learn how the parts of a robotics stack fit
together by building them, and to be a testbed for learning-based methods on
top of a classical system.

![MyAarukalBot's model: six legs, eighteen joints, RGB-D camera up front](images/robot_model.png)

## The robot

- Six legs with three joints each (coxa, femur, tibia), 18 in total.
- An IMU, an Intel RealSense D435i RGB-D camera, and a force/torque sensor at
  each foot.
- Simulated in Gazebo and driven through `ros2_control`. A second model in
  MuJoCo is used for training.

Legs are named by side and row: `rf`, `rm`, `rr` (right front, middle, rear)
and `lf`, `lm`, `lr` on the left.

## What it can do

| Ability | How |
|---|---|
| Walk in any direction | Own gait engine with tripod, wave and ripple gaits |
| Estimate its own motion | Leg and visual odometry and the IMU, fused by an own Kalman filter |
| Map a place and find itself in it | RTAB-Map with the RGB-D camera |
| Walk to a goal and avoid obstacles | Nav2 |
| Walk on with one or two broken joints | Lifts the faulty legs, then a slow gait improved by a learned policy |

## What is in the repository

| Folder | Content |
|---|---|
| `aarukal_ws/` | The ROS 2 workspace with one package for each part of the system |
| `learning/` | Training and evaluation of the policy in MuJoCo, independent of ROS |
| `docs/` | These documents, with diagrams and pictures in `images/` |

Built with ROS 2 Jazzy on Ubuntu 24.04, Gazebo, `ros2_control`, RTAB-Map, Nav2,
MuJoCo and Stable-Baselines3.

## Where to go next

- [02_USAGE.md](02_USAGE.md): install it and run each part.
- [03_ARCHITECTURE.md](03_ARCHITECTURE.md): the nodes, what each one does, and
  why it was built this way.
- [04_LEARNING.md](04_LEARNING.md): how the policy is trained, and how well it
  walks.
