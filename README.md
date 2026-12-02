# MyAarukalBot

MyAarukalBot is a hexapod robot; the name derives from the Tamil word
"aarukal," meaning six legs. The project involves developing a complete
navigation stack for the robot in simulation, covering kinematics,
locomotion, odometry, mapping and localization, and autonomous navigation. A
policy trained in MuJoCo then keeps it walking when one or two of its joints
break.

## Documentation

| | |
|---|---|
| [Overview](docs/01_OVERVIEW.md) | Purpose, abilities, and what is in the repository |
| [Usage](docs/02_USAGE.md) | Setup, and how to run each part |
| [Architecture](docs/03_ARCHITECTURE.md) | Nodes, launch files, packages and design decisions |
| [Learning](docs/04_LEARNING.md) | How the policy is trained, and its results |

## Platform Overview

- Physically, MyAarukalBot is a six-legged hexapod with 18 revolute joints
  (three per leg: coxa, femur, and tibia), fitted with an IMU, an Intel
  RealSense D435i RGB-D camera, and force/torque sensors on all six feet; it
  is simulated in Gazebo and driven through ros2_control.

![MyAarukalBot's model: six legs, eighteen joints, RGB-D camera up front](docs/images/robot_model.png)

- Locomotion is handled by a custom gait engine supporting tripod, wave, and
  ripple gaits, paired with a GUI control panel for manually commanding and
  testing each gait.
- State estimation combines leg-kinematic odometry with visual odometry,
  fused through a custom-built extended Kalman filter to produce the robot's
  estimated pose and velocity.

## Navigation

RTAB-Map builds a map with the RGB-D camera and finds the robot's position in it.
Nav2 then plans a path to the goal and walks the robot there.

![Gazebo (left) and RViz (right) during autonomous navigation: point cloud, costmap, and the planned path to a goal](docs/images/032_autonomous_navigation.png)

Read more in [Usage](docs/02_USAGE.md#navigation) and
[Architecture](docs/03_ARCHITECTURE.md).

## Learning

When a joint breaks, the robot lifts the faulty leg and keeps walking with the
others. A policy trained with reinforcement learning in MuJoCo helps it stay
level and on course, with up to one broken leg on each side.

![Three walks next to each other: the healthy robot, the robot with two broken joints and no model, and the same with the trained model](docs/images/064_walk_femur_rm_coxa_lr.gif)

*Healthy robot, two broken joints without the policy, and the same with it.*

Read more in [Learning](docs/04_LEARNING.md).

---

##### Credits

- Robot description mesh: [PhantomX](https://github.com/HumaRobotics/phantomx_description) by HumaRobotics
- Camera mesh: [Intel RealSense D435i](https://github.com/m-tartari/realsense_gazebo_description)
- Coding assistant: [Claude Code](https://claude.com/claude-code)
