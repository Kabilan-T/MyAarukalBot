# MyAarukalBot

MyAarukalBot is a hexapod robot; the name derives from the Tamil word
"aarukal," meaning six legs. The project involves developing a complete
navigation stack for the robot in simulation, covering kinematics,
locomotion, odometry, mapping and localization, and autonomous navigation. It
also serves as a testbed for integrating these components together and,
eventually, for incorporating learning-based methods.

Design details (why the pieces were chosen, how they connect) are in
[docs/01_DESIGN.md](docs/01_DESIGN.md); instructions for running each stage are
in [docs/02_USAGE.md](docs/02_USAGE.md).

## Platform Overview

- Physically, MyAarukalBot is a six-legged hexapod with 18 revolute joints
  (three per leg: coxa, femur, and tibia), fitted with an IMU, an Intel
  RealSense D435i RGB-D camera, and force/torque sensors on all six feet; it
  is simulated in Gazebo and driven through ros2_control.

![MyAarukalBot's model: six legs, eighteen joints, RGB-D camera up front](docs/snaps/robot_model.png)

- Locomotion is handled by a custom gait engine supporting tripod, wave, and
  ripple gaits, paired with a GUI control panel for manually commanding and
  testing each gait.
- State estimation combines leg-kinematic odometry with visual odometry,
  fused through a custom-built extended Kalman filter to produce the robot's
  estimated pose and velocity.
- Mapping and navigation are handled by RTAB-Map, which builds and localizes
  against RGB-D SLAM maps, and Nav2, which plans and executes paths using
  those maps.

![Gazebo (left) and RViz (right) during autonomous navigation: point cloud, costmap, and the planned path to a goal](docs/snaps/04_autonomous_navigation.png)

---

##### Credits

- Robot description mesh: [PhantomX](https://github.com/HumaRobotics/phantomx_description) by HumaRobotics
- Camera mesh: [Intel RealSense D435i](https://github.com/m-tartari/realsense_gazebo_description)
- Coding assistant: [Claude Code](https://claude.com/claude-code)
