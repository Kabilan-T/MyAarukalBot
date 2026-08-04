# Usage

## Getting Started

Source `aarukal_ws/env.sh` before running anything below — it sources ROS 2
cleanly and must be run from the workspace directory:

```bash
cd aarukal_ws
source env.sh
```

## Foundations

Static checks — no simulation, just the model and its kinematics.

### Model Viewer

```bash
ros2 launch aarukal_description display.launch.py
```

Starts `robot_state_publisher`, `joint_state_publisher_gui`, and RViz. RViz
shows the static model; a separate slider window lets you move each of the
18 joints by hand and see it update live.

![RViz with the robot model and the Joint State Publisher's per-joint sliders](snaps/01_model_viewer.png)

### Kinematics Check

```bash
ros2 launch aarukal_kinematics leg_movement_check.launch.py
```

Starts `robot_state_publisher`, `leg_movement_check`, and RViz. A PyQt5
window gives an X/Y/Z target per leg — set one and the leg either moves
there (green, reachable) or stays put (red, unreachable).

![The Leg Movement Check panel: per-leg X/Y/Z targets and reachability, next to the live model](snaps/02_leg_kinematics.png)

## Simulation & Locomotion

### Simulate in Gazebo

```bash
ros2 launch aarukal_gazebo sim.launch.py scene:=scene_with_industrial_warehouse.yaml
```

Args: `scene` (empty plane, random objects, or industrial warehouse),
`headless`. Spawns the robot in Gazebo, bridges its sensors and joints to
ROS, and brings up `ros2_control`. To also see the camera feed and point
cloud, run in a separate terminal (after the sim is up):

```bash
ros2 launch aarukal_gazebo rviz.launch.py
```

### Walk the Robot

```bash
ros2 launch aarukal_locomotion walk.launch.py
```

Args: `scene`, `run_panel` (default true), `headless`. Starts the
simulation plus `gait_engine` and, unless disabled, a "Locomotion" GUI
panel — a directional pad and a gait dropdown (tripod, wave, ripple,
idle_standing). Pressing a direction walks the robot in the selected gait.

![The Locomotion panel driving the robot in Gazebo: directional pad, gait selector, and commanded velocity](snaps/03_locomotion_control.png)

## Perception

### Odometry

```bash
ros2 launch aarukal_odometry bringup.launch.py
```

Args: `scene`, `run_ekf` (default true), `run_panel`, `headless`. The
combined entry point for this stage: simulation, gait engine, control
panel, and the full odometry stack (leg odometry, visual odometry, and the
EKF fusing them). If a simulation is already running elsewhere, start just
the odometry stack on top of it with:

```bash
ros2 launch aarukal_odometry odometry.launch.py
```

To view the result, run after bringup:

```bash
ros2 launch aarukal_odometry rviz.launch.py
```

Shows `/odometry/filtered` as a trail of pose arrows.

### Mapping

```bash
ros2 launch aarukal_mapping bringup.launch.py scene:=scene_with_industrial_warehouse.yaml
```

Includes the full odometry bringup and starts RTAB-Map. The `load_map`
argument controls the mode:

```bash
# build a fresh map
ros2 launch aarukal_mapping bringup.launch.py scene:=scene_with_industrial_warehouse.yaml

# localize against a saved map instead of building
ros2 launch aarukal_mapping bringup.launch.py load_map:=scene_with_industrial_warehouse
```

Walk the robot around (via the locomotion panel) while it's running to
build up the map. To view it, run after bringup:

```bash
ros2 launch aarukal_mapping rviz.launch.py
```

Shows the occupancy map, the accumulated point-cloud map, the odometry
trail, and RTAB-Map's pose graph, growing live as you walk.

## Autonomy

### Navigation

```bash
ros2 launch aarukal_navigation bringup.launch.py load_map:=scene_with_industrial_warehouse
```

Args: `scene`, `load_map`, `headless`. A standalone entry point: simulation,
`gait_engine` (no manual panel this time), the odometry stack, RTAB-Map in
localization-only mode against the saved map, and the full Nav2 stack.
Requires a map already built via Mapping, above. To view it and send goals,
run after bringup:

```bash
ros2 launch aarukal_navigation rviz.launch.py
```

Shows the global and local costmaps and the planned path, and adds the "2D
Goal Pose" tool — click a point and heading on the map and the robot plans
a path and walks there on its own.

![Gazebo (left) and RViz (right) during autonomous navigation: point cloud, costmap, and the planned path to a goal](snaps/04_autonomous_navigation.png)
