# Design

## Overview

The project is built up in stages, each one depending on the last: a robot
description (kinematic model, meshes, sensors), a kinematics library (leg
forward/inverse kinematics), a simulated robot in Gazebo, a locomotion layer
that turns a commanded velocity into leg motion, state estimation
(odometry), mapping and localization, and autonomous navigation on top of
all of it.

## Decisions

- **Depth Camera.** The robot carries a single RGB-D camera (an Intel
  RealSense D435i in simulation) rather than separate sensors for vision
  and ranging. Its output feeds two independent subsystems: the RGB and
  depth streams go directly into visual odometry, and the same streams,
  along with the derived point cloud, go into SLAM for mapping. Using one
  sensor for both keeps the two systems working from consistent data and
  avoids separate calibration between a camera and a distinct depth or
  lidar sensor.

- **Odometry.** The robot's pose and velocity estimate is produced by
  fusing three independent sources through a custom Extended Kalman Filter
  (`lite_ekf`), written from scratch after `robot_localization`'s stock EKF
  was found to diverge to NaN during validation. The first source is leg
  kinematics: joint positions and per-foot force/torque readings determine
  which feet are planted, forward kinematics computes each planted foot's
  position in the body frame, and the change in that position between
  cycles, corrected for the body's rotation from the IMU, gives a per-leg
  body-velocity estimate; estimates across legs are outlier-rejected
  against the per-axis median and averaged. The second source is visual
  odometry, computed by RTAB-Map's own odometry module (`rtabmap_odom`, the
  `rgbd_odometry` node) directly from the camera stream. The third source
  is the IMU, contributing orientation only — raw accelerometer
  integration was tried and also diverged, so it isn't used. The filter's
  state is nine-dimensional (position, orientation, body velocity); it
  publishes the fused estimate on `/odometry/filtered` and broadcasts the
  `odom` → `base_link` transform.

- **SLAM.** Mapping is handled by RTAB-Map (`rtabmap_slam`), which
  subscribes to the camera's RGB image, depth image, and camera info, and
  to the fused odometry (`/odometry/filtered`), and maintains a map in an
  on-disk database. It publishes an occupancy grid (`/rtabmap/map`), a 3D
  point-cloud map (`/rtabmap/cloud_map`), and a pose graph
  (`/rtabmap/mapGraph`). It runs in two modes:
  - Mapping mode (`aarukal_mapping`): incremental memory enabled, any
    existing database for the scene deleted at startup, a new map built
    from scratch.
  - Localization-only mode (`aarukal_navigation`): incremental memory
    disabled, localizing against a previously saved database without
    modifying it.

  Because RTAB-Map supplies both the map and the robot's pose within it,
  the system runs no separate map server or AMCL.

- **Navigation.** Autonomous navigation is handled by Nav2, coordinated by
  `bt_navigator` through a behavior tree, accepting goals on `/goal_pose`.
  The global costmap's static layer comes directly from RTAB-Map's map
  (`/rtabmap/map`); the local costmap's obstacle layer comes from the
  aligned depth point cloud (`/camera/point_cloud/aligned`), in a rolling
  4x4 metre window around the robot. Global planning is done by
  `planner_server` using NavFn (Dijkstra/A* over the global costmap),
  published on `/plan`. Local control is done by `controller_server` using
  DWB, which tracks the plan against the local costmap and outputs
  velocity on `/cmd_vel`; DWB is configured to allow lateral velocity,
  matching the gait's ability to strafe sideways. `behavior_server`
  provides recovery behaviors — spin, back up, wait — if the robot gets
  stuck. The `/cmd_vel` output is the same topic `gait_engine` consumes
  during manual control, so autonomous navigation and manual driving are
  interchangeable at that boundary.

## Architecture

```mermaid
---
config:
  layout: elk
---
flowchart TB
    DESC["aarukal_description - Model"]

    subgraph SIM["aarukal_gazebo - Simulation"]
        direction TB
        JOINTS[Simulated Joints]
        IMU[IMU]
        CAM[RGB-D Camera]
        FEET[Foot Force/Torque x6]
        GT[ground_truth/odom]
        JS[joint_state_broadcaster]
        ALIGN[align_camera_point_cloud]
        LEGCTRL[leg_controller]
    end

    
    subgraph LOC["aarukal_locomotion - Locomotion"]
        direction TB
        PANEL[locomotion_panel]
        GAIT[gait_engine]
    end

    VALID[Validation only]

    subgraph ODOM["aarukal_odometry - Odometry"]
        direction TB
        LEGODOM[leg_odometry_node]
        VO[rgbd_odometry]
        EKF[lite_ekf_node]
    end

    subgraph NAV["aarukal_navigation - Navigation"]
        direction TB
        RTABMAP[rtabmap]
        GCM[global_costmap]
        LCM[local_costmap]
        BT[bt_navigator]
        PLAN[planner_server]
        CTRL[controller_server]
    end



    GOAL[rviz: 2D Goal Pose]

    DESC -->|URDF, spawned as| SIM
    JOINTS --> JS
    JS -->|/joint_states| LEGODOM
    FEET -->|/foot_force_*| LEGODOM
    IMU -->|/imu/data| LEGODOM
    IMU -->|/imu/data| EKF
    CAM -->|image / depth / info| VO
    CAM -->|image / depth / info| RTABMAP
    CAM -->|/camera/points| ALIGN
    GT -.->|/ground_truth/odom| VALID

    LEGODOM -->|/odometry/leg_twist| EKF
    VO -->|/odometry/visual| EKF
    EKF -->|/odometry/filtered, TF odom to base_link| RTABMAP
    EKF -->|/odometry/filtered| BT

    RTABMAP -->|/rtabmap/map| GCM
    ALIGN -->|/camera/point_cloud/aligned| LCM

    GOAL -->|/goal_pose| BT
    BT --> PLAN
    PLAN -->|/plan| CTRL
    GCM --> CTRL
    LCM --> CTRL
    CTRL -->|/cmd_vel| GAIT
    PANEL -->|/cmd_vel| GAIT
    PANEL -->|/gait_engine/gait| GAIT
    GAIT -->|/leg_controller/commands| LEGCTRL
    LEGCTRL --> JOINTS
```

- `aarukal_description` only supplies the URDF that `aarukal_gazebo` spawns;
  sensor topics (IMU, camera, foot force/torque) are generated by Gazebo's
  plugins and bridged by `aarukal_gazebo`, not published by
  `aarukal_description` itself.
- `align_camera_point_cloud` corrects the simulator's point cloud frame ID
  to match the robot's TF tree, which the local costmap depends on to place
  obstacles correctly.
- The loop closes through `/cmd_vel`: `controller_server` (autonomous) and
  `locomotion_panel` (manual) both feed the same topic into `gait_engine`,
  so the two modes are interchangeable at that point.
- `/ground_truth/odom` is shown for completeness only — it validates the
  estimated odometry and isn't consumed by any other node.

## Packages

### aarukal_description

The robot's kinematic model: the URDF/xacro description, its meshes, and an
RViz configuration for viewing it. It defines a six-legged robot with 18
revolute joints — three per leg (coxa, femur, tibia), each limited to
±150° of travel — and models three sensor types: an IMU, an RGB-D camera
(tilted 15° downward), and a force/torque sensor at each of the six feet.
The `ros2_control` block gives every joint a position command interface and
position/velocity state interfaces, using the `gz_ros2_control/GazeboSimSystem`
hardware plugin. It contains no ROS nodes of its own.

- Launch: `display.launch.py` — `robot_state_publisher`, the
  `joint_state_publisher_gui`, and RViz. The joint state publisher opens a
  window with one slider per joint; moving a slider publishes the
  corresponding joint position and the robot moves accordingly in RViz —
  the most direct way to inspect the model and its joint ranges without any
  control code running.

A separate offline script, `scripts/compute_link_inertia.py`, computes each
link's inertia tensor from its mesh geometry and an assigned mass, for use
in the URDF. It is not a ROS node and is run manually.

### aarukal_kinematics

A pure-math library for one leg's kinematics, plus the frame transforms
needed to place a leg's local coordinates in the body frame.
`forward_kinematics` returns a foot position for given joint angles, in
closed form; `inverse_kinematics` solves for the joint angles that reach a
given foot position, or returns `None` if the target is unreachable. Its
node exists to validate this math interactively against the model.

- Node: `leg_movement_check` — a PyQt5 GUI with an X/Y/Z position control
  for each of the six legs. Changing a leg's target runs inverse
  kinematics for that leg and, if a solution exists, publishes the
  resulting joint angles on `/joint_states` and marks the leg reachable;
  if not, the leg is marked unreachable and its last valid position is
  left unchanged.
- Launch: `leg_movement_check.launch.py` — `robot_state_publisher`,
  `leg_movement_check`, and RViz together, so a leg's target can be set
  directly and the resulting motion, or refusal to move, observed on the
  model.

A separate offline script, `scripts/derive_leg_kinematics.py`, symbolically
re-derives the closed-form kinematics from the URDF's leg geometry and
verifies it against the library. It exists to regenerate the library's
constants if the leg geometry changes, and is not part of any launch file.

### aarukal_gazebo

Spawns the robot into Gazebo, bridges its simulated sensors and joints to
ROS topics, and configures `ros2_control`.

- Node: `align_camera_point_cloud` — the point cloud published by Gazebo's
  sensor bridge carries a frame ID that does not match any frame in the
  robot's TF tree, because Gazebo merges the camera's fixed joints into a
  single link. This node corrects the frame ID and republishes the cloud
  on `/camera/point_cloud/aligned`, which Nav2's local costmap depends on
  to place obstacles correctly.
- Config: `controllers.yaml` — defines the two `ros2_control` controllers
  used throughout the project: `joint_state_broadcaster` (stock, publishes
  `/joint_states`) and `leg_controller`, a stock
  `position_controllers/JointGroupPositionController` covering all 18
  joints. There is no custom `ros2_control` controller plugin anywhere in
  the project — locomotion is implemented entirely upstream, in
  `aarukal_locomotion`'s `gait_engine`, which publishes target positions to
  `leg_controller` directly.
- Launch: `sim.launch.py` — the core simulation entry point. Starts
  `robot_state_publisher`, bridges the simulated IMU, camera, foot
  force/torque sensors, clock, and ground-truth odometry to ROS topics,
  spawns the robot at a scene-defined pose, publishes the static
  transforms needed for the camera frame, starts
  `align_camera_point_cloud`, and spawns `joint_state_broadcaster` and
  `leg_controller`. The world is selected through the `scene` argument: an
  empty plane, a plane with random objects, or an industrial warehouse.
- Rviz: `rviz.launch.py` — view-only: RViz showing the aligned point
  cloud, and `rqt_image_view` showing the camera feed. Run after
  `sim.launch.py` is already running.

A manual test script, `scripts/send_leg_positions.py`, smoke-tests
`leg_controller` by sweeping one leg through a sine wave. It is not
installed as a ROS entry point and is run manually.

### aarukal_locomotion

Converts a commanded body velocity into leg motion, and provides the GUI
used to drive and test that conversion.

- Node: `gait_engine` — subscribes to a target body velocity on
  `/cmd_vel`, a gait selection on `/gait_engine/gait`, and a step height on
  `/gait_engine/step_height`. At each 50 Hz cycle it advances a phase
  counter, computes each leg's target foot position from the active gait's
  phase function, solves inverse kinematics, and publishes the resulting
  18 joint angles on `/leg_controller/commands`. Four gaits are
  implemented: tripod (alternating sets of three legs), wave (one leg
  swings at a time — the most stable and slowest), ripple (two legs swing
  at a time), and idle_standing (a fixed stance that ignores commanded
  velocity).
- Node: `locomotion_panel` — the GUI control panel used for manual
  locomotion testing. A directional pad (forward, backward, strafe,
  turn, stop) with adjustable step sizes, and a dropdown to select the
  active gait; publishes the commanded velocity on `/cmd_vel` continuously
  at 20 Hz, and the selected gait on `/gait_engine/gait` when it changes.
- Launch: `walk.launch.py` — the simulation (`aarukal_gazebo/sim.launch.py`),
  `gait_engine`, and, unless disabled, `locomotion_panel`. As noted under
  Architecture, `/cmd_vel` reaches `gait_engine` from either
  `locomotion_panel` or, during autonomous navigation, Nav2's
  `controller_server` — the two are interchangeable at that topic.

### aarukal_odometry

Implements the state estimation described under Decisions → Odometry:
leg-kinematic and visual odometry, fused by a custom Extended Kalman
Filter.

- Node: `leg_odometry_node` — computes a body velocity estimate from
  stance-leg kinematics and publishes it on `/odometry/leg_twist`, with a
  deliberately high covariance marking it as a fallback estimate rather
  than a primary one.
- Node: `lite_ekf_node`, backed by the standalone filter module
  `lite_ekf.py` — subscribes to `/odometry/leg_twist`, `/odometry/visual`
  (published separately by `rtabmap_odom`'s `rgbd_odometry` node), and
  `/imu/data`; publishes the fused estimate on `/odometry/filtered` and
  broadcasts the `odom` → `base_link` transform.
- Launch: `odometry.launch.py` — `leg_odometry_node`, `rgbd_odometry`
  (TF publishing disabled, since `lite_ekf_node` owns the transform), and,
  unless disabled, `lite_ekf_node`. Assumes the simulation is already
  running.
- Launch: `bringup.launch.py` — the combined entry point for this stage:
  `aarukal_locomotion/walk.launch.py` together with `odometry.launch.py`.
- Rviz: `rviz.launch.py` — view-only: `/odometry/filtered` as a trail of
  pose arrows. Run after `bringup.launch.py`.

### aarukal_mapping

Builds or reuses a SLAM map, using RTAB-Map as described under Decisions →
SLAM. It contains no custom nodes, only launch and RViz configuration
around `rtabmap_slam`. Saved map databases are checked into the repository
under `aarukal_mapping/maps/`.

- Launch: `bringup.launch.py` — includes
  `aarukal_odometry/bringup.launch.py` (simulation, gait engine, control
  panel, and the full odometry stack) and starts `rtabmap`. The `load_map`
  argument selects the mode: left empty, RTAB-Map builds a fresh map under
  the `scene` argument's name; set to an existing map's name, RTAB-Map
  loads and localizes against it without modifying it.
- Rviz: `rviz.launch.py` — view-only: the occupancy map, the accumulated
  point-cloud map, the odometry trail, and RTAB-Map's pose graph. Run
  after `bringup.launch.py`.

### aarukal_navigation

Provides autonomous navigation, using Nav2 as described under Decisions →
Navigation. Like `aarukal_mapping`, it contains no custom nodes, only
configuration and launch files around Nav2's own nodes and a
localization-only `rtabmap` instance.

- Config: `nav2_params.yaml` — configures `controller_server` (DWB),
  `planner_server` (NavFn), `behavior_server`, `bt_navigator`, and the
  global/local costmaps described under Decisions → Navigation.
- Launch: `bringup.launch.py` — a standalone entry point (it does not
  reuse `aarukal_mapping`'s bringup, to skip branches this stage does not
  need): the simulation, `gait_engine` without the manual control panel,
  the odometry stack, `rtabmap` in localization-only mode against a saved
  map, and the full Nav2 stack.
- Rviz: `rviz.launch.py` — view-only: the global and local costmaps, the
  planned path, the aligned point cloud, and the "2D Goal Pose" tool for
  sending navigation goals. Run after `bringup.launch.py`.
