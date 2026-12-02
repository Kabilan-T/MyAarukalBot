# Usage

How to install the project and run each part. What the nodes do is described
in [03_ARCHITECTURE.md](03_ARCHITECTURE.md), and which launch file starts what
is shown in its [launch file diagram](03_ARCHITECTURE.md#launch-files).

## Setup

Needs Ubuntu 24.04 with ROS 2 Jazzy. Install the dependencies and build the
workspace once:

```bash
cd aarukal_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

Then, in every new terminal, source `env.sh` before running anything below. It
leaves any conda or virtual environment and sources ROS 2 and the workspace:

```bash
cd aarukal_ws
source env.sh
```

## Simple Checks

Just the model and its kinematics, without a simulation.

### Model Viewer

```bash
ros2 launch aarukal_description display.launch.py
```

Starts `robot_state_publisher`, `joint_state_publisher_gui`, and RViz. RViz
shows the static model; a separate slider window lets you move each of the
18 joints by hand and see it update live.

![RViz with the robot model and the Joint State Publisher's per-joint sliders](images/010_model_viewer.png)

### Kinematics Check

```bash
ros2 launch aarukal_kinematics leg_movement_check.launch.py
```

Starts `robot_state_publisher`, `leg_movement_check`, and RViz. A PyQt5
window gives an X/Y/Z target per leg — set one and the leg either moves
there (green, reachable) or stays put (red, unreachable).

![The Leg Movement Check panel: per-leg X/Y/Z targets and reachability, next to the live model](images/020_leg_kinematics.png)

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
simulation, `joint_status`, `gait_engine` and, unless disabled, a "Locomotion" GUI
panel — a directional pad and a gait dropdown (tripod, wave, ripple,
idle_standing). Pressing a direction walks the robot in the selected gait.

![The Locomotion panel driving the robot in Gazebo: directional pad, gait selector, and commanded velocity](images/031_locomotion_control.png)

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

Args: `scene`, `load_map`, `policy`, `headless`. A standalone entry point:
simulation, `gait_engine` (no manual panel this time), `fault_walk`, the
odometry stack, RTAB-Map in
localization-only mode against the saved map, and the full Nav2 stack.
Requires a map already built via Mapping, above. To view it and send goals,
run after bringup:

```bash
ros2 launch aarukal_navigation rviz.launch.py
```

Shows the global and local costmaps and the planned path, and adds the "2D
Goal Pose" tool — click a point and heading on the map and the robot plans
a path and walks there on its own.

![Gazebo (left) and RViz (right) during autonomous navigation: point cloud, costmap, and the planned path to a goal](images/032_autonomous_navigation.png)

## Fault Tolerance

If one or more actuators fail, the robot should still reach its goal. For this
it has a learned policy that keeps it walking with a broken joint.

The node `fault_walk` runs this policy between the gait engine and the leg
controllers. As long as all joints work, it does nothing. When a joint fails:

1. The gait engine stops, and `fault_walk` takes over the legs.
2. The leg with the broken joint moves to a safe position, where it touches
   neither the ground nor the other legs.
3. The other legs balance the robot and keep it moving, more slowly than
   before. It follows the same velocity commands, so navigation carries on.

It can handle one broken joint on each side of the robot, so up to two in
total. How the policy was trained is described in
[04_LEARNING.md](04_LEARNING.md).

### Start the Robot

The navigation launch file already includes `fault_walk`:

```bash
ros2 launch aarukal_navigation bringup.launch.py load_map:=scene_with_industrial_warehouse
```

To drive with the locomotion panel instead, run these in two terminals:

```bash
ros2 launch aarukal_locomotion walk.launch.py
```

```bash
ros2 launch aarukal_fault_tolerance fault_walk.launch.py
```

Args: `policy` (default `learned_wave_gait_leg_fault`; `none` walks with a plain
slow gait instead). Both `bringup.launch.py` and `fault_walk.launch.py` take it.

### Break a Joint

The node `break_joint` simulates the fault. While the robot is running, name
the joint to break in another terminal:

```bash
ros2 run aarukal_fault_tolerance break_joint femur_rf
```

The joint freezes and ignores all commands. A second one can be broken on the
other side:

```bash
ros2 run aarukal_fault_tolerance break_joint femur_lm
```

A joint name is the joint plus the leg:

| Joint | Leg |
|---|---|
| `coxa`, `femur`, `tibia` | `rf`, `rm`, `rr` (right front, middle, rear) |
| | `lf`, `lm`, `lr` (left front, middle, rear) |

Add `--restore` to repair a joint. Once all joints are repaired, the robot walks
on six legs again:

```bash
ros2 run aarukal_fault_tolerance break_joint femur_rf --restore
```

Two examples in Gazebo, both walking forward on four legs:

| `femur_rf` and `femur_lm` broken | `coxa_rm` and `coxa_lf` broken |
|---|---|
| ![The robot walking in Gazebo with its right front and left middle leg lifted](images/051_fault_femur_rf_femur_lm.png) | ![The robot walking in Gazebo with its right middle and left front leg lifted](images/052_fault_coxa_rm_coxa_lf.png) |
| These legs can no longer be raised at the femur, but they can still fold in the tibia to lift the foot. | These legs can no longer swing sideways, but they can still be lifted. |

The robot walks towards the camera, so its right legs are on the left side of
the pictures.

## Learning

How the policy is trained and what it learns is described in
[04_LEARNING.md](04_LEARNING.md). This part only shows how to run it. Training
does not use ROS, so open a terminal without `env.sh` and set it up once:

```bash
cd learning
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### Train

```bash
python train/train.py
```

The results go to `runs/<name>/`. Use `--name` to choose the name and `--steps`
to change the length of the training (default 30 million).

### Dashboard

Training and evaluation are both followed in the browser. Start the dashboard in
a second terminal, also from `learning/`, and open <http://localhost:8080>:

```bash
python dashboard/serve.py --local
```

Without `--local`, other devices on the same network can open it too.

The **Train** tab shows how far a training is and how the reward, balance, tilt
and drift develop. The dashed lines are the same robot without the policy, and
the dotted line is the healthy robot. A second training can be picked to compare.

![The Train tab: progress of the training, reward per episode, balance, tilt and drift](images/061_dashboard_train.png)

### Evaluate

Evaluation is started from the **Eval** tab and needs `ffmpeg`. Choose a model
and a fault, then press *Evaluate this fault* (about 1.5 minutes) or *Evaluate
all faults* (about half an hour).

Each fault is walked by the healthy robot, by the robot without the policy, and
by the robot with it. The tab shows the three videos with their
numbers, and the averages over all faults at the top.

![The Eval tab: averages over all faults, the list of faults, and the three walks with their numbers](images/062_dashboard_eval.png)
