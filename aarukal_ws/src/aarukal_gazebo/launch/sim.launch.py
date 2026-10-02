#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script to spawn aarukal_bot in Gazebo and bridge its sensors/joints to ROS.'''

import math
import os
import subprocess
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")  # one controller each, see controllers.yaml


def _resolve_scene_path(value):
    if os.path.isabs(value):
        return value
    return os.path.join(get_package_share_directory("aarukal_gazebo"), "config", "scenes", value)


def _write_gui_config(camera):
    """Optional camera: {position, orientation} -> a --gui-config file with that starting view.

    Keeps the world SDF untouched - gz-sim loads GUI layout from this file
    instead, same panels as its own default, just a different camera_pose.
    """
    p, o = camera["position"], camera["orientation"]
    camera_pose = (
        f"{p['x']} {p['y']} {p['z']} "
        f"{math.radians(o['roll'])} {math.radians(o['pitch'])} {math.radians(o['yaw'])}"
    )
    template_path = os.path.join(
        get_package_share_directory("aarukal_gazebo"), "config", "gui_template.config"
    )
    with open(template_path) as f:
        template = f.read()
    fd, path = tempfile.mkstemp(suffix=".config", prefix="aarukal_gui_")
    with os.fdopen(fd, "w") as f:
        f.write(template.format(camera_pose=camera_pose))
    return path


def _needs_sensor_plugins(world_path):
    """True if the world file never loads gz-sim-sensors-system itself.

    Worlds we authored (empty_plane, plane_with_random_objects) declare their
    own system plugins inline. Sourced worlds (e.g. the Fuel warehouse) often
    don't, since the default server config only loads Physics/UserCommands/
    SceneBroadcaster - camera/IMU/contact stay silent without this.
    """
    with open(world_path) as f:
        return "gz-sim-sensors-system" not in f.read()


def _force_cleanup(world):
    """gz sim runs behind a shell -> ruby -> C++ binary chain that then forks
    its own server/gui subprocesses - a few layers deeper than launch's own
    process-group shutdown reliably reaches, especially if it's still busy
    when asked to stop. This is a guaranteed last step run on any shutdown
    (Ctrl+C included) that reaps whatever's left of *this* launch's own gz
    sim tree, scoped by the world path so a second, unrelated gz sim run
    elsewhere isn't touched.
    """
    def _on_shutdown(event, context):
        for pattern in (world, "gz sim server", "gz sim gui"):
            subprocess.run(["pkill", "-9", "-f", pattern], check=False)
    return _on_shutdown


def _launch_setup(context, *args, **kwargs):
    scene_path = _resolve_scene_path(LaunchConfiguration("scene").perform(context))
    with open(scene_path) as f:
        config = yaml.safe_load(f)

    robot = config["robot"]
    world_pkg, world_path = config["world"]["package"], config["world"]["path"]
    robot_pkg_share = get_package_share_directory(robot["package"])
    world = os.path.join(get_package_share_directory(world_pkg), world_path)

    model = os.path.join(robot_pkg_share, robot["path"])
    controllers_config = os.path.join(
        get_package_share_directory("aarukal_gazebo"), "config", "controllers.yaml"
    )
    robot_description = subprocess.run(
        ["xacro", model, f"controllers_config:={controllers_config}"],
        capture_output=True, text=True, check=True,
    ).stdout

    # SDF mesh URIs resolve against GZ_SIM_RESOURCE_PATH, not the ROS package path.
    resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.dirname(robot_pkg_share) + os.pathsep
        + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
    )

    env_actions = [resource_path]
    if _needs_sensor_plugins(world):
        env_actions.append(SetEnvironmentVariable(
            "GZ_SIM_SERVER_CONFIG_PATH",
            os.path.join(get_package_share_directory("aarukal_gazebo"), "config", "server_config.xml"),
        ))

    headless = LaunchConfiguration("headless").perform(context) == "true"
    gz_args = f"{world} -r"
    if headless:
        gz_args += " -s"
    elif "camera" in config:
        gz_args += f" --gui-config {_write_gui_config(config['camera'])}"

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    position = robot["spawn"]["position"]
    orientation = robot["spawn"]["orientation"]

    return [
        *env_actions,
        gz_sim,
        RegisterEventHandler(OnShutdown(on_shutdown=_force_cleanup(world))),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
                "/foot_force_rf@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/foot_force_rm@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/foot_force_rr@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/foot_force_lf@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/foot_force_lm@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/foot_force_lr@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
                "/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            ],
            remappings=[("/imu", "/imu/data")],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-topic", "robot_description",
                "-name", "aarukal_bot",
                "-x", str(position["x"]), "-y", str(position["y"]), "-z", str(position["z"]),
                "-R", str(math.radians(orientation["roll"])),
                "-P", str(math.radians(orientation["pitch"])),
                "-Y", str(math.radians(orientation["yaw"])),
            ],
        ),
        # Gazebo merges the fixed-joint chain into one link, so the
        # camera's frame_id isn't camera_link. Bridge the two names.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=[
                "--frame-id", "camera_link",
                "--child-frame-id", "aarukal_bot/base_link/camera",
            ],
        ),
        # REP-103 (x-forward, z-up) -> optical (z-forward, x-right, y-down); correct for the image topics, not for /camera/points (see align_camera_point_cloud.py).
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=[
                "--roll", str(-math.pi / 2), "--yaw", str(-math.pi / 2),
                "--frame-id", "aarukal_bot/base_link/camera",
                "--child-frame-id", "aarukal_bot/base_link/camera_optical",
            ],
        ),
        # Republishes /camera/points as /camera/point_cloud/aligned, relabeled to the camera_link frame.
        Node(package="aarukal_gazebo", executable="align_camera_point_cloud"),
        # controller_manager lives inside Gazebo's process (loaded by the
        # gz_ros2_control plugin); spawner just waits for its services.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[f"leg_{leg}_controller" for leg in LEGS] + ["--activate-as-group"],
        ),
    ]


def generate_launch_description():
    scene = DeclareLaunchArgument(
        "scene",
        default_value="scene_with_empty_plane.yaml",
        description="Filename under aarukal_gazebo/config/scenes, or an absolute path.",
    )
    headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Server only, no GUI client - for scripted/unattended runs where "
                     "nothing is watching the window (also sidesteps the GUI process "
                     "sometimes not exiting cleanly on shutdown).",
    )
    return LaunchDescription([scene, headless, OpaqueFunction(function=_launch_setup)])
