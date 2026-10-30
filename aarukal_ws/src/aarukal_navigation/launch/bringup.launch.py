#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for Nav2 path planning and goal navigation on a saved map.

Standalone: brings up sim, gait engine, odometry and localization-only
rtabmap directly, rather than through aarukal_mapping's bringup (which also
carries build-a-fresh-map and joystick-panel branches this stage never uses).
'''

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    load_map = LaunchConfiguration("load_map").perform(context)
    maps_dir = os.path.join(os.environ["AARUKAL_WS"], "src", "aarukal_mapping", "maps")
    database_path = os.path.join(maps_dir, f"{load_map}.db")

    rtabmap = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        parameters=[{
            "frame_id": "base_link",
            "subscribe_depth": True,
            "approx_sync": True,
            "use_sim_time": True,
            "database_path": database_path,
            "delete_db_on_start": False,
            "Mem/IncrementalMemory": "false",
        }],
        remappings=[
            ("rgb/image", "/camera/image"),
            ("depth/image", "/camera/depth_image"),
            ("rgb/camera_info", "/camera/camera_info"),
            ("odom", "/odometry/filtered"),
            ("map", "/rtabmap/map"),
            ("cloud_map", "/rtabmap/cloud_map"),
            ("mapGraph", "/rtabmap/mapGraph"),
        ],
    )

    return [rtabmap]


def generate_launch_description():
    scene = DeclareLaunchArgument(
        "scene",
        default_value="scene_with_industrial_warehouse.yaml",
        description="Filename under aarukal_gazebo/config/scenes, or an absolute path. "
                     "Should match the world the loaded map was built in.",
    )
    load_map = DeclareLaunchArgument(
        "load_map",
        default_value="scene_with_industrial_warehouse",
        description="Name of a saved map under aarukal_mapping/maps/<name>.db to "
                     "localize against - see aarukal_mapping for how to build one.",
    )
    policy = DeclareLaunchArgument(
        "policy",
        default_value="trained_model_wave_gait_2026-12-27_15-24",
        description="Trained model that takes over once a joint is broken and its leg is lifted. "
                     "policy:=none uses the plain gait instead.",
    )
    headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Server only, no GUI client - for scripted/unattended runs.",
    )

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_gazebo"), "launch", "sim.launch.py"])
        ),
        launch_arguments={
            "scene": LaunchConfiguration("scene"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    odometry = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_odometry"), "launch", "odometry.launch.py"])
        ),
        launch_arguments={"run_ekf": "true"}.items(),
    )

    five_leg_walk = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_fault_tolerance"), "launch", "five_leg_walk.launch.py"])
        ),
        launch_arguments={"policy": LaunchConfiguration("policy")}.items(),
    )

    nav2_params = PathJoinSubstitution(
        [FindPackageShare("aarukal_navigation"), "config", "nav2_params.yaml"]
    )

    lifecycle_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]

    return LaunchDescription([
        scene, load_map, policy, headless,
        sim,
        Node(
            package="aarukal_fault_tolerance",
            executable="joint_status",
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="aarukal_locomotion",
            executable="gait_engine",
            parameters=[{"use_sim_time": True}],
        ),
        five_leg_walk,
        odometry,
        OpaqueFunction(function=_launch_setup),
        Node(
            package="nav2_controller",
            executable="controller_server",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "node_names": lifecycle_nodes,
            }],
        ),
    ])
