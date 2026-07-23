#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for simulation, joystick control, odometry and rtabmap SLAM.'''

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    scene = LaunchConfiguration("scene").perform(context)
    scene_name = os.path.splitext(os.path.basename(scene))[0]

    # Resolved against the source tree (via env.sh's AARUKAL_WS), not the
    # install share dir - so a saved map survives a rebuild and shows up
    # right where it's checked into the package.
    maps_dir = os.path.join(os.environ["AARUKAL_WS"], "src", "aarukal_mapping", "maps")
    os.makedirs(maps_dir, exist_ok=True)

    load_map = LaunchConfiguration("load_map").perform(context)
    building = not load_map
    database_path = os.path.join(maps_dir, f"{scene_name if building else load_map}.db")

    odometry_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_odometry"), "launch", "bringup.launch.py"])
        ),
        launch_arguments={
            "scene": LaunchConfiguration("scene"),
            "run_ekf": "true",
            "run_panel": LaunchConfiguration("run_panel"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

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
            "delete_db_on_start": building,
            "Mem/IncrementalMemory": "true" if building else "false",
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

    return [odometry_bringup, rtabmap]


def generate_launch_description():
    scene = DeclareLaunchArgument(
        "scene",
        default_value="scene_with_industrial_warehouse.yaml",
        description="Filename under aarukal_gazebo/config/scenes, or an absolute path. "
                     "Also names the saved map when starting fresh: maps/<scene>.db.",
    )
    load_map = DeclareLaunchArgument(
        "load_map",
        default_value="",
        description="Name of a saved map under maps/<name>.db to load and localize "
                     "against, without modifying it. Leave empty (the default) to "
                     "start a fresh map named after the scene, overwriting any "
                     "existing one for that scene.",
    )
    run_panel = DeclareLaunchArgument(
        "run_panel",
        default_value="true",
        description="Set false for scripted cmd_vel sources - the panel's idle-zero "
                     "publish otherwise races the script's commands on /cmd_vel.",
    )
    headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Server only, no GUI client - for scripted/unattended runs.",
    )

    return LaunchDescription([scene, load_map, run_panel, headless, OpaqueFunction(function=_launch_setup)])
