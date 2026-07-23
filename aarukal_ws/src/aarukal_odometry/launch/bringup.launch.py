#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for walking plus odometry, defaulting to the warehouse world.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    scene = DeclareLaunchArgument(
        "scene",
        default_value="scene_with_industrial_warehouse.yaml",
        description="Filename under aarukal_gazebo/config/scenes, or an absolute path.",
    )
    run_ekf = DeclareLaunchArgument(
        "run_ekf",
        default_value="true",
        description="Set false to record raw/derived odometry sources without fusing them.",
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

    walk = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_locomotion"), "launch", "walk.launch.py"])
        ),
        launch_arguments={
            "scene": LaunchConfiguration("scene"),
            "run_panel": LaunchConfiguration("run_panel"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    odometry = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_odometry"), "launch", "odometry.launch.py"])
        ),
        launch_arguments={"run_ekf": LaunchConfiguration("run_ekf")}.items(),
    )

    return LaunchDescription([scene, run_ekf, run_panel, headless, walk, odometry])
