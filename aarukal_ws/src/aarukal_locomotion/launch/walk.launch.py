#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script to bring up simulation, gait engine and control panel.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    scene = DeclareLaunchArgument(
        "scene",
        default_value="scene_with_random_objects.yaml",
        description="Filename under aarukal_gazebo/config/scenes, or an absolute path.",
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

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_gazebo"), "launch", "sim.launch.py"])
        ),
        launch_arguments={
            "fix_base": "false",
            "spawn_z": "0.25",
            "scene": LaunchConfiguration("scene"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    return LaunchDescription(
        [
            scene,
            run_panel,
            headless,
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
            Node(
                package="aarukal_locomotion",
                executable="locomotion_panel",
                condition=IfCondition(LaunchConfiguration("run_panel")),
            ),
        ]
    )
