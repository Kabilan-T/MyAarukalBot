#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script to bring up simulation, gait engine and control panel.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_gazebo"), "launch", "sim.launch.py"])
        ),
        launch_arguments={
            "fix_base": "false",
            "spawn_z": "0.25",
            "scene": LaunchConfiguration("scene"),
        }.items(),
    )

    return LaunchDescription(
        [
            scene,
            sim,
            Node(package="aarukal_locomotion", executable="gait_engine"),
            Node(package="aarukal_locomotion", executable="locomotion_panel"),
        ]
    )
