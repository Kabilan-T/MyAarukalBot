#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for walking on five legs. Run next to walk.launch.py or the navigation bringup.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    policy = DeclareLaunchArgument(
        "policy",
        default_value="none",
        description="Name of a trained policy under policies/, or none for the plain wave gait.",
    )
    return LaunchDescription([
        policy,
        Node(
            package="aarukal_fault_tolerance",
            executable="five_leg_walk",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "policy": ParameterValue(LaunchConfiguration("policy"), value_type=str),
            }],
        ),
    ])
