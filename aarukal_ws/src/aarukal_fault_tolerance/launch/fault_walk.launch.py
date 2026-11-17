#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for walking with one or two faulty legs. Run next to walk.launch.py or the navigation bringup, not together with five_leg_walk.launch.py.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    policy = DeclareLaunchArgument(
        "policy",
        default_value="learned_wave_gait_leg_fault",
        description="Name of a trained policy under policies/, or none for the plain slow wave gait.",
    )
    return LaunchDescription([
        policy,
        Node(
            package="aarukal_fault_tolerance",
            executable="fault_walk",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "policy": ParameterValue(LaunchConfiguration("policy"), value_type=str),
            }],
        ),
    ])
