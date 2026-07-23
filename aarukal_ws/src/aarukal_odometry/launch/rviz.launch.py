#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script to view the EKF-fused odometry from a running bringup.'''

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Only views - run bringup.launch.py first, in another terminal.
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("aarukal_odometry"), "rviz", "odometry.rviz"]
    )

    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
        ),
    ])
