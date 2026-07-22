#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script to view live sensor data from a running simulation.'''

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Only views - run sim.launch.py first, in another terminal, to spawn the robot.
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("aarukal_gazebo"), "rviz", "sensors.rviz"]
    )

    return LaunchDescription(
        [
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
            ),
            Node(
                package="rqt_image_view",
                executable="rqt_image_view",
                arguments=["/camera/image"],
            ),
        ]
    )
