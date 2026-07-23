#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Launch script for leg, visual and IMU odometry fused through lite_ekf.'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    run_ekf = DeclareLaunchArgument(
        "run_ekf",
        default_value="true",
        description="Set false to record raw/derived odometry sources without fusing them.",
    )

    return LaunchDescription([
        run_ekf,
        Node(package="aarukal_odometry", executable="leg_odometry_node"),
        Node(
            package="rtabmap_odom",
            executable="rgbd_odometry",
            name="rgbd_odometry",
            parameters=[{
                "frame_id": "base_link",
                "odom_frame_id": "odom",
                "publish_tf": False,
                "approx_sync": True,
            }],
            remappings=[
                ("rgb/image", "/camera/image"),
                ("depth/image", "/camera/depth_image"),
                ("rgb/camera_info", "/camera/camera_info"),
                ("odom", "/odometry/visual"),
            ],
        ),
        Node(
            package="aarukal_odometry",
            executable="lite_ekf_node",
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("run_ekf")),
        ),
    ])
