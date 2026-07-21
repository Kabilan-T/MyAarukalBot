"""Brings up simulation, gait engine and control panel - one command for everything.

    ros2 launch aarukal_locomotion walk.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("aarukal_gazebo"), "launch", "sim.launch.py"])
        ),
        launch_arguments={"fix_base": "false", "spawn_z": "0.25"}.items(),
    )

    return LaunchDescription(
        [
            sim,
            Node(package="aarukal_locomotion", executable="gait_engine"),
            Node(package="aarukal_locomotion", executable="locomotion_panel"),
        ]
    )
