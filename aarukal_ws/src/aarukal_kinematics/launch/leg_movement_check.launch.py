"""Type a body-frame target per leg; watch it in RViz.

    ros2 launch aarukal_kinematics leg_movement_check.launch.py
"""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_pkg = FindPackageShare("aarukal_description")
    model = PathJoinSubstitution([description_pkg, "urdf", "aarukal_bot.urdf.xacro"])
    rviz_config = PathJoinSubstitution([description_pkg, "rviz", "aarukal_bot.rviz"])
    robot_description = ParameterValue(Command(["xacro ", model]), value_type=str)

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="aarukal_kinematics",
                executable="leg_movement_check",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
            ),
        ]
    )
