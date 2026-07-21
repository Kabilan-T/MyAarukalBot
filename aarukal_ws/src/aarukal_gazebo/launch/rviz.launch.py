"""View live sensor data from a running simulation - depth point cloud in
RViz, colour image in rqt_image_view. Run spawn.launch.py first, in
another terminal; this only views, it doesn't spawn anything.

    ros2 launch aarukal_gazebo rviz.launch.py
"""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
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
