"""Spawn aarukal_bot into Gazebo, base welded to the world - no controller
exists yet to hold a pose otherwise. Stage-3 checkpoint before sensors.

    ros2 launch aarukal_gazebo spawn.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_pkg = FindPackageShare("aarukal_description")
    model = PathJoinSubstitution([description_pkg, "urdf", "aarukal_bot.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", model, " fix_base:=true"]), value_type=str
    )

    # aarukal_bot.urdf.xacro's mesh URIs (package://aarukal_description/meshes/...)
    # become model://aarukal_description/... when converted to SDF for spawning.
    # Gazebo only resolves that against GZ_SIM_RESOURCE_PATH, not the ROS package path.
    share_parent = os.path.dirname(get_package_share_directory("aarukal_description"))
    resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        [share_parent, os.pathsep, EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")],
    )

    world = PathJoinSubstitution(
        [FindPackageShare("aarukal_gazebo"), "worlds", "aarukal_world_objects.sdf"]
    )

    # Contact sensors ignore any <topic> override and always publish on
    # gz-sim's own auto-generated scoped name - confirmed empirically.
    legs = ("rf", "rm", "rr", "lf", "lm", "lr")

    def gz_contact_topic(leg):
        return (
            f"/world/aarukal_world/model/aarukal_bot/link/tibia_{leg}"
            f"/sensor/foot_contact_{leg}/contact"
        )

    contact_bridge_args = [
        f"{gz_contact_topic(leg)}@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts" for leg in legs
    ]
    contact_remappings = [(gz_contact_topic(leg), f"/foot_force/{leg}") for leg in legs]
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": [world, " -r"]}.items(),
    )

    return LaunchDescription(
        [
            resource_path,
            gz_sim,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/world/aarukal_world/model/aarukal_bot/joint_state"
                    "@sensor_msgs/msg/JointState[gz.msgs.Model",
                    "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    "/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
                    *contact_bridge_args,
                ],
                remappings=[
                    ("/world/aarukal_world/model/aarukal_bot/joint_state", "/joint_states"),
                    ("/imu", "/imu/data"),
                    *contact_remappings,
                ],
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-topic", "robot_description", "-name", "aarukal_bot"],
            ),
            # Gazebo merges the fixed-joint chain into one link, so the
            # camera's frame_id isn't camera_link. Bridge the two names.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=[
                    "--frame-id", "camera_link",
                    "--child-frame-id", "aarukal_bot/base_link/camera",
                ],
            ),
        ]
    )
