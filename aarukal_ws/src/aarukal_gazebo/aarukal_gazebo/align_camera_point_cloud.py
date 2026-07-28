#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Republishes /camera/points as /camera/point_cloud/aligned, relabeled to the camera_link frame.'''

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

ALIGNED_FRAME_ID = "aarukal_bot/base_link/camera"


class AlignCameraPointCloud(Node):
    def __init__(self):
        super().__init__("align_camera_point_cloud")
        self.pub = self.create_publisher(PointCloud2, "/camera/point_cloud/aligned", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/camera/points", self._on_points, qos_profile_sensor_data)

    def _on_points(self, msg):
        msg.header.frame_id = ALIGNED_FRAME_ID
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = AlignCameraPointCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
