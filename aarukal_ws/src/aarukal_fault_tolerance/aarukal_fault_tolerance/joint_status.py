#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Reports the broken joint: one that no running controller is driving.'''

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from std_msgs.msg import String

from aarukal_fault_tolerance.legs import ALL_JOINTS
from aarukal_fault_tolerance.status_topic import FAILED_TOPIC, LATCHED

RATE_HZ = 10.0


class JointStatus(Node):
    def __init__(self):
        super().__init__("joint_status")
        self.pub = self.create_publisher(String, FAILED_TOPIC, LATCHED)
        self.client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.pending = None
        self.last = None  # nothing published yet
        self.create_timer(1.0 / RATE_HZ, self._ask)

    def _ask(self):
        if self.pending is None and self.client.service_is_ready():
            self.pending = self.client.call_async(ListControllers.Request())
            self.pending.add_done_callback(self._on_controllers)

    def _on_controllers(self, future):
        self.pending = None
        driven = {
            interface.split("/")[0]
            for controller in future.result().controller if controller.state == "active"
            for interface in controller.claimed_interfaces
        }
        failed = " ".join(joint for joint in ALL_JOINTS if joint not in driven)
        if self.last is None and failed:
            return  # still starting up: judge only once all joints have been driven
        if failed == self.last:
            return
        self.last = failed
        self.pub.publish(String(data=failed))
        if failed:
            self.get_logger().error(f"broken joint: {failed}")
        else:
            self.get_logger().info("all joints OK")


def main():
    rclpy.init()
    node = JointStatus()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
