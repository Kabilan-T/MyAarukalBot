#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Converts a commanded body velocity into leg motion.'''

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, Float64MultiArray, String

from aarukal_kinematics.body_frame import MOUNTS, body_to_leg_local
from aarukal_kinematics.leg_kinematics import inverse_kinematics

from aarukal_locomotion.gaits import GAITS

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")  # one controller each, see controllers.yaml

DEFAULT_STEP_HEIGHT = 0.04  # m, swing clearance
RATE_HZ = 50.0


class GaitEngine(Node):
    def __init__(self):
        super().__init__("gait_engine")
        self.gait = GAITS["idle_standing"]
        self.step_height = DEFAULT_STEP_HEIGHT
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.phase = 0.0
        self.joints_ok = False  # until joint_status says so

        self.pubs = {
            leg: self.create_publisher(Float64MultiArray, f"/leg_{leg}_controller/commands", 10) for leg in LEGS
        }
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Float64, "/gait_engine/step_height", self._on_step_height, 10)
        self.create_subscription(String, "/gait_engine/gait", self._on_gait, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/joint_status/failed", self._on_failed, latched)

        self._last_time = self.get_clock().now()
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _on_cmd_vel(self, msg):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        # idle_standing ignores vx/vy/wz, so auto-switch to wave once something's commanded (e.g. no panel).
        if self.gait is GAITS["idle_standing"] and (
            math.hypot(self.vx, self.vy) > 1e-4 or abs(self.wz) > 1e-4
        ):
            self.gait = GAITS["wave"]

    def _on_step_height(self, msg):
        self.step_height = msg.data

    def _on_gait(self, msg):
        gait = GAITS.get(msg.data)
        if gait is not None:
            self.gait = gait
        else:
            self.get_logger().warn(f"unknown gait '{msg.data}', ignoring")

    def _on_failed(self, msg):
        if msg.data:
            self.get_logger().error(f"stopped, broken joint: {msg.data}")
        self.joints_ok = not msg.data

    def _tick(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if not self.joints_ok:
            return

        commanded = math.hypot(self.vx, self.vy) > 1e-4 or abs(self.wz) > 1e-4
        if commanded:
            self.phase = (self.phase + dt * self.gait.cycle_hz) % 1.0

        for leg in LEGS:
            tau = (self.phase - self.gait.offsets[leg]) % 1.0
            target = self.gait.foot_target(
                tau, MOUNTS[leg], self.vx, self.vy, self.wz, self.step_height,
            )
            solution = inverse_kinematics(*body_to_leg_local(leg, *target))
            self.pubs[leg].publish(Float64MultiArray(data=list(solution)))


def main():
    rclpy.init()
    node = GaitEngine()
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
