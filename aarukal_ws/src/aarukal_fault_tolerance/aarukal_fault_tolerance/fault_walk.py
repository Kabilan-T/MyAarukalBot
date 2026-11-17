#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Lifts one or two legs with a broken joint and walks on with the others. Parameter policy:=<file in policies/>, or none for the plain slow wave.
Does the work of safe_leg_pose and five_leg_walk, so do not run those at the same time.'''

import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String

from aarukal_fault_tolerance.leg_fault_gait import OBS_SIZE, LegFaultGait
from aarukal_fault_tolerance.legs import (
    ALL_JOINTS,
    JOINTS,
    LEGS,
    healthy_joints,
    leg_controller,
    split_joint,
    two_joint_controller,
)
from aarukal_fault_tolerance.policy import Policy
from aarukal_fault_tolerance.status_topic import FAILED_TOPIC, LATCHED

RATE_HZ = 50.0
STANCE_SECONDS = 1.5  # to bring the good legs into the gait's start position
# Commands the policy was trained on (learning/envs/env.py). Nav2 asks for more than the robot can do.
COMMAND_LOW = (-0.015, -0.015, -0.06)  # vx, vy m/s, wz rad/s
COMMAND_HIGH = (0.02, 0.015, 0.06)


def within_training(command):
    '''The command, slowed down until the policy knows it. The direction stays the same.'''
    scale = 1.0
    for value, low, high in zip(command, COMMAND_LOW, COMMAND_HIGH):
        limit = high if value > 0 else low
        if abs(value) > abs(limit):
            scale = min(scale, limit / value)
    return tuple(value * scale for value in command)


class FaultWalk(Node):
    def __init__(self):
        super().__init__("fault_walk")
        self.command = (0.0, 0.0, 0.0)
        self.joints = {}
        self.imu = None
        self.sent = {}  # last command each leg got, from gait_engine or from here
        self._reset({})

        self.policy = None  # plain slow wave
        name = self.declare_parameter("policy", "none").value
        if name != "none":
            share = get_package_share_directory("aarukal_fault_tolerance")
            self.policy = Policy(os.path.join(share, "policies", f"{name}.npz"))
            inputs = self.policy.layers[0][0].shape[1]
            if inputs != OBS_SIZE:
                sys.exit(f"fault_walk: {name} has {inputs} inputs instead of {OBS_SIZE}, it is an older policy for five_leg_walk")

        self.pubs = {leg: self.create_publisher(Float64MultiArray, f"/{leg_controller(leg)}/commands", 10) for leg in LEGS}
        self.lift_pubs = {leg: self.create_publisher(Float64MultiArray, f"/{two_joint_controller(leg)}/commands", 10) for leg in LEGS}
        for leg in LEGS:
            self.create_subscription(
                Float64MultiArray, f"/{leg_controller(leg)}/commands",
                lambda msg, leg=leg: self.sent.__setitem__(leg, tuple(msg.data)), 10,
            )
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)
        self.create_subscription(String, FAILED_TOPIC, self._on_failed, LATCHED)

        self._last_time = self.get_clock().now()
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _reset(self, faults):
        self.faults = faults  # {leg: its broken joint}
        self.gait = None
        self.start = None  # 18 angles when this node took over
        self.elapsed = 0.0

    def _on_cmd_vel(self, msg):
        self.command = within_training((msg.linear.x, msg.linear.y, msg.angular.z))

    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, zip(msg.position, msg.velocity)))

    def _on_imu(self, msg):
        q, w = msg.orientation, msg.angular_velocity
        self.imu = ((q.x, q.y, q.z, q.w), (w.x, w.y, w.z))

    def _on_failed(self, msg):
        broken = [split_joint(name) for name in msg.data.split()]
        sides = [leg[0] for _, leg in broken]
        if len(set(sides)) < len(sides):
            self.get_logger().error(f"cannot walk, more than one broken joint on the same side: {msg.data}")
            broken = []
        elif broken:
            self.get_logger().info(f"walking on {len(LEGS) - len(broken)} legs, broken: {msg.data}")
        elif self.faults:
            self.get_logger().info("all joints OK again, gait_engine takes over")
        self._reset({leg: joint for joint, leg in broken})

    def _tick(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if not self.faults or not self.joints or self.imu is None:
            return

        angles, speeds = np.array([self.joints[name] for name in ALL_JOINTS]).T
        if self.gait is None:
            self.gait = LegFaultGait(self.faults, angles, self.policy)
            self.start = angles.copy()
            for i, leg in enumerate(LEGS):
                if leg not in self.faults and leg in self.sent:
                    self.start[3 * i:3 * i + 3] = self.sent[leg]

        if self.elapsed < STANCE_SECONDS:
            self.elapsed += dt
            share = min(1.0, self.elapsed / STANCE_SECONDS)
            self._send(self.start + (self.gait.nominal - self.start) * share)
        else:
            self._send(self.gait.step(angles, speeds, *self.imu, self.command, dt))

    def _send(self, targets):
        for i, leg in enumerate(LEGS):
            angles = dict(zip(JOINTS, targets[3 * i:3 * i + 3].tolist()))
            if leg in self.faults:
                self.lift_pubs[leg].publish(Float64MultiArray(data=[angles[joint] for joint in healthy_joints(self.faults[leg])]))
            else:
                self.pubs[leg].publish(Float64MultiArray(data=list(angles.values())))


def main():
    rclpy.init()
    node = FaultWalk()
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
