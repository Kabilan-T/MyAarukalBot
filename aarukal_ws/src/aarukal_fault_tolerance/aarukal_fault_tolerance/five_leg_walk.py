#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Walks on with the five good legs, once the leg with the broken joint has been lifted. Parameter policy:=<run name> adds the learned corrections.'''

import math
import os

import numpy as np
import rclpy
from aarukal_kinematics.safe_pose import safe_pose
from aarukal_locomotion.gaits import GAITS
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String

from aarukal_fault_tolerance.legs import (
    JOINTS,
    LEGS,
    leg_angles,
    leg_controller,
    split_joint,
    standing_angles,
)
from aarukal_fault_tolerance.policy import Policy, observation_vector
from aarukal_fault_tolerance.status_topic import FAILED_TOPIC, LATCHED

GAIT = GAITS["wave"]
STEP_HEIGHT = 0.04  # m, as in gait_engine
RATE_HZ = 50.0
LIFTED_TOLERANCE = 0.1  # rad, how close the leg must be to its safe pose
# Commands the policy was trained on (learning/envs/env.py). Nav2 asks for more than the robot can do.
POLICY_LOW = (-0.03, -0.03, -0.2)  # vx, vy m/s, wz rad/s
POLICY_HIGH = (0.06, 0.03, 0.2)
STANCE_SECONDS = 1.5  # to bring the five legs into the gait's start position


def within_training(command):
    '''The command, slowed down until the policy knows it. The direction stays the same.'''
    scale = 1.0
    for value, low, high in zip(command, POLICY_LOW, POLICY_HIGH):
        limit = high if value > 0 else low
        if abs(value) > abs(limit):
            scale = min(scale, limit / value)
    return tuple(value * scale for value in command)


class FiveLegWalk(Node):
    def __init__(self):
        super().__init__("five_leg_walk")
        self.command = (0.0, 0.0, 0.0)
        self.joints = {}
        self.sent = {}  # last command each leg got, from gait_engine or from here
        self._reset("")

        self.imu = None
        self.policy = None  # plain wave
        name = self.declare_parameter("policy", "none").value
        if name != "none":
            share = get_package_share_directory("aarukal_fault_tolerance")
            self.policy = Policy(os.path.join(share, "policies", f"{name}.npz"))
            self.create_subscription(Imu, "/imu/data", self._on_imu, 10)

        self.pubs = {leg: self.create_publisher(Float64MultiArray, f"/{leg_controller(leg)}/commands", 10) for leg in LEGS}
        for leg in LEGS:
            self.create_subscription(
                Float64MultiArray, f"/{leg_controller(leg)}/commands",
                lambda msg, leg=leg: self.sent.__setitem__(leg, tuple(msg.data)), 10,
            )
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(String, FAILED_TOPIC, self._on_failed, LATCHED)

        self._last_time = self.get_clock().now()
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _reset(self, failed):
        self.failed = failed
        self.start = None  # leg angles when this node took over
        self.elapsed = 0.0
        self.phase = 0.0
        self.nominal = None  # gait angles last sent, before corrections
        self.action = np.zeros(18)

    def _on_cmd_vel(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if self.policy is not None:
            self.command = within_training(self.command)

    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, zip(msg.position, msg.velocity)))

    def _on_imu(self, msg):
        q, w = msg.orientation, msg.angular_velocity
        self.imu = ((q.x, q.y, q.z, q.w), (w.x, w.y, w.z))

    def _on_failed(self, msg):
        if " " in msg.data:
            self.get_logger().error(f"cannot walk with more than one broken joint: {msg.data}")
        elif msg.data:
            self.get_logger().info(f"{msg.data} is broken, waiting for safe_leg_pose to lift the leg")
        elif self.failed:
            self.get_logger().info("all joints OK again, gait_engine takes over")
        self._reset(msg.data)

    def _leg_position(self, leg):
        return [self.joints[f"{joint}_joint_{leg}"][0] for joint in JOINTS]

    def _is_lifted(self, joint, leg):
        now = self._leg_position(leg)
        goal = safe_pose(JOINTS.index(joint), now, standing_angles(leg))
        return all(abs(a - b) < LIFTED_TOLERANCE for a, b in zip(now, goal))

    def _tick(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if not self.failed or " " in self.failed or not self.joints:
            return

        joint, broken_leg = split_joint(self.failed)
        good_legs = [leg for leg in LEGS if leg != broken_leg]
        if self.start is None:
            if not self._is_lifted(joint, broken_leg):
                return
            self.start = {leg: self.sent.get(leg, self._leg_position(leg)) for leg in good_legs}
            self.get_logger().info(f"leg {broken_leg} is lifted, walking on five legs")

        if self.elapsed < STANCE_SECONDS:
            self.elapsed += dt
            share = min(1.0, self.elapsed / STANCE_SECONDS)
            for leg in good_legs:
                goal = leg_angles(GAIT, leg, 0.0, 0.0, 0.0, 0.0, STEP_HEIGHT)
                self._send(leg, [a + (b - a) * share for a, b in zip(self.start[leg], goal)])
            return

        correction = self._correction(joint, broken_leg)
        vx, vy, wz = self.command
        if math.hypot(vx, vy) > 1e-4 or abs(wz) > 1e-4:
            self.phase = (self.phase + dt * GAIT.cycle_hz) % 1.0
        self.nominal = self._gait_angles(broken_leg, vx, vy, wz)
        for leg in good_legs:
            i = 3 * LEGS.index(leg)
            self._send(leg, (self.nominal + correction)[i:i + 3].tolist())

    def _gait_angles(self, broken_leg, vx, vy, wz):
        '''18 angles; the broken leg's are where it is being held.'''
        angles = []
        for leg in LEGS:
            angles += self._leg_position(leg) if leg == broken_leg else leg_angles(GAIT, leg, self.phase, vx, vy, wz, STEP_HEIGHT)
        return np.array(angles)

    def _correction(self, joint, broken_leg):
        if self.policy is None or self.imu is None:
            return np.zeros(18)
        if self.nominal is None:
            self.nominal = self._gait_angles(broken_leg, 0.0, 0.0, 0.0)
        names = [f"{j}_joint_{leg}" for leg in LEGS for j in JOINTS]
        positions, speeds = np.array([self.joints[name] for name in names]).T
        orientation, gyro = self.imu
        self.action = self.policy.act(observation_vector(
            positions, speeds, orientation, gyro, self.nominal, self.phase, self.command,
            names.index(f"{joint}_joint_{broken_leg}"), self.action,
        ))
        return self.policy.action_scale * self.action

    def _send(self, leg, angles):
        self.pubs[leg].publish(Float64MultiArray(data=list(angles)))


def main():
    rclpy.init()
    node = FiveLegWalk()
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
