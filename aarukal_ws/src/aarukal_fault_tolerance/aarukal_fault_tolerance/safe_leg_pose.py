#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Lifts the leg with the broken joint clear of the floor, using its two working joints. Usage: safe_leg_pose rf'''

import argparse
import sys
import time

import rclpy
from aarukal_kinematics.safe_pose import foot_height, safe_pose
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from aarukal_fault_tolerance.legs import (
    JOINTS,
    LEGS,
    healthy_joints,
    split_joint,
    standing_angles,
    two_joint_controller,
)
from aarukal_fault_tolerance.status_topic import FAILED_TOPIC, LATCHED

LIFT_SECONDS = 1.5
GIVE_UP_SECONDS = 4.0
CLOSE_ENOUGH = 0.05  # rad
STATUS_TIMEOUT = 5.0  # s, real time


class SafeLegPose(Node):
    '''Runs on the time stamps of /joint_states, so it is equally slow in a slow simulation.'''

    def __init__(self, leg):
        super().__init__("safe_leg_pose")
        self.leg = leg
        self.failed = None
        self.ready = False  # the given leg is the one with the broken joint
        self.start = None
        self.result = None  # set when finished
        self.create_subscription(String, FAILED_TOPIC, self._on_failed, LATCHED)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)

    def _on_failed(self, msg):
        self.failed = msg.data
        self.ready = bool(self.failed) and " " not in self.failed and split_joint(self.failed)[1] == self.leg
        if self.ready:
            self.joint, _ = split_joint(self.failed)
            self.working = [JOINTS.index(other) for other in healthy_joints(self.joint)]
            self.pub = self.create_publisher(Float64MultiArray, f"/{two_joint_controller(self.leg)}/commands", 10)

    def _on_joints(self, msg):
        if not self.ready or self.result is not None or self.pub.get_subscription_count() == 0:
            return
        positions = dict(zip(msg.name, msg.position))
        angles = [positions[f"{joint}_joint_{self.leg}"] for joint in JOINTS]
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start is None:
            self.start, self.started = angles, now
            self.end = safe_pose(JOINTS.index(self.joint), angles, standing_angles(self.leg))

        done = min(1.0, (now - self.started) / LIFT_SECONDS)
        self.pub.publish(Float64MultiArray(data=[self.start[i] + (self.end[i] - self.start[i]) * done for i in self.working]))

        if done == 1.0:
            if all(abs(angles[i] - self.end[i]) < CLOSE_ENOUGH for i in self.working):
                _, femur, tibia = standing_angles(self.leg)
                lifted = foot_height(angles[1], angles[2]) - foot_height(femur, tibia)
                self.result = f"leg {self.leg} is lifted, foot {100 * lifted:.0f} cm above the floor"
            elif now - self.started > GIVE_UP_SECONDS:
                self.result = "failed"


def main():
    parser = argparse.ArgumentParser(description="Lift the leg with the broken joint.")
    parser.add_argument("leg", choices=LEGS)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = SafeLegPose(args.leg)
    waited = time.monotonic()
    try:
        while node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.start is None and time.monotonic() - waited > STATUS_TIMEOUT:
                break
    except KeyboardInterrupt:
        pass
    result, failed, started = node.result, node.failed, node.start is not None
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    if failed is None:
        sys.exit("safe_leg_pose: no word from joint_status, is it running?")
    if not failed:
        sys.exit("safe_leg_pose: all joints are OK, nothing to lift")
    if " " in failed:
        sys.exit(f"safe_leg_pose: more than one broken joint ({failed})")
    if split_joint(failed)[1] != args.leg:
        sys.exit(f"safe_leg_pose: leg {args.leg} is fine, the broken joint is {failed}")
    if not started:
        sys.exit("safe_leg_pose: no joint states, or the two-joint controller is not running")
    if result is None or result == "failed":
        sys.exit(f"safe_leg_pose: leg {args.leg} did not reach the safe pose")
    print(result)


if __name__ == "__main__":
    main()
