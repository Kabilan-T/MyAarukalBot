#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Manual test script for sending joint position commands directly to ros2_control.'''

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")  # one controller each, see config/controllers.yaml

# LEGS x (coxa, femur, tibia)
STANDING_POSE = [
    0.3566, -0.0372, -0.6599,
    0.0300, -0.0372, -0.6599,
    -0.2966, -0.0372, -0.6599,
    -0.2966, -0.0372, -0.6599,
    0.0300, -0.0372, -0.6599,
    0.3566, -0.0372, -0.6599,
]

SINE_JOINT_INDEX = 0  # coxa_joint_rf - swings that leg side to side
SINE_AMPLITUDE = 0.15  # rad
SINE_PERIOD_S = 10.0

RATE_HZ = 50.0


def main():
    rclpy.init()
    node = Node("send_leg_positions")
    pubs = [node.create_publisher(Float64MultiArray, f"/leg_{leg}_controller/commands", 10) for leg in LEGS]
    start = time.monotonic()

    def tick():
        t = time.monotonic() - start
        offset = SINE_AMPLITUDE * math.sin(2 * math.pi * t / SINE_PERIOD_S)
        positions = list(STANDING_POSE)
        positions[SINE_JOINT_INDEX] += offset
        for i, pub in enumerate(pubs):
            pub.publish(Float64MultiArray(data=positions[3 * i:3 * i + 3]))

    def report():
        t = time.monotonic() - start
        offset = SINE_AMPLITUDE * math.sin(2 * math.pi * t / SINE_PERIOD_S)
        print(f"t={t:5.1f}s  coxa_joint_rf target={STANDING_POSE[SINE_JOINT_INDEX] + offset:+.3f} rad")

    node.create_timer(1.0 / RATE_HZ, tick)
    node.create_timer(0.5, report)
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
