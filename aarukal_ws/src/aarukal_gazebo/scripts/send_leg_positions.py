#!/usr/bin/env python3
"""Standing pose with one joint sine-waving - a manual ros2_control test.

    python3 aarukal_ws/src/aarukal_gazebo/scripts/send_leg_positions.py
"""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# rf, rm, rr, lf, lm, lr x (coxa, femur, tibia), matching config/controllers.yaml.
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
    pub = node.create_publisher(Float64MultiArray, "/leg_controller/commands", 10)
    start = time.monotonic()

    def tick():
        t = time.monotonic() - start
        offset = SINE_AMPLITUDE * math.sin(2 * math.pi * t / SINE_PERIOD_S)
        positions = list(STANDING_POSE)
        positions[SINE_JOINT_INDEX] += offset
        pub.publish(Float64MultiArray(data=positions))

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
