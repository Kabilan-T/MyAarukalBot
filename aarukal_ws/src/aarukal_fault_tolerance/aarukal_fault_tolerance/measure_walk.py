#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Walks at a fixed command and measures speed, heading drift and tilt from /ground_truth/odom. Close the control panel first.'''

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

WARMUP_SECONDS = 4.0
COMMAND_PERIOD = 0.1  # s, real time
NO_DATA_SECONDS = 5.0


class MeasureWalk(Node):
    def __init__(self, command):
        super().__init__("measure_walk")
        self.twist = Twist()
        self.twist.linear.x, self.twist.linear.y, self.twist.angular.z = command
        self.samples = []  # time, x, y, yaw, tilt
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self._on_odom, qos_profile_sensor_data)
        self.create_timer(COMMAND_PERIOD, lambda: self.pub.publish(self.twist))

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2))))
        self.samples.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, p.x, p.y, yaw, tilt))

    def elapsed(self):
        return self.samples[-1][0] - self.samples[0][0] if self.samples else 0.0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vx", type=float, default=0.05)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--seconds", type=float, default=30.0, help="simulated time to measure")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = MeasureWalk((args.vx, args.vy, args.wz))
    started = time.monotonic()
    try:
        while node.elapsed() < WARMUP_SECONDS + args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node.samples and time.monotonic() - started > NO_DATA_SECONDS:
                sys.exit("measure_walk: nothing on /ground_truth/odom, is the simulation running?")
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
            time.sleep(0.2)
            rclpy.shutdown()

    walked = [s for s in node.samples if s[0] - node.samples[0][0] >= WARMUP_SECONDS]
    if len(walked) < 2:
        return
    seconds = walked[-1][0] - walked[0][0]
    turned = sum((b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi for a, b in zip(walked, walked[1:]))
    tilts = [math.degrees(s[4]) for s in walked]
    print(f"speed {math.dist(walked[0][1:3], walked[-1][1:3]) / seconds:.3f} m/s   drift {math.degrees(turned) / seconds - math.degrees(args.wz):+.1f} deg/s   "
          f"largest tilt {max(tilts):.1f} deg   mean tilt {sum(tilts) / len(tilts):.1f} deg   ({seconds:.0f} s)")


if __name__ == "__main__":
    main()
