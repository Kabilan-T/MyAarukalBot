#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Body velocity from stance-leg kinematics, for fusion into the EKF.'''

import math

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from aarukal_kinematics.body_frame import LEGS, leg_local_to_body
from aarukal_kinematics.leg_kinematics import forward_kinematics

STANCE_FORCE_N = 1.0  # foot counts as planted above this; not tuned
OUTLIER_SPEED_MPS = 0.05  # per-leg estimate dropped if this far from the median
FIXED_COVARIANCE = 0.05  # deliberately high: this is a fallback source, not primary


class LegOdometryNode(Node):
    def __init__(self):
        super().__init__("leg_odometry_node")
        self._joint_pos = {}
        self._foot_force = {leg: 0.0 for leg in LEGS}
        self._omega = (0.0, 0.0, 0.0)
        self._prev_foot_pos = {leg: None for leg in LEGS}
        self._prev_time = {leg: None for leg in LEGS}
        self._prev_stance = {leg: False for leg in LEGS}

        self.pub = self.create_publisher(TwistWithCovarianceStamped, "/odometry/leg_twist", 10)
        self.create_subscription(JointState, "joint_states", self._on_joint_states, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)
        for leg in LEGS:
            self.create_subscription(
                WrenchStamped, f"/foot_force_{leg}", self._make_force_cb(leg), 10,
            )

    def _make_force_cb(self, leg):
        def cb(msg):
            f = msg.wrench.force
            self._foot_force[leg] = math.sqrt(f.x * f.x + f.y * f.y + f.z * f.z)
        return cb

    def _on_imu(self, msg):
        w = msg.angular_velocity
        self._omega = (w.x, w.y, w.z)

    def _on_joint_states(self, msg):
        self._joint_pos = dict(zip(msg.name, msg.position))
        now = self.get_clock().now()
        estimates = []

        for leg in LEGS:
            try:
                coxa = self._joint_pos[f"coxa_joint_{leg}"]
                femur = self._joint_pos[f"femur_joint_{leg}"]
                tibia = self._joint_pos[f"tibia_joint_{leg}"]
            except KeyError:
                continue

            foot_body = leg_local_to_body(leg, *forward_kinematics(coxa, femur, tibia))
            in_stance = self._foot_force[leg] >= STANCE_FORCE_N

            prev_pos, prev_time, prev_stance = (
                self._prev_foot_pos[leg], self._prev_time[leg], self._prev_stance[leg],
            )
            self._prev_foot_pos[leg] = foot_body
            self._prev_time[leg] = now
            self._prev_stance[leg] = in_stance

            # Require stance on both this cycle and the last, so a leg that
            # just touched down doesn't diff against its swing trajectory.
            if not (in_stance and prev_stance):
                continue

            dt = (now - prev_time).nanoseconds * 1e-9
            if dt <= 0.0:
                continue

            foot_vel = tuple((c - p) / dt for c, p in zip(foot_body, prev_pos))
            wx, wy, wz = self._omega
            fx, fy, fz = foot_body
            omega_cross_p = (
                wy * fz - wz * fy,
                wz * fx - wx * fz,
                wx * fy - wy * fx,
            )
            estimates.append(tuple(-fv - oc for fv, oc in zip(foot_vel, omega_cross_p)))

        if not estimates:
            return

        median = tuple(sorted(v[i] for v in estimates)[len(estimates) // 2] for i in range(3))
        # The per-axis median above isn't a real data point, so with only a
        # couple of disagreeing legs every estimate can end up outside the
        # threshold - fall back to all of them rather than divide by zero.
        agreeing = [v for v in estimates if math.dist(v, median) < OUTLIER_SPEED_MPS] or estimates
        avg = tuple(sum(v[i] for v in agreeing) / len(agreeing) for i in range(3))

        out = TwistWithCovarianceStamped()
        out.header.stamp = now.to_msg()
        out.header.frame_id = "base_link"
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = avg
        out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = self._omega
        for i in (0, 7, 14, 21, 28, 35):
            out.twist.covariance[i] = FIXED_COVARIANCE
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LegOdometryNode()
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
