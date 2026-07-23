#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Live node for lite_ekf.py - fuses visual odometry, IMU orientation and
leg-kinematics velocity, publishing /odometry/filtered and the odom ->
base_link transform. Replaces robot_localization's ekf_node, which reliably
diverged (NaN output) within a couple of seconds during this project's
odometry validation work.

The filter's own state is relative to the first IMU orientation sample this
node sees (there's no ground truth available live to anchor it to, unlike
the offline validation scripts) - equivalent to how a real odom frame is
just wherever the robot happens to be facing at boot.
'''

import rclpy
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from aarukal_odometry.lite_ekf import EKF, relative_rpy, rpy_to_quat

PUBLISH_HZ = 50.0


class LiteEkfNode(Node):
    def __init__(self):
        super().__init__("lite_ekf_node")
        self.ekf = EKF()
        self.q0 = None
        self.vo_p0 = None
        self.last_t = None

        self.create_subscription(Odometry, "/odometry/visual", self._on_vo, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)
        self.create_subscription(TwistWithCovarianceStamped, "/odometry/leg_twist", self._on_leg, 10)

        self.pub = self.create_publisher(Odometry, "/odometry/filtered", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(1.0 / PUBLISH_HZ, self._publish)

    def _predict_to_now(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_t is not None:
            self.ekf.predict(now - self.last_t)
        self.last_t = now

    def _on_vo(self, msg):
        p = msg.pose.pose.position
        if self.vo_p0 is None:
            self.vo_p0 = (p.x, p.y, p.z)
        self._predict_to_now()
        self.ekf.update_position((p.x - self.vo_p0[0], p.y - self.vo_p0[1], p.z - self.vo_p0[2]))

    def _on_imu(self, msg):
        o = msg.orientation
        q = (o.x, o.y, o.z, o.w)
        if self.q0 is None:
            self.q0 = q
        self._predict_to_now()
        self.ekf.update_orientation(relative_rpy(self.q0, q))

    def _on_leg(self, msg):
        v = msg.twist.twist.linear
        self._predict_to_now()
        self.ekf.update_velocity((v.x, v.y, v.z))

    def _publish(self):
        if self.last_t is None:
            return
        self._predict_to_now()
        x = self.ekf.x
        qx, qy, qz, qw = rpy_to_quat(x[3], x[4], x[5])
        stamp = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = x[0], x[1], x[2]
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = qx, qy
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = x[6], x[7], x[8]
        self.pub.publish(msg)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x[0], x[1], x[2]
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = LiteEkfNode()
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
