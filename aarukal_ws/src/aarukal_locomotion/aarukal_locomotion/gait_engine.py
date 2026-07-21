"""Turns a body velocity command into leg motion, published to /leg_controller/commands.

    ros2 run aarukal_locomotion gait_engine
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String

from aarukal_kinematics.body_frame import MOUNTS, body_to_leg_local
from aarukal_kinematics.leg_kinematics import inverse_kinematics

from aarukal_locomotion.gaits import GAITS

LEG_ORDER = ("rf", "rm", "rr", "lf", "lm", "lr")  # matches controllers.yaml

# Neutral stance: feet placed outward from each mount and dropped below the body.
STANCE_OUTWARD = 0.05
STANCE_DROP = 0.16

CYCLE_HZ = 1.0        # stride cycles per second
DEFAULT_STEP_HEIGHT = 0.04  # m, swing clearance
MAX_STRIDE = 0.05     # m, half-cycle travel clamp - keeps targets within reach
RATE_HZ = 50.0


def _neutral_target(leg):
    mx, my, mz, _ = MOUNTS[leg]
    r = math.hypot(mx, my)
    if r < 1e-6:
        ox, oy = 0.0, (1 if my >= 0 else -1) * STANCE_OUTWARD
    else:
        ox, oy = mx / r * STANCE_OUTWARD, my / r * STANCE_OUTWARD
    return mx + ox, my + oy, mz - STANCE_DROP


NEUTRAL = {leg: _neutral_target(leg) for leg in LEG_ORDER}


class GaitEngine(Node):
    def __init__(self):
        super().__init__("gait_engine")
        self.gait = GAITS["tripod"]
        self.step_height = DEFAULT_STEP_HEIGHT
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.phase = 0.0

        self.pub = self.create_publisher(Float64MultiArray, "/leg_controller/commands", 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Float64, "/gait_engine/step_height", self._on_step_height, 10)
        self.create_subscription(String, "/gait_engine/gait", self._on_gait, 10)

        self._last_time = self.get_clock().now()
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _on_cmd_vel(self, msg):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

    def _on_step_height(self, msg):
        self.step_height = msg.data

    def _on_gait(self, msg):
        gait = GAITS.get(msg.data)
        if gait is not None:
            self.gait = gait
        else:
            self.get_logger().warn(f"unknown gait '{msg.data}', ignoring")

    def _stride(self, leg):
        """Half-cycle (x, y) foot travel for `leg`, body frame, clamped to MAX_STRIDE."""
        mx, my, _, _ = MOUNTS[leg]
        sx = self.vx - self.wz * my
        sy = self.vy + self.wz * mx
        stance_duration = 0.5 / CYCLE_HZ
        dx, dy = sx * stance_duration, sy * stance_duration
        mag = math.hypot(dx, dy)
        if mag > MAX_STRIDE:
            scale = MAX_STRIDE / mag
            dx, dy = dx * scale, dy * scale
        return dx, dy

    def _foot_target(self, leg, tau):
        """tau in [0, 1): this leg's own phase within the cycle."""
        nx, ny, nz = NEUTRAL[leg]
        dx, dy = self._stride(leg)
        if tau < 0.5:
            frac = tau / 0.5  # stance: slides from +half-stride to -half-stride
            x, y, z = nx + dx * (0.5 - frac), ny + dy * (0.5 - frac), nz
        else:
            frac = (tau - 0.5) / 0.5  # swing: arcs back, lifting at mid-swing
            x = nx + dx * (frac - 0.5)
            y = ny + dy * (frac - 0.5)
            z = nz + self.step_height * math.sin(math.pi * frac)
        return x, y, z

    def _tick(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now

        moving = math.hypot(self.vx, self.vy) > 1e-4 or abs(self.wz) > 1e-4
        if moving:
            self.phase = (self.phase + dt * CYCLE_HZ) % 1.0

        positions = [0.0] * 18
        for i, leg in enumerate(LEG_ORDER):
            if moving:
                tau = (self.phase - self.gait[leg]) % 1.0
                target = self._foot_target(leg, tau)
            else:
                target = NEUTRAL[leg]
            solution = inverse_kinematics(*body_to_leg_local(leg, *target))
            if solution is None:
                solution = inverse_kinematics(*body_to_leg_local(leg, *NEUTRAL[leg]))
            positions[i * 3:i * 3 + 3] = list(solution)

        self.pub.publish(Float64MultiArray(data=positions))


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
