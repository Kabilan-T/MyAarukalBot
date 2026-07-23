#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Lite EKF: a from-scratch extended Kalman filter fusing visual odometry,
IMU orientation and leg-kinematics velocity. Replaces robot_localization's
ekf_node, which was found to diverge (NaN output) reliably and early - see
lite_ekf_node.py for the live ROS node built on top of this.

State (9,): [px, py, pz, roll, pitch, yaw, vx, vy, vz]
- Position and orientation are relative to the robot's own starting pose
  (the first IMU orientation sample the node sees), not world/absolute
  frame - matching visual odometry's own start-anchored frame.
- Velocity is body-frame (matches ground truth's twist, leg-kinematics'
  estimate, and what a real IMU/odometry stack would give you).

Process model: position advances by rotating body velocity into the
current (relative) orientation and integrating; orientation and velocity
are otherwise constant between updates (random-walk / dead-reckoning
prior) - correction comes entirely from the three measurement updates.
No IMU acceleration is fused, on purpose (standalone accelerometer
integration was shown to diverge in seconds during this odometry work).

No rclpy dependency - importable from a live node or an offline script.
'''

import numpy as np

STATE_DIM = 9
POS, RPY, VEL = slice(0, 3), slice(3, 6), slice(6, 9)


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quat_to_rpy(x, y, z, w):
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sp = 2 * (w * y - z * x)
    pitch = np.arcsin(max(-1.0, min(1.0, sp)))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def relative_rpy(q0, q):
    '''q expressed relative to q0 (both (x,y,z,w)) - so identical orientations give (0,0,0).'''
    q_rel = quat_multiply(quat_conjugate(q0), q)
    return quat_to_rpy(*q_rel)


def _numeric_jacobian(f, x, eps=1e-6):
    n = len(x)
    f0 = f(x)
    J = np.zeros((len(f0), n))
    for i in range(n):
        dx = np.zeros(n)
        dx[i] = eps
        J[:, i] = (f(x + dx) - f(x - dx)) / (2 * eps)
    return J


class EKF:
    def __init__(self, q_pos=1e-6, q_rpy=1e-5, q_vel=0.02):
        self.x = np.zeros(STATE_DIM)
        self.P = np.eye(STATE_DIM) * 1e-3
        self.q_pos, self.q_rpy, self.q_vel = q_pos, q_rpy, q_vel

    def _process(self, x, dt):
        p, rpy, v = x[POS], x[RPY], x[VEL]
        new_p = p + rpy_to_matrix(*rpy) @ v * dt
        return np.concatenate([new_p, rpy, v])

    def predict(self, dt):
        if dt <= 0.0:
            return
        f = lambda x: self._process(x, dt)
        F = _numeric_jacobian(f, self.x)
        self.x = f(self.x)
        Q = np.diag([self.q_pos] * 3 + [self.q_rpy] * 3 + [self.q_vel] * 3) * dt
        self.P = F @ self.P @ F.T + Q

    def _update(self, z, H, R):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(STATE_DIM) - K @ H) @ self.P

    def update_position(self, pos, var=1e-5):
        H = np.zeros((3, STATE_DIM)); H[:, POS] = np.eye(3)
        self._update(np.asarray(pos, dtype=float), H, np.eye(3) * var)

    def update_orientation(self, rpy, var=0.01):
        H = np.zeros((3, STATE_DIM)); H[:, RPY] = np.eye(3)
        self._update(np.asarray(rpy, dtype=float), H, np.eye(3) * var)

    def update_velocity(self, vel, var=0.05):
        H = np.zeros((3, STATE_DIM)); H[:, VEL] = np.eye(3)
        self._update(np.asarray(vel, dtype=float), H, np.eye(3) * var)
