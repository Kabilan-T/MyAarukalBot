#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The trained corrections, run with numpy only. The input must match learning/envs/env.py; export_policy.py checks that.'''

import math

import numpy as np

from aarukal_fault_tolerance.legs import LEGS, standing_angles

STAND = np.array([angle for leg in LEGS for angle in standing_angles(leg)])


def observation_vector(joint_pos, joint_vel, orientation, gyro, nominal, phase, command, broken_index, last_action):
    '''orientation is a quaternion (x, y, z, w).'''
    x, y, z, w = orientation
    down = (-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y)))  # gravity seen from the body
    broken = np.zeros(18)
    broken[broken_index] = 1.0
    return np.concatenate([
        joint_pos - STAND,
        np.asarray(joint_vel) * 0.1,
        down,
        np.asarray(gyro) * 0.5,
        nominal - STAND,
        [math.sin(2 * math.pi * phase), math.cos(2 * math.pi * phase)],
        [command[0] * 20.0, command[1] * 20.0, command[2] * 5.0],
        broken,
        last_action,
    ]).astype(np.float32)


class Policy:
    def __init__(self, path):
        arrays = np.load(path)
        self.layers = [(arrays[f"weight_{i}"], arrays[f"bias_{i}"]) for i in range(3)]
        self.action_scale = float(arrays["action_scale"])  # rad per unit of action

    def act(self, observation):
        '''18 values in [-1, 1].'''
        x = observation
        for weight, bias in self.layers[:-1]:
            x = np.tanh(weight @ x + bias)
        weight, bias = self.layers[-1]
        return np.clip(weight @ x + bias, -1.0, 1.0)
