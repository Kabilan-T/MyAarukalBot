#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Loading the MuJoCo hexapod and reading its body motion.'''

import os

import mujoco
import numpy as np

from gait import CONTROL_HZ

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "..", "model", "hexapod.xml")


def load():
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    return model, mujoco.MjData(model)


def substeps(model):
    return round(1.0 / CONTROL_HZ / model.opt.timestep)


def yaw(data):
    w, x, y, z = data.qpos[3:7]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def tilt(data):
    '''Angle in radians between the body's up axis and vertical.'''
    w, x, y, z = data.qpos[3:7]
    return np.arccos(np.clip(1 - 2 * (x * x + y * y), -1.0, 1.0))


def body_velocity(data):
    '''Forward and sideways speed in the body's heading frame.'''
    a = yaw(data)
    vx, vy = data.qvel[0:2]
    return np.array([np.cos(a) * vx + np.sin(a) * vy, -np.sin(a) * vx + np.cos(a) * vy])
