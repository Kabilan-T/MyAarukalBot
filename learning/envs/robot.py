#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Loading the MuJoCo hexapod and reading its body motion.'''

import os

import mujoco
import numpy as np

from gait import CONTROL_HZ, LEGS

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "..", "model", "hexapod.xml")


def load():
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    collide_with_itself(model)
    return model, mujoco.MjData(model)


def collide_with_itself(model):
    '''In the file the robot only touches the floor. Here each leg also touches the other legs and the body.'''
    everything = sum(2 << i for i in range(len(LEGS) + 1))
    for g in range(model.ngeom):
        leg = model.body(model.geom_bodyid[g]).name.rpartition("_")[2]
        if model.geom_contype[g] and model.geom_bodyid[g]:
            own = 2 << (LEGS.index(leg) if leg in LEGS else len(LEGS))
            model.geom_contype[g], model.geom_conaffinity[g] = 1 | own, everything & ~own
            body = model.geom_bodyid[g]  # MuJoCo looks at the body's own copy first
            model.body_contype[body], model.body_conaffinity[body] = 1 | own, everything & ~own


def touches_itself(data):
    '''True while two parts of the robot touch.'''
    bodies = data.model.geom_bodyid
    return any(bodies[c.geom1] and bodies[c.geom2] for c in data.contact[:data.ncon])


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
