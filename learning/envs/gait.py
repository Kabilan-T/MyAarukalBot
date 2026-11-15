#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The workspace's own gait and kinematics maths (no ROS needed): standing pose and wave gait targets.'''

import copy
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "aarukal_ws", "src")
for package in ("aarukal_kinematics", "aarukal_locomotion"):
    sys.path.insert(0, os.path.join(SRC, package))

from aarukal_kinematics.body_frame import MOUNTS, body_to_leg_local  # noqa: E402
from aarukal_kinematics.leg_kinematics import inverse_kinematics  # noqa: E402
from aarukal_locomotion.gaits import GAITS  # noqa: E402

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")  # matches gait_engine and the joint order in hexapod.xml
JOINTS = ("coxa", "femur", "tibia")
GAIT = "wave"
FAULT_GAIT = "slow_wave"  # with faulty legs: the same wave, with time to move the body between steps
GAITS = {**GAITS, FAULT_GAIT: copy.copy(GAITS[GAIT])}
GAITS[FAULT_GAIT].cycle_hz = 1 / 3
CONTROL_HZ = 50.0  # gait_engine's rate
STEP_HEIGHT = 0.04  # m, as in gait_engine
MAX_TURN = math.radians(80.0)  # of a shoulder, when a foot is moved to another place
REACH = (0.045, 0.125)  # m, foot from its shoulder. Closer in, the leg must turn very fast and folds into the body


def joint_targets(gait_name, phase, vx, vy, wz, step_height=STEP_HEIGHT, moved=None):
    '''18 joint angles for a gait at a phase in [0, 1): exactly what gait_engine publishes.
    moved is {leg: (x, y)} in m, how far each foot is from there. None for a leg that cannot reach its foot.'''
    gait = GAITS[gait_name]
    positions = []
    for leg in LEGS:
        tau = (phase - gait.offsets[leg]) % 1.0
        target = gait.foot_target(tau, MOUNTS[leg], vx, vy, wz, step_height)
        if moved is not None:
            target = target[0] + moved[leg][0], target[1] + moved[leg][1], target[2]
        positions.extend(inverse_kinematics(*body_to_leg_local(leg, *target)) or (None,) * 3)
    return positions


def is_swinging(leg, phase):
    return (phase - GAITS[FAULT_GAIT].offsets[leg]) % 1.0 >= GAITS[FAULT_GAIT].duty_factor


def standing_pose():
    return joint_targets("idle_standing", 0.0, 0.0, 0.0, 0.0)


STANDING_FEET = {leg: np.array(GAITS["idle_standing"].foot_target(0.0, MOUNTS[leg], 0.0, 0.0, 0.0, 0.0)[:2]) for leg in LEGS}


def place_for(leg, wanted):
    '''The nearest place to stand the leg can reach, as (x, y) from its standing foot.'''
    mount = np.array(MOUNTS[leg][:2])
    x, y = STANDING_FEET[leg] + wanted - mount
    outwards = math.atan2(mount[1], mount[0])
    turn = (math.atan2(y, x) - outwards + math.pi) % (2 * math.pi) - math.pi
    heading, reach = outwards + np.clip(turn, -MAX_TURN, MAX_TURN), np.clip(math.hypot(x, y), *REACH)
    return mount + reach * np.array([math.cos(heading), math.sin(heading)]) - STANDING_FEET[leg]


def support_margin(point, feet):
    '''Distance in m from the point to the nearest edge of the area between the feet, seen from above. Negative outside.'''
    feet = np.asarray(feet)
    middle = feet.mean(axis=0)
    corners = feet[np.argsort(np.arctan2(feet[:, 1] - middle[1], feet[:, 0] - middle[0]))]
    edges = np.roll(corners, -1, axis=0) - corners
    normals = np.stack([-edges[:, 1], edges[:, 0]], axis=1) / np.linalg.norm(edges, axis=1)[:, None]
    return float(((point - corners) * normals).sum(axis=1).min())
