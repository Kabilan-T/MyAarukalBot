#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The workspace's own gait and kinematics maths (no ROS needed): standing pose and wave gait targets.'''

import os
import sys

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
CONTROL_HZ = 50.0  # gait_engine's rate
STEP_HEIGHT = 0.04  # m, as in gait_engine


def joint_targets(gait_name, phase, vx, vy, wz, step_height=STEP_HEIGHT):
    '''18 joint angles for a gait at a phase in [0, 1): exactly what gait_engine publishes.'''
    gait = GAITS[gait_name]
    positions = []
    for leg in LEGS:
        tau = (phase - gait.offsets[leg]) % 1.0
        target = gait.foot_target(tau, MOUNTS[leg], vx, vy, wz, step_height)
        positions.extend(inverse_kinematics(*body_to_leg_local(leg, *target)))
    return positions


def standing_pose():
    return joint_targets("idle_standing", 0.0, 0.0, 0.0, 0.0)
