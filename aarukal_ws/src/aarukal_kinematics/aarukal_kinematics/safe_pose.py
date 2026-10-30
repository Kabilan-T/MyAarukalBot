#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Where to hold a leg with one stuck joint, so it stays off the floor and clear of the robot.'''

import math

from aarukal_kinematics.leg_kinematics import L1, L2, PHI1, PHI2

COXA, FEMUR, TIBIA = range(3)

FEMUR_UP = math.radians(-90.0)  # thigh pointing up
TIBIA_FOLDED = math.radians(-75.0)  # any further in and the shin hits its own coxa bracket
TIBIA_OUT = math.radians(90.0)  # shin swung up and outwards
PRESS_LIMIT = 0.005  # m, how far the foot may push into the floor on its way
PATH_POINTS = 25


def foot_height(femur, tibia):
    """Foot height relative to the leg's mount, in metres. The coxa does not change it."""
    return -L1 * math.sin(femur + PHI1) - L2 * math.sin(femur - tibia + PHI2)


def safe_pose(stuck, angles, stand):
    """(coxa, femur, tibia) to hold, given which joint is stuck, the leg's present angles and its standing angles."""
    if stuck == COXA:
        return angles[COXA], FEMUR_UP, stand[TIBIA]
    if stuck == TIBIA:
        return stand[COXA], FEMUR_UP, angles[TIBIA]

    # Femur stuck: swinging the shin outwards lifts it highest, but from some angles
    # the foot would push into the floor on the way. Then fold it inwards instead.
    femur, start = angles[FEMUR], angles[TIBIA]
    floor = foot_height(stand[FEMUR], stand[TIBIA])
    lowest = min(foot_height(femur, start + (TIBIA_OUT - start) * i / PATH_POINTS) for i in range(PATH_POINTS + 1))
    tibia = TIBIA_OUT if lowest > floor - PRESS_LIMIT else TIBIA_FOLDED
    return stand[COXA], femur, tibia
