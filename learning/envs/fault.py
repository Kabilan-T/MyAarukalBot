#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''A broken joint in MuJoCo: it freezes at its angle and ignores commands, and the rest of its leg is held in the safe pose.'''

import numpy as np

from gait import GAIT, JOINTS, LEGS, joint_targets, standing_pose
from aarukal_kinematics.safe_pose import safe_pose

STAND = np.array(standing_pose())
LIFT_SECONDS = 1.5
FAULTS = [f"{joint}_{leg}" for leg in LEGS for joint in JOINTS]


def random_leg_angles(rng, leg):
    '''Angles of one leg at a random moment of wave walking, as a joint might be when it fails.'''
    command = rng.uniform((-0.05, -0.05, -0.3), (0.06, 0.05, 0.3))
    i = 3 * LEGS.index(leg)
    return np.array(joint_targets(GAIT, rng.random(), *command))[i:i + 3]


def add_fault_arguments(parser):
    parser.add_argument("--fault", required=True, choices=FAULTS, metavar="JOINT_LEG", help="the broken joint, such as femur_rf")
    parser.add_argument("--angle", type=float, help="rad it is stuck at, default its standing angle")


def parse_fault(name, angle=None):
    '''"femur_rf" as (leg, joint, the leg's three angles when it broke).'''
    joint, leg = name.split("_")
    i = 3 * LEGS.index(leg)
    angles = STAND[i:i + 3].copy()
    if angle is not None:
        angles[JOINTS.index(joint)] = angle
    return leg, joint, angles


class BrokenJoint:
    '''The held angles of the broken leg, for one MjModel.'''

    def __init__(self, model, leg, joint, angles):
        self.leg, self.joint = leg, joint
        self.first = 3 * LEGS.index(leg)
        self.joints = slice(self.first, self.first + 3)
        self.start = np.array(angles, dtype=float)
        self.end = np.array(safe_pose(JOINTS.index(joint), self.start, STAND[self.joints]))
        self.floor = model.geom("floor").id
        bodies = {model.body(f"{part}_{leg}").id for part in ("coxa", "coxa_bracket", "femur", "tibia", "tip")}
        self.geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] in bodies}

    def lift(self, seconds):
        '''Leg angles so many seconds after the lift began.'''
        return self.start + (self.end - self.start) * min(1.0, seconds / LIFT_SECONDS)

    def apply(self, targets, leg_angles=None):
        '''The given 18 targets, with the broken leg replaced by its held angles.'''
        out = np.array(targets, dtype=float)
        out[self.joints] = self.end if leg_angles is None else leg_angles
        return out

    def touches_floor(self, data):
        for c in data.contact[:data.ncon]:
            pair = (c.geom1, c.geom2)
            if self.floor in pair and (pair[0] in self.geoms or pair[1] in self.geoms):
                return True
        return False


def place(data, targets):
    '''Put the standing robot's joints straight at the given targets.'''
    data.qpos[7:] = targets
    data.ctrl[:] = targets
