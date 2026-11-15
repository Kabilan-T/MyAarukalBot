#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Faulty legs in MuJoCo: a broken joint freezes at its angle and ignores commands, and the rest of its leg is held in the safe pose.
A fault is written femur_rf, two at once femur_rf+tibia_lm.'''

import argparse

import numpy as np

from gait import GAIT, JOINTS, LEGS, joint_targets, standing_pose
from aarukal_kinematics.safe_pose import safe_pose

STAND = np.array(standing_pose())
LIFT_SECONDS = 1.5
FAULTS = [f"{joint}_{leg}" for leg in LEGS for joint in JOINTS]
LEG_PAIRS = [f"femur_{a}+femur_{b}" for a in LEGS[:3] for b in LEGS[3:]]  # one on each side, with two on one side the robot cannot stand


def random_leg_angles(rng, leg):
    '''Angles of one leg at a random moment of wave walking, as a joint might be when it fails.'''
    command = rng.uniform((-0.05, -0.05, -0.3), (0.06, 0.05, 0.3))
    i = 3 * LEGS.index(leg)
    return np.array(joint_targets(GAIT, rng.random(), *command))[i:i + 3]


def fault_name(text):
    '''Checks a fault given on the command line.'''
    names = text.split("+")
    sides = [name.split("_")[-1][0] for name in names]
    if not set(names) <= set(FAULTS) or len(set(sides)) < len(sides):
        raise argparse.ArgumentTypeError(f"'{text}' is not one joint like femur_rf, or one on each side like femur_rf+tibia_lm")
    return text


def add_fault_arguments(parser):
    parser.add_argument("--fault", required=True, type=fault_name, metavar="JOINT_LEG", help="femur_rf, or two at once: femur_rf+tibia_lm")
    parser.add_argument("--angle", type=float, help="rad it is stuck at, default its standing angle")


def parse_fault(name, angle=None):
    '''A list with (leg, joint, the leg's three angles when it broke) for each faulty leg.'''
    faults = []
    for part in name.split("+"):
        joint, leg = part.split("_")
        i = 3 * LEGS.index(leg)
        angles = STAND[i:i + 3].copy()
        if angle is not None:
            angles[JOINTS.index(joint)] = angle
        faults.append((leg, joint, angles))
    return faults


class BrokenJoint:
    '''The held angles of the broken leg, for one MjModel.'''

    def __init__(self, model, leg, joint, angles):
        self.leg, self.joint = leg, joint
        self.first = 3 * LEGS.index(leg)
        self.index = self.first + JOINTS.index(joint)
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


class FaultyLegs:
    '''One or more broken joints, each on its own leg. faults comes from parse_fault.'''

    def __init__(self, model, faults):
        self.broken = [BrokenJoint(model, *fault) for fault in faults]
        self.indices = [b.index for b in self.broken]
        self.legs = [b.leg for b in self.broken]

    def apply(self, targets, seconds=LIFT_SECONDS):
        '''seconds since the lift began, by default it is over.'''
        for b in self.broken:
            targets = b.apply(targets, b.lift(seconds))
        return targets

    def touches_floor(self, data):
        return any(b.touches_floor(data) for b in self.broken)


def place(data, targets):
    '''Put the standing robot's joints straight at the given targets.'''
    data.qpos[7:] = targets
    data.ctrl[:] = targets
