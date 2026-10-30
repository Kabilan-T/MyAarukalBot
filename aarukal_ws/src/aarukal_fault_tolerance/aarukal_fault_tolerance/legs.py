#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Leg angles, and the leg, joint and controller names shared by the fault tolerance scripts and nodes.'''

from aarukal_kinematics.body_frame import MOUNTS, body_to_leg_local
from aarukal_kinematics.leg_kinematics import inverse_kinematics
from aarukal_locomotion.gaits import GAITS

LEGS = ("rf", "rm", "rr", "lf", "lm", "lr")
JOINTS = ("coxa", "femur", "tibia")
ALL_JOINTS = [f"{joint}_joint_{leg}" for leg in LEGS for joint in JOINTS]


def leg_controller(leg):
    return f"leg_{leg}_controller"


def two_joint_controller(leg):
    '''Takes the leg's place while one of its joints is broken.'''
    return f"leg_{leg}_two_joint_controller"


def leg_angles(gait, leg, phase, vx, vy, wz, step_height):
    '''(coxa, femur, tibia) of one leg at a phase of a gait.'''
    tau = (phase - gait.offsets[leg]) % 1.0
    return inverse_kinematics(*body_to_leg_local(leg, *gait.foot_target(tau, MOUNTS[leg], vx, vy, wz, step_height)))


def standing_angles(leg):
    return leg_angles(GAITS["idle_standing"], leg, 0.0, 0.0, 0.0, 0.0, 0.0)


def split_joint(name):
    '''"femur_joint_rf" -> ("femur", "rf").'''
    joint, _, leg = name.split("_")
    return joint, leg


def healthy_joints(joint):
    '''The leg's two other joints, in the order the two-joint controller takes them.'''
    return [other for other in JOINTS if other != joint]
