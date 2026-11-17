#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The slow wave gait with one or two faulty legs, as the policy learned it. No ROS in here. Everything must match learning/envs/env.py.'''

import copy
import math

import numpy as np
from aarukal_kinematics.body_frame import MOUNTS, body_to_leg_local
from aarukal_kinematics.leg_kinematics import inverse_kinematics
from aarukal_kinematics.safe_pose import safe_pose
from aarukal_locomotion.gaits import GAITS

from aarukal_fault_tolerance.legs import JOINTS, LEGS, standing_angles

GAIT = copy.copy(GAITS["wave"])
GAIT.cycle_hz = 1 / 3
STEP_HEIGHT = 0.04  # m, as in gait_engine
LIFT_SECONDS = 1.5  # the faulty legs are lifted while the robot starts to walk
FADE_SECONDS = 3.0  # the joint corrections and the speed of the body grow from 0
PLACE_SCALE = 0.15  # m, how far a foot may be moved from where it stands normally
PLACE_SPEED = 0.15  # m/s, only while the leg swings
BODY_SCALE = 0.1  # m, how far the body may be moved over the feet
BODY_SPEED = 0.1  # m/s
MAX_TURN = math.radians(80.0)  # of a shoulder, when a foot is moved to another place
REACH = (0.045, 0.125)  # m, foot from its shoulder
JOINT_LIMIT = 2.6179939
ACTIONS = 18 + 2 * len(LEGS) + 2  # joint corrections, places of the feet, place of the body
OBS_SIZE = 18 + 18 + 3 + 3 + 18 + 2 + 3 + 18 + ACTIONS + 1 + 2 * len(LEGS) + 2

STAND = np.array([angle for leg in LEGS for angle in standing_angles(leg)])
STANDING_FEET = {leg: np.array(GAITS["idle_standing"].foot_target(0.0, MOUNTS[leg], 0.0, 0.0, 0.0, 0.0)[:2]) for leg in LEGS}

# The mirror image of the robot: left and right legs swapped, sideways and shoulder angles negative
OTHER_SIDE = [LEGS.index({"r": "l", "l": "r"}[leg[0]] + leg[1]) for leg in LEGS]


def mirror_joints(values):
    return (values.reshape(-1, 3)[OTHER_SIDE] * (-1.0, 1.0, 1.0)).ravel()


def mirror_places(values):
    '''The feet and then the body, each (x, y).'''
    return (values.reshape(-1, 2)[[*OTHER_SIDE, len(LEGS)]] * (1.0, -1.0)).ravel()


def mirror_action(action):
    return np.concatenate([mirror_joints(action[:18]), mirror_places(action[18:])])


def towards(now, goal, most):
    '''One step towards the goal, at most so long.'''
    way = goal - now
    return now + way * min(1.0, most / max(np.linalg.norm(way), 1e-9))


def place_for(leg, wanted):
    '''The nearest place to stand the leg can reach, as (x, y) from its standing foot.'''
    mount = np.array(MOUNTS[leg][:2])
    x, y = STANDING_FEET[leg] + wanted - mount
    outwards = math.atan2(mount[1], mount[0])
    turn = (math.atan2(y, x) - outwards + math.pi) % (2 * math.pi) - math.pi
    heading, reach = outwards + np.clip(turn, -MAX_TURN, MAX_TURN), np.clip(math.hypot(x, y), *REACH)
    return mount + reach * np.array([math.cos(heading), math.sin(heading)]) - STANDING_FEET[leg]


def heading_of(orientation):
    x, y, z, w = orientation
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class LegFaultGait:
    '''faults is {leg: its broken joint}, at most one leg on each side. angles are the 18 joint angles when they broke.
    Without a policy it is the plain slow wave.'''

    def __init__(self, faults, angles, policy=None):
        self.policy = policy
        self.faults = dict(faults)
        self.stuck = [3 * LEGS.index(leg) + JOINTS.index(joint) for leg, joint in self.faults.items()]
        self.lifts = {}  # leg: its angles on the floor and in the safe pose
        for leg, joint in self.faults.items():
            i = 3 * LEGS.index(leg)
            start = np.array(angles[i:i + 3], dtype=float)
            self.lifts[leg] = start, np.array(safe_pose(JOINTS.index(joint), start, STAND[i:i + 3]))
        row = {leg[0]: LEGS.index(leg) % 3 for leg in self.faults}
        self.mirrored = row.get("l", 3) < row.get("r", 3)  # the policy always sees the fault further in front on the right

        self.seconds, self.phase = 0.0, 0.0
        self.command = np.zeros(3)
        self.heading, self.off_course = None, 0.0
        self.places, self.body_place, self.goals = {leg: np.zeros(2) for leg in LEGS}, np.zeros(2), {}
        self.last_action = np.zeros(ACTIONS)
        self.nominal = STAND
        self.nominal = self._gait_targets()  # also the pose to start walking from

    def step(self, angles, speeds, orientation, gyro, command, dt):
        '''The next 18 joint targets. orientation is a quaternion (x, y, z, w), command is vx, vy in m/s and wz in rad/s.'''
        heading = heading_of(orientation)
        if self.heading is not None:
            turned = (heading - self.heading + math.pi) % (2 * math.pi) - math.pi
            self.off_course += turned - self.command[2] * dt
        self.heading, self.command = heading, np.array(command, dtype=float)

        action = np.zeros(ACTIONS)
        if self.policy is not None:
            action = self.policy.act(self._observe(np.asarray(angles), np.asarray(speeds), orientation, np.asarray(gyro)))
            if self.mirrored:
                action = mirror_action(action)
        self.phase = (self.phase + dt * GAIT.cycle_hz) % 1.0
        self.seconds += dt
        self._move(action, dt)
        self.nominal = self._gait_targets()
        corrections = self._fade() * self.policy.action_scale * action[:18] if self.policy is not None else 0.0
        self.last_action = action
        return self._lift(np.clip(self.nominal + corrections, -JOINT_LIMIT, JOINT_LIMIT))

    def _fade(self):
        return min(1.0, self.seconds / FADE_SECONDS)

    def _move(self, action, dt):
        '''Feet move to their new places while they swing, the body moves all the time.'''
        most = PLACE_SPEED * dt
        for leg, wanted in zip(LEGS, action[18:30].reshape(-1, 2)):
            if (self.phase - GAIT.offsets[leg]) % 1.0 < GAIT.duty_factor:  # it stands
                self.goals.pop(leg, None)
                continue
            goal = self.goals.setdefault(leg, place_for(leg, PLACE_SCALE * wanted))  # chosen once, as the foot lifts
            way = towards(self.places[leg], goal, most) - self.body_place
            self.places[leg] = towards(self.places[leg], place_for(leg, way) + self.body_place, most)  # around the shoulder, not under it
        self.body_place = towards(self.body_place, BODY_SCALE * action[30:], self._fade() * BODY_SPEED * dt)

    def _gait_targets(self):
        targets = np.array(self.nominal, dtype=float)
        for i, leg in enumerate(LEGS):
            tau = (self.phase - GAIT.offsets[leg]) % 1.0
            x, y, z = GAIT.foot_target(tau, MOUNTS[leg], *self.command, STEP_HEIGHT)
            dx, dy = self.places[leg] - self.body_place
            solution = inverse_kinematics(*body_to_leg_local(leg, x + dx, y + dy, z))
            if solution is not None:  # else the leg cannot reach its foot and stays
                targets[3 * i:3 * i + 3] = solution
        return self._lift(targets)

    def _lift(self, targets):
        '''The targets, with the faulty legs on their way to the safe pose.'''
        share = min(1.0, self.seconds / LIFT_SECONDS)
        for leg, (start, end) in self.lifts.items():
            i = 3 * LEGS.index(leg)
            targets[i:i + 3] = start + (end - start) * share
        return targets

    def _observe(self, angles, speeds, orientation, gyro):
        x, y, z, w = orientation
        down = np.array([-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y))])  # gravity seen from the body
        nominal, phase, command, stuck = self.nominal, self.phase, self.command, self.stuck
        action, off_course, places = self.last_action, self.off_course, np.concatenate([*self.places.values(), self.body_place])
        if self.mirrored:
            angles, nominal = (STAND + mirror_joints(a - STAND) for a in (angles, nominal))
            speeds, action, places = mirror_joints(speeds), mirror_action(action), mirror_places(places)
            down, gyro, command = down * (1, -1, 1), gyro * (-1, 1, -1), command * (1, -1, -1)
            stuck = [3 * OTHER_SIDE[i // 3] + i % 3 for i in stuck]
            phase, off_course = phase + 0.5, -off_course  # the wave steps left and right half a cycle apart
        broken = np.zeros(18)
        broken[stuck] = 1.0
        return np.concatenate([
            angles - STAND,
            speeds * 0.1,
            down,
            gyro * 0.5,
            nominal - STAND,
            [math.sin(2 * math.pi * phase), math.cos(2 * math.pi * phase)],
            command * (20.0, 20.0, 5.0),
            broken,
            action,
            [np.clip(off_course, -1.0, 1.0)],
            places * 10.0,
        ]).astype(np.float32)
