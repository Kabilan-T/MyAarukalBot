#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Gymnasium environment: the slow wave gait with one or two faulty legs. The policy moves the feet and the body to a good place and adds small joint corrections.
env.py --check tests that zero actions walk exactly like evaluation/replay_baseline_gait_leg_fault.py.'''

import argparse
import inspect
import os
import sys
import zlib

import gymnasium as gym
import mujoco
import numpy as np

from fault import FAULTS, LEG_PAIRS, LIFT_SECONDS, STAND, FaultyLegs, parse_fault, place, random_leg_angles
from gait import CONTROL_HZ, FAULT_GAIT, GAIT, GAITS, JOINTS, LEGS, is_swinging, joint_targets, place_for, support_margin
from robot import body_velocity, load, substeps, tilt, touches_itself, yaw

HERE = os.path.dirname(os.path.abspath(__file__))
EPISODE_STEPS = 1000  # 20 s
SETTLE_STEPS = 50
ACTION_SCALE = 0.3  # rad, largest correction to a gait target
PLACE_SCALE = 0.15  # m, how far a foot may be moved from where it stands normally
PLACE_SPEED = 0.15  # m/s, only while the leg swings
BODY_SCALE = 0.1  # m, how far the body may be moved over the feet
BODY_SPEED = 0.1  # m/s
FADE_SECONDS = 3.0  # the joint corrections and the speed of the body grow from 0, so walking starts without a jump
ACTIONS = 18 + 2 * len(LEGS) + 2  # joint corrections, places of the feet, place of the body
JOINT_LIMIT = 2.6179939
FALLEN_TILT_DEG = 45.0

# Differences between simulators the policy has to cope with, new in every episode
FRICTION = (0.7, 1.4)  # factors
MASS = (0.9, 1.15)
MOTOR_STRENGTH = (0.8, 1.0)
MOTOR_GAIN = (0.85, 1.15)
MAX_DELAY = 0.02  # s, before a command reaches the joints

COMMAND_LOW = (-0.015, -0.015, -0.06)  # vx, vy m/s, wz rad/s
COMMAND_HIGH = (0.02, 0.015, 0.06)
FORWARD_SHARE = 0.4  # episodes that only walk straight ahead
IDLE_SHARE = 0.1  # episodes that stand still
TWO_LEGS_SHARE = 0.7  # episodes with two faulty legs instead of one
BOTH_FRONT_SHARE = 0.16  # of those, always both front legs, the hardest to learn. With the random ones every fourth

MOVED_START_SHARE = 0.5  # training episodes that begin with the feet and the body in random places, so that good ones are seen early
MOVED_TOGETHER = 0.12  # m, all feet forwards or backwards
MOVED_EACH = 0.05  # m, each foot on its own

# Reward: 500 per episode is perfect. A fall ends the episode and loses the rest
PERFECT_EPISODE = 500.0
BALANCE_WEIGHT = 0.35
STRAIGHT_WEIGHT = 0.25
SPEED_WEIGHT = 0.25
LEVEL_WEIGHT = 0.15
CHANGE_WEIGHT = 0.0025
TOUCH_WEIGHT = 0.3  # taken off while legs touch each other or the body
FAST_WEIGHT = 0.05  # taken off for each rad/s a joint is faster than this:
FAST = 3.5  # rad/s, the plain slow wave stays below
FULL_BALANCE = 0.015  # m the centre of gravity is inside the feet on the floor, fewer points down to the edge
NEAR_SHARE = 0.3  # of the balance points, for coming close to the feet from outside. The rest needs the faulty legs off the floor
NEAR = 0.08  # m outside, here they have fallen to 0
TOUCHING = 0.002  # m, a foot below this counts as on the floor. Standing it is at -0.001
HALF_STRAIGHT_DEG = 8.0  # off course, here half of the points are left
HALF_LEVEL_DEG = 5.0
HALF_SPEED = 0.4  # of the command
SLOWEST = 0.01  # m/s, a slower command counts as this one
SMOOTHING_SECONDS = 0.5  # speed is not judged at every instant
OBS_SIZE = 18 + 18 + 3 + 3 + 18 + 2 + 3 + 18 + ACTIONS + 1 + 2 * len(LEGS) + 2

# The mirror image of the robot: left and right legs swapped, sideways and shoulder angles negative
OTHER_SIDE = [LEGS.index({"r": "l", "l": "r"}[leg[0]] + leg[1]) for leg in LEGS]


def mirror_joints(values):
    return (values.reshape(-1, 3)[OTHER_SIDE] * (-1.0, 1.0, 1.0)).ravel()


def mirror_places(values):
    '''The feet and then the body, each (x, y).'''
    return (values.reshape(-1, 2)[[*OTHER_SIDE, len(LEGS)]] * (1.0, -1.0)).ravel()


def mirror_action(action):
    return np.concatenate([mirror_joints(action[:18]), mirror_places(action[18:])])


def points(error, half):
    '''1 without error, 0.5 at half, and never quite 0, so that less error always pays.'''
    return 1.0 / (1.0 + (error / half) ** 2)


def observation_vector(joint_pos, joint_vel, gravity, gyro, nominal, phase, command, broken_indices, last_action, off_course, places):
    '''The one place that builds the policy input. The ROS node must build exactly the same.
    The first 101 inputs are those of the older models, which only made joint corrections.'''
    broken = np.zeros(18)
    broken[broken_indices] = 1.0
    return np.concatenate([
        joint_pos - STAND,
        joint_vel * 0.1,
        gravity,
        gyro * 0.5,
        nominal - STAND,
        [np.sin(2 * np.pi * phase), np.cos(2 * np.pi * phase)],
        [command[0] * 20.0, command[1] * 20.0, command[2] * 5.0],
        broken,
        last_action,
        [np.clip(off_course, -1.0, 1.0)],
        places * 10.0,
    ]).astype(np.float32)


def towards(now, goal, most):
    '''One step towards the goal, at most so long.'''
    way = goal - now
    return now + way * min(1.0, most / max(np.linalg.norm(way), 1e-9))


class LegFaultEnv(gym.Env):
    metadata = {"render_modes": []}

    '''The policy always sees the faulty leg, or the one further in front, on the right: other faults are shown mirrored.'''

    def __init__(self, vary=False, mirror=True):
        self.mirror = mirror
        self.healthy_only = False
        self.model, self.data = load()
        self.vary = vary
        self.delay = 0
        names = ("geom_friction", "body_mass", "body_inertia", "actuator_forcerange", "actuator_gainprm", "actuator_biasprm")
        self.normal = {name: getattr(self.model, name).copy() for name in names}
        self.substeps = substeps(self.model)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(ACTIONS,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)

    def without_faults(self, wanted):
        '''From the next episode on: the healthy robot with its normal wave gait, for comparison.'''
        self.healthy_only = wanted

    def reset(self, seed=None, options=None):
        '''options may fix "faults" (see parse_fault) and "command".'''
        super().reset(seed=seed)
        options = options or {}
        faults = [] if self.healthy_only else options.get("faults") or self._random_faults()
        self.gait = FAULT_GAIT if faults else GAIT
        command = options.get("command")
        self.command = np.array(self._random_command() if command is None else command, dtype=float)
        if self.vary:
            self._vary_model()
        self.broken = FaultyLegs(self.model, faults)
        row = {leg[0]: LEGS.index(leg) % 3 for leg in self.broken.legs}
        self.mirrored = self.mirror and row.get("l", 3) < row.get("r", 3)
        self.healthy = [leg for leg in LEGS if leg not in self.broken.legs]
        self.tips = [self.model.body(f"tip_{leg}").id for leg in self.healthy]

        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.phase, self.steps, self.goals = 0.0, 0, {}
        self.places, self.body_place = {leg: np.zeros(2) for leg in LEGS}, np.zeros(2)
        if self.vary and faults and self.np_random.random() < MOVED_START_SHARE:
            self._move_start()
        self.nominal = STAND
        self.nominal = self._gait_targets((0.0, 0.0, 0.0))
        place(self.data, self.nominal)
        self._simulate(SETTLE_STEPS)
        self.last_action = np.zeros(ACTIONS, dtype=np.float32)
        self.smooth = np.zeros(2)
        self.heading, self.off_course = yaw(self.data), 0.0
        self.sums = np.zeros(6)  # vx, vy, tilt, balance, reward, touching
        self.fastest = 0.0
        self.largest_tilt = 0.0
        self.tilts = []
        self.asked_place, self.asked_heading = self.data.qpos[:2].copy(), self.heading
        return self._observe(), {}

    def _move_start(self):
        together = self.np_random.uniform(-MOVED_TOGETHER, MOVED_TOGETHER)
        for leg in self.healthy:
            self.places[leg] = place_for(leg, (together, 0.0) + self.np_random.uniform(-MOVED_EACH, MOVED_EACH, 2))
        self.body_place = self.np_random.uniform(-BODY_SCALE / 2, BODY_SCALE / 2, 2)

    def _vary_model(self):
        def scaled(name, factor):
            getattr(self.model, name)[:] = self.normal[name] * factor

        random = self.np_random.uniform
        mass, gain = random(*MASS), random(*MOTOR_GAIN)
        scaled("geom_friction", random(*FRICTION))
        scaled("body_mass", mass)
        scaled("body_inertia", mass)
        scaled("actuator_forcerange", random(*MOTOR_STRENGTH))
        self.model.actuator_gainprm[:, 0] = self.normal["actuator_gainprm"][:, 0] * gain
        self.model.actuator_biasprm[:, 1] = self.normal["actuator_biasprm"][:, 1] * gain
        self.delay = self.np_random.integers(round(MAX_DELAY / self.model.opt.timestep) + 1)
        mujoco.mj_setConst(self.model, self.data)

    def _random_faults(self):
        if self.np_random.random() < TWO_LEGS_SHARE:
            legs = self.np_random.choice(LEGS[:3]), self.np_random.choice(LEGS[3:])
            if self.np_random.random() < BOTH_FRONT_SHARE:
                legs = "rf", "lf"
        else:
            legs = [self.np_random.choice(LEGS)]
        return [(str(leg), str(self.np_random.choice(JOINTS)), random_leg_angles(self.np_random, leg)) for leg in legs]

    def _random_command(self):
        kind = self.np_random.random()
        if kind < IDLE_SHARE:
            return 0.0, 0.0, 0.0
        command = self.np_random.uniform(COMMAND_LOW, COMMAND_HIGH)
        if kind < IDLE_SHARE + FORWARD_SHARE:
            return abs(command[0]), 0.0, 0.0
        return command

    def _simulate(self, control_steps=1, targets=None):
        for i in range(control_steps * self.substeps):
            if targets is not None and i >= self.delay:
                self.data.ctrl[:] = targets
            mujoco.mj_step(self.model, self.data)
        if targets is not None:
            self.data.ctrl[:] = targets  # after the longest delay it arrives only now

    def _track(self):
        '''For the summary only: the tilt, and where the robot should be by now.'''
        self.tilts.append(np.degrees(tilt(self.data)))
        self.asked_heading += self.command[2] / CONTROL_HZ
        self.asked_place += self._asked_velocity() / CONTROL_HZ

    def _observe(self):
        rotation = self.data.xmat[self.model.body("base_link").id].reshape(3, 3)
        gravity = rotation.T @ np.array([0.0, 0.0, -1.0])
        angles, speeds, gyro, nominal, phase, command = self.data.qpos[7:], self.data.qvel[6:], self.data.qvel[3:6], self.nominal, self.phase, self.command
        broken, action, off_course, places = self.broken.indices, self.last_action, self.off_course, np.concatenate([*self.places.values(), self.body_place])
        if self.mirrored:
            angles, nominal = (STAND + mirror_joints(a - STAND) for a in (angles, nominal))
            speeds, action, places = mirror_joints(speeds), mirror_action(action), mirror_places(places)
            gravity, gyro, command = gravity * (1, -1, 1), gyro * (-1, 1, -1), command * (1, -1, -1)
            broken = [3 * OTHER_SIDE[i // 3] + i % 3 for i in broken]
            phase, off_course = phase + 0.5, -off_course  # the wave steps left and right half a cycle apart
        return observation_vector(angles, speeds, gravity, gyro, nominal, phase, command, broken, action, off_course, places)

    def _move(self, action):
        '''Feet move to their new places while they swing, the body moves all the time. Returns the body's speed over the feet.'''
        for leg, wanted in zip(LEGS, action[18:30].reshape(-1, 2)):
            if not is_swinging(leg, self.phase):
                self.goals.pop(leg, None)
                continue
            goal = self.goals.setdefault(leg, place_for(leg, PLACE_SCALE * wanted))  # chosen once, as the foot lifts
            most = PLACE_SPEED / CONTROL_HZ
            way = towards(self.places[leg], goal, most) - self.body_place
            self.places[leg] = towards(self.places[leg], place_for(leg, way) + self.body_place, most)  # around the shoulder, not under it
        self._track()
        before, self.body_place = self.body_place, towards(self.body_place, BODY_SCALE * action[30:], self._fade() * BODY_SPEED / CONTROL_HZ)
        return (self.body_place - before) * CONTROL_HZ

    def _fade(self):
        return min(1.0, self.steps / (FADE_SECONDS * CONTROL_HZ))

    def _gait_targets(self, command):
        moved = {leg: place - self.body_place for leg, place in self.places.items()}
        targets = joint_targets(self.gait, self.phase, *command, moved=moved)
        reached = [old if new is None else new for new, old in zip(targets, self.nominal)]
        return self.broken.apply(reached, self.steps / CONTROL_HZ)

    def _balance(self):
        '''Two numbers from 0 to 1: how safely the centre of gravity is inside the healthy feet on the floor, 0 while the robot leans
        on its faulty legs, and how near it is to the feet that should be standing.'''
        centre = self.data.subtree_com[0][:2]
        standing = [self.data.xpos[tip][:2] for leg, tip in zip(self.healthy, self.tips) if not is_swinging(leg, self.phase)]
        near = float(np.clip(1.0 + support_margin(centre, standing) / NEAR, 0.0, 1.0))
        feet = [self.data.xpos[tip][:2] for tip in self.tips if self.data.xpos[tip][2] < TOUCHING]
        if len(feet) < 3 or self.steps > LIFT_SECONDS * CONTROL_HZ and self.broken.touches_floor(self.data):
            return 0.0, near
        return float(np.clip(support_margin(centre, feet) / FULL_BALANCE, 0.0, 1.0)), near

    def step(self, action):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)
        if self.mirrored:
            action = mirror_action(action).astype(np.float32)
        self.phase = (self.phase + GAITS[self.gait].cycle_hz / CONTROL_HZ) % 1.0
        self.steps += 1
        shifting = self._move(action)
        self.nominal = self._gait_targets(self.command)
        corrected = np.clip(self.nominal + self._fade() * ACTION_SCALE * action[:18], -JOINT_LIMIT, JOINT_LIMIT)
        self._simulate(targets=self.broken.apply(corrected, self.steps / CONTROL_HZ))

        velocity = body_velocity(self.data)
        self.smooth += (velocity - shifting - self.smooth) / (SMOOTHING_SECONDS * CONTROL_HZ)  # without the shifts from foot to foot
        turned = (yaw(self.data) - self.heading + np.pi) % (2 * np.pi) - np.pi
        self.heading = yaw(self.data)
        self.off_course += turned - self.command[2] / CONTROL_HZ
        leaning = np.degrees(tilt(self.data))
        fell = leaning > FALLEN_TILT_DEG
        speed_error = np.linalg.norm(self.smooth - self.command[:2]) / max(np.linalg.norm(self.command[:2]), SLOWEST)

        balance, near = self._balance()
        reward = BALANCE_WEIGHT * (NEAR_SHARE * near + (1.0 - NEAR_SHARE) * balance)
        reward += STRAIGHT_WEIGHT * points(np.degrees(self.off_course), HALF_STRAIGHT_DEG)
        reward += SPEED_WEIGHT * points(speed_error, HALF_SPEED)
        reward += LEVEL_WEIGHT * points(leaning, HALF_LEVEL_DEG)
        reward -= CHANGE_WEIGHT * np.sum((action - self.last_action) ** 2)
        touching, speeds = touches_itself(self.data), np.abs(self.data.qvel[6:])
        reward -= TOUCH_WEIGHT * touching + FAST_WEIGHT * np.sum(np.maximum(speeds - FAST, 0.0))
        reward *= PERFECT_EPISODE / EPISODE_STEPS
        self.last_action = action
        self.sums += (*velocity, leaning, balance, reward, touching)
        self.fastest = max(self.fastest, speeds.max())
        self.largest_tilt = max(self.largest_tilt, leaning)

        done, timeout = bool(fell), self.steps >= EPISODE_STEPS
        info = {"summary": self._summary(done)} if done or timeout else {}
        return self._observe(), float(reward), done, timeout, info

    def _asked_velocity(self):
        c, s = np.cos(self.asked_heading), np.sin(self.asked_heading)
        return np.array([[c, -s], [s, c]]) @ self.command[:2]

    def _drift(self):
        '''How far in m the robot is to the side of the path it was asked to walk. Being too slow does not count.'''
        away, velocity = self.data.qpos[:2] - self.asked_place, self._asked_velocity()
        speed = np.linalg.norm(velocity)
        if speed < 1e-4:
            return np.linalg.norm(away)
        return abs(away[0] * velocity[1] - away[1] * velocity[0]) / speed

    def _summary(self, fell):
        '''Episode averages; off_course and drift are where the episode ended.'''
        mean = self.sums / self.steps
        return {
            "faulty_legs": len(self.broken.broken),
            "reward": float(self.sums[4]),
            "balance_percent": 100.0 * float(mean[3]),
            "off_course": float(np.degrees(abs(self.off_course))),
            "speed_error": 1000.0 * float(np.hypot(*(mean[:2] - self.command[:2]))),
            "tilt": float(mean[2]),
            "tilt_95": float(np.percentile(self.tilts, 95)),
            "largest_tilt": float(self.largest_tilt),
            "drift": 100.0 * float(self._drift()),
            "touch_percent": 100.0 * float(mean[5]),
            "fastest_joint": float(self.fastest),
            "fall_percent": 100.0 * fell,
        }


def reward_rules():
    '''Saved with each training run. Rewards of two runs can only be compared if these are equal.'''
    names = ("BALANCE_WEIGHT", "STRAIGHT_WEIGHT", "SPEED_WEIGHT", "LEVEL_WEIGHT", "CHANGE_WEIGHT", "TOUCH_WEIGHT", "FAST_WEIGHT", "FAST", "FULL_BALANCE", "NEAR_SHARE", "NEAR", "TOUCHING",
             "HALF_STRAIGHT_DEG", "HALF_LEVEL_DEG", "HALF_SPEED", "SLOWEST", "SMOOTHING_SECONDS", "PERFECT_EPISODE", "EPISODE_STEPS")
    return {**{name: globals()[name] for name in names}, "formula": zlib.crc32((inspect.getsource(LegFaultEnv.step) + inspect.getsource(LegFaultEnv._balance) + inspect.getsource(points)).encode())}


def check():
    from gymnasium.utils.env_checker import check_env
    sys.path.insert(0, os.path.join(HERE, "..", "evaluation"))
    from replay_baseline_gait import SETTLE_SECONDS, walk

    check_env(LegFaultEnv(), skip_render_check=True)
    env, (model, data) = LegFaultEnv(), load()
    assert SETTLE_STEPS == SETTLE_SECONDS * CONTROL_HZ
    command = (0.025, 0.0, 0.0)
    rng = np.random.default_rng(1)
    worst = 0.0
    names = FAULTS + LEG_PAIRS
    for name in names:
        faults = [(leg, joint, random_leg_angles(rng, leg)) for leg, joint, _ in parse_fault(name)]
        walk(model, data, command, EPISODE_STEPS / CONTROL_HZ, FaultyLegs(model, faults))
        env.reset(options={"faults": faults, "command": command})
        for _ in range(EPISODE_STEPS):
            if env.step(np.zeros(ACTIONS))[2]:
                break
        worst = max(worst, np.abs(env.data.qpos - data.qpos).max())
    print(f"largest difference to the baseline gait over {len(names)} faults after {EPISODE_STEPS / CONTROL_HZ:.0f} s: {worst:.1e}  {'ok' if worst < 1e-9 else 'FAILED'}")
    sys.exit(bool(worst >= 1e-9))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    if parser.parse_args().check:
        check()
    parser.print_help()


if __name__ == "__main__":
    main()
