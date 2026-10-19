#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Gymnasium environment: plain wave on five legs with one joint broken, and the policy adds small joint corrections on top.
env.py --check tests that zero corrections walk exactly like evaluation/replay_baseline_gait_leg_fault.py.'''

import argparse
import os
import sys

import gymnasium as gym
import mujoco
import numpy as np

from fault import STAND, BrokenJoint, place, random_leg_angles
from gait import CONTROL_HZ, GAIT, GAITS, JOINTS, LEGS, joint_targets
from robot import body_velocity, load, substeps, tilt

HERE = os.path.dirname(os.path.abspath(__file__))
EPISODE_STEPS = 500  # 10 s
SETTLE_STEPS = 50
ACTION_SCALE = 0.3  # rad, largest correction to a gait target
JOINT_LIMIT = 2.6179939
FALLEN_TILT_DEG = 45.0

# Differences between simulators the policy has to cope with, new in every episode
FRICTION = (0.7, 1.4)  # factors
MASS = (0.9, 1.15)
MOTOR_STRENGTH = (0.8, 1.0)
MOTOR_GAIN = (0.85, 1.15)
MAX_DELAY = 0.02  # s, before a command reaches the joints

COMMAND_LOW = (-0.03, -0.03, -0.2)  # vx, vy m/s, wz rad/s
COMMAND_HIGH = (0.06, 0.03, 0.2)
FORWARD_SHARE = 0.4  # episodes that only walk straight ahead
IDLE_SHARE = 0.1  # episodes that stand still

SMOOTHING_SECONDS = 0.5  # speed is judged over about a step, not at every instant
SPEED_SIGMA = 0.02  # m/s
TURN_SIGMA = 0.05  # rad/s
SPEED_WEIGHT = 1.0
TURN_WEIGHT = 0.5
TILT_WEIGHT = 3.0
CHANGE_WEIGHT = 0.01
TOUCH_PENALTY = 0.5
FALL_PENALTY = 10.0
OBS_SIZE = 18 + 18 + 3 + 3 + 18 + 2 + 3 + 18 + 18


def observation_vector(joint_pos, joint_vel, gravity, gyro, nominal, phase, command, broken_index, last_action):
    '''The one place that builds the policy input. The ROS node must build exactly the same.'''
    broken = np.zeros(18)
    broken[broken_index] = 1.0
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
    ]).astype(np.float32)


class FiveLegEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, vary=False):
        self.model, self.data = load()
        self.vary = vary
        self.delay = 0
        names = ("geom_friction", "body_mass", "body_inertia", "actuator_forcerange", "actuator_gainprm", "actuator_biasprm")
        self.normal = {name: getattr(self.model, name).copy() for name in names}
        self.substeps = substeps(self.model)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(18,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_SIZE,), dtype=np.float32)

    def reset(self, seed=None, options=None):
        '''options may fix "broken" (leg, joint, angles) and "command".'''
        super().reset(seed=seed)
        options = options or {}
        leg, joint, angles = options.get("broken") or self._random_break()
        command = options.get("command")
        self.command = np.array(self._random_command() if command is None else command, dtype=float)
        if self.vary:
            self._vary_model()
        self.broken = BrokenJoint(self.model, leg, joint, angles)
        self.broken_index = 3 * LEGS.index(leg) + JOINTS.index(joint)

        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.phase = 0.0
        self.nominal = self.broken.apply(joint_targets(GAIT, 0.0, 0.0, 0.0, 0.0))
        place(self.data, self.nominal)
        self._simulate(SETTLE_STEPS)
        self.steps = 0
        self.last_action = np.zeros(18, dtype=np.float32)
        self.smooth = np.zeros(3)
        self.sums = np.zeros(5)  # vx, vy, wz, tilt, touching
        return self._observe(), {}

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

    def _random_break(self):
        leg = LEGS[self.np_random.integers(len(LEGS))]
        return leg, JOINTS[self.np_random.integers(len(JOINTS))], random_leg_angles(self.np_random, leg)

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

    def _observe(self):
        rotation = self.data.xmat[self.model.body("base_link").id].reshape(3, 3)
        gravity = rotation.T @ np.array([0.0, 0.0, -1.0])
        return observation_vector(self.data.qpos[7:], self.data.qvel[6:], gravity, self.data.qvel[3:6],
                                  self.nominal, self.phase, self.command, self.broken_index, self.last_action)

    def step(self, action):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)
        if np.any(np.abs(self.command) > 1e-4):
            self.phase = (self.phase + GAITS[GAIT].cycle_hz / CONTROL_HZ) % 1.0
        self.nominal = self.broken.apply(joint_targets(GAIT, self.phase, *self.command))
        corrected = np.clip(self.nominal + ACTION_SCALE * action, -JOINT_LIMIT, JOINT_LIMIT)
        self._simulate(targets=self.broken.apply(corrected))
        self.steps += 1

        motion = np.append(body_velocity(self.data), self.data.qvel[5])
        self.smooth += (motion - self.smooth) / (SMOOTHING_SECONDS * CONTROL_HZ)
        leaning = tilt(self.data)
        touching = self.broken.touches_floor(self.data)
        fell = np.degrees(leaning) > FALLEN_TILT_DEG
        error = self.smooth - self.command

        reward = SPEED_WEIGHT * np.exp(-(error[0] ** 2 + error[1] ** 2) / SPEED_SIGMA ** 2)
        reward += TURN_WEIGHT * np.exp(-error[2] ** 2 / TURN_SIGMA ** 2)
        reward -= TILT_WEIGHT * leaning + CHANGE_WEIGHT * np.sum((action - self.last_action) ** 2)
        reward -= TOUCH_PENALTY * touching + FALL_PENALTY * fell
        self.last_action = action
        self.sums += (*motion, leaning, touching)

        done, timeout = bool(fell), self.steps >= EPISODE_STEPS
        info = {"summary": self._summary(done)} if done or timeout else {}
        return self._observe(), float(reward), done, timeout, info

    def _summary(self, fell):
        '''Episode averages, under the names the progress page reads.'''
        mean = self.sums / self.steps
        return {
            "fall_percent": 100.0 * fell,
            "speed_error": 1000.0 * float(np.hypot(*(mean[:2] - self.command[:2]))),
            "drift": float(np.degrees(abs(mean[2] - self.command[2]))),
            "tilt": float(np.degrees(mean[3])),
            "leg_contact_percent": 100.0 * float(mean[4]),
        }


def check():
    from gymnasium.utils.env_checker import check_env
    sys.path.insert(0, os.path.join(HERE, "..", "evaluation"))
    from replay_baseline_gait import SETTLE_SECONDS, walk

    check_env(FiveLegEnv(), skip_render_check=True)
    env, (model, data) = FiveLegEnv(), load()
    assert SETTLE_STEPS == SETTLE_SECONDS * CONTROL_HZ
    command = (0.05, 0.0, 0.0)
    rng = np.random.default_rng(1)
    worst = 0.0
    for leg in LEGS:
        for joint in JOINTS:
            angles = random_leg_angles(rng, leg)
            walk(model, data, command, EPISODE_STEPS / CONTROL_HZ, BrokenJoint(model, leg, joint, angles))
            env.reset(options={"broken": (leg, joint, angles), "command": command})
            for _ in range(EPISODE_STEPS):
                env.step(np.zeros(18))
            worst = max(worst, np.abs(env.data.qpos - data.qpos).max())
    print(f"largest difference to plain wave over all 18 joints after 10 s: {worst:.1e}  {'ok' if worst < 1e-9 else 'FAILED'}")
    sys.exit(bool(worst >= 1e-9))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    if parser.parse_args().check:
        check()
    parser.print_help()


if __name__ == "__main__":
    main()
