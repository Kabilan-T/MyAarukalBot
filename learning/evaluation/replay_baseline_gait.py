#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The healthy robot walks the baseline wave gait on six legs. Usage: replay_baseline_gait.py [--view]'''

import argparse
import os
import sys

import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from episode_log import EpisodeLog, add_walk_arguments, open_viewer  # noqa: E402
from gait import CONTROL_HZ, FAULT_GAIT, GAIT, GAITS, joint_targets  # noqa: E402
from robot import load, substeps  # noqa: E402

SETTLE_SECONDS = 1.0


def walk(model, data, command, seconds, broken=None, viewer=None):
    '''Baseline wave gait. With faulty legs it is slower, and they are lifted as it starts.'''
    steps = substeps(model)
    gait = FAULT_GAIT if broken else GAIT
    log = EpisodeLog(command, broken, viewer)

    def targets(phase, *velocity, walked=0.0):
        angles = joint_targets(gait, phase, *velocity)
        return broken.apply(angles, walked) if broken else angles

    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[7:] = data.ctrl[:] = targets(0.0, 0.0, 0.0, 0.0)
    mujoco.mj_step(model, data, int(SETTLE_SECONDS * CONTROL_HZ) * steps)
    phase = 0.0
    for i in range(int(seconds * CONTROL_HZ)):
        phase = (phase + GAITS[gait].cycle_hz / CONTROL_HZ) % 1.0
        data.ctrl[:] = targets(phase, *command, walked=(i + 1) / CONTROL_HZ)
        mujoco.mj_step(model, data, steps)
        if not log.record(data):
            break
    return log


def main():
    parser = argparse.ArgumentParser()
    add_walk_arguments(parser)
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()

    model, data = load()
    with open_viewer(model, data, args.view) as viewer:
        log = walk(model, data, (args.vx, args.vy, args.wz), args.seconds, viewer=viewer)
    print("baseline gait:", log.summary())


if __name__ == "__main__":
    main()
