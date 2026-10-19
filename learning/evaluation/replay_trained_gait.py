#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''A trained model walks on five legs. Usage: replay_trained_gait.py --model runs/<name>/model.zip --fault femur_rf [--view]'''

import argparse
import os
import sys

from stable_baselines3 import PPO

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from env import FiveLegEnv  # noqa: E402
from episode_log import EpisodeLog, add_walk_arguments, open_viewer  # noqa: E402
from fault import add_fault_arguments, parse_fault  # noqa: E402
from gait import CONTROL_HZ  # noqa: E402


def replay(policy, env, command, seconds, fault, viewer=None):
    '''fault is (leg, joint, angles), see parse_fault.'''
    obs, _ = env.reset(options={"broken": fault, "command": command})
    log = EpisodeLog(command, env.broken, viewer)
    for _ in range(int(seconds * CONTROL_HZ)):
        obs = env.step(policy.predict(obs, deterministic=True)[0])[0]
        if not log.record(env.data):
            break
    return log


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, help="path to the trained model.zip")
    add_fault_arguments(parser)
    add_walk_arguments(parser)
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()

    policy, env = PPO.load(args.model, device="cpu"), FiveLegEnv()
    with open_viewer(env.model, env.data, args.view) as viewer:
        log = replay(policy, env, (args.vx, args.vy, args.wz), args.seconds, parse_fault(args.fault, args.angle), viewer)
    print(f"trained gait, {args.fault} broken:", log.summary())


if __name__ == "__main__":
    main()
