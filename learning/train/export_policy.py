#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Writes a trained policy as plain numpy arrays for five_leg_walk, and checks both give the same corrections. Usage: export_policy.py <run name>'''

import argparse
import os
import sys

import numpy as np
from stable_baselines3 import PPO

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.join(HERE, "..", "..", "aarukal_ws", "src", "aarukal_fault_tolerance")
sys.path.insert(0, os.path.join(HERE, "..", "envs"))
sys.path.insert(0, PACKAGE)

from env import ACTION_SCALE, ACTIONS, LegFaultEnv  # noqa: E402 (also puts the workspace's maths on the path)
from aarukal_fault_tolerance.policy import Policy, observation_vector  # noqa: E402

RUNS_DIR = os.path.join(HERE, "..", "runs")
CHECK_STEPS = 500
ROBOT_INPUTS = 101
TOLERANCE = 0.01  # MuJoCo's body rotation lags one 2 ms step behind the joints
LAYERS = ("mlp_extractor.policy_net.0", "mlp_extractor.policy_net.2", "action_net")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name")
    args = parser.parse_args()

    model = PPO.load(os.path.join(RUNS_DIR, args.name, "model.zip"), device="cpu")
    inputs = model.observation_space.shape[0]
    if inputs != ROBOT_INPUTS:
        sys.exit(f"this model has {inputs} inputs, but five_leg_walk builds {ROBOT_INPUTS}: it cannot move the feet yet")
    state = model.policy.state_dict()
    arrays = {"action_scale": np.array(ACTION_SCALE)}
    for i, layer in enumerate(LAYERS):
        arrays[f"weight_{i}"] = state[f"{layer}.weight"].numpy()
        arrays[f"bias_{i}"] = state[f"{layer}.bias"].numpy()
    path = os.path.abspath(os.path.join(PACKAGE, "policies", f"{args.name}.npz"))
    np.savez(path, **arrays)

    # The robot's own code must see and answer exactly what training did.
    policy, env = Policy(path), LegFaultEnv(mirror=False)
    obs, _ = env.reset(seed=0)
    worst_obs = worst_action = 0.0
    for _ in range(CHECK_STEPS):
        q = env.data.qpos[3:7]
        rebuilt = observation_vector(env.data.qpos[7:], env.data.qvel[6:], (q[1], q[2], q[3], q[0]), env.data.qvel[3:6],
                                     env.nominal, env.phase, env.command, env.broken.indices, env.last_action[:18])
        action = model.predict(obs[:inputs], deterministic=True)[0]
        worst_obs = max(worst_obs, np.abs(rebuilt - obs[:inputs]).max())
        worst_action = max(worst_action, np.abs(policy.act(rebuilt) - action).max())
        obs, _, done, timeout, _ = env.step(np.append(action, np.zeros(ACTIONS - 18)))
        if done or timeout:
            obs, _ = env.reset()
    print(f"saved {os.path.relpath(path)}\nlargest difference: input {worst_obs:.1e}, correction {worst_action:.1e}")
    sys.exit(bool(max(worst_obs, worst_action) > TOLERANCE))


if __name__ == "__main__":
    main()
