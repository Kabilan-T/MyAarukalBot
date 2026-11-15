#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Trains the walk with faulty legs with PPO. Usage: train.py [--steps 30000000] [--continue-from runs/<name>/model.zip]. Watch it with dashboard/serve.py'''

import argparse
import json
import os
import signal
import sys
import time
from collections import deque

os.environ.setdefault("OMP_NUM_THREADS", "1")  # the simulations need the cores

import numpy as np  # noqa: E402
from torch import nn  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback  # noqa: E402
from stable_baselines3.common.env_util import make_vec_env  # noqa: E402
from stable_baselines3.common.logger import configure  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from env import ACTIONS, LegFaultEnv, reward_rules  # noqa: E402

RUNS_DIR = os.path.join(HERE, "..", "runs")
NET_ARCH = [256, 256]
LOG_STD_INIT = -2.0  # start near zero corrections, i.e. near the plain wave
PLACES_LOG_STD_INIT = -1.0  # try larger changes of where the feet and the body are
GAMMA = 0.995  # a foot in a better place pays off only seconds later
N_STEPS = 4096  # for each environment, together about 32 episodes per update
BATCH_SIZE = 4096
LEARNING_RATE = 3e-4, 3e-5  # at the start and at the end
CONTINUED_RATE = 1e-4, 3e-5  # the same for a model that can already walk
TARGET_KL = 0.02  # an update stops early once the policy has changed this much
CHECKPOINT_EVERY = 250_000
BASELINE_EPISODES = 200
AVERAGE_OVER = 100  # episodes
GROUPS = {0: "healthy", 1: "one_leg", 2: "two_legs"}  # faulty legs


def averages(summaries):
    '''{"one_leg": {"reward": ...}, "two_legs": ...} from the episodes' summaries.'''
    result = {}
    for legs, group in GROUPS.items():
        chosen = [s for s in summaries if s["faulty_legs"] == legs]
        if chosen:
            result[group] = {key: float(np.mean([s[key] for s in chosen])) for key in chosen[0] if key != "faulty_legs"}
    return result


class WalkMetrics(BaseCallback):
    '''Adds the number of episodes and the environment's episode averages to progress.csv, separately for each number of faulty legs.'''

    def __init__(self):
        super().__init__()
        self.recent = {legs: deque(maxlen=AVERAGE_OVER) for legs in GROUPS}
        self.episodes = 0

    def _on_step(self):
        for info in self.locals["infos"]:
            if "summary" in info:
                self.recent[info["summary"]["faulty_legs"]].append(info["summary"])
                self.episodes += 1
        return True

    def _on_rollout_end(self):
        self.logger.record("walk/episodes", self.episodes)
        for group, values in averages([s for recent in self.recent.values() for s in recent]).items():
            for key, value in values.items():
                self.logger.record(f"{group}/{key}", value)


def make_env():
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C is handled by the main process
    return LegFaultEnv(vary=True)


def measure_baseline(env):
    '''Episodes with zero actions, with faults and with the healthy robot: the reference lines on the progress page.'''
    faulty = walk_without_model(env)
    env.env_method("without_faults", True)
    healthy = walk_without_model(env)
    env.env_method("without_faults", False)
    return averages(faulty + healthy)


def walk_without_model(env):
    env.reset()
    zeros = np.zeros((env.num_envs, ACTIONS), dtype=np.float32)
    summaries = []
    while len(summaries) < BASELINE_EPISODES:
        for info in env.step(zeros)[3]:
            if "summary" in info:
                summaries.append(info["summary"])
    return summaries


def write_json(path, value):
    with open(path, "w") as f:
        json.dump(value, f, indent=2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", default=time.strftime("trained_model_wave_gait_%Y-%m-%d_%H-%M"), help="results go to runs/<name>")
    parser.add_argument("--steps", type=int, default=30_000_000, help="1000 are one episode")
    parser.add_argument("--envs", type=int, default=8)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--continue-from", metavar="MODEL", help="a model.zip with the same inputs and actions, instead of starting with a new network")
    args = parser.parse_args()

    run_dir = os.path.abspath(os.path.join(RUNS_DIR, args.name))
    if os.path.exists(run_dir):
        parser.error(f"{run_dir} exists already, choose another name")
    os.makedirs(run_dir)
    write_json(os.path.join(run_dir, "config.json"), {"total_steps": args.steps, "envs": args.envs, "seed": args.seed, "pid": os.getpid(), "continued_from": args.continue_from,
                                                      "reward_rules": reward_rules()})

    env = make_vec_env(make_env, n_envs=args.envs, seed=args.seed, vec_env_cls=SubprocVecEnv)
    baseline = measure_baseline(env)
    write_json(os.path.join(run_dir, "baseline.json"), baseline)
    for group, values in baseline.items():
        print(f"no model, {group}:", {k: round(v, 2) for k, v in values.items()})

    env = VecNormalize(env, norm_obs=False, gamma=GAMMA)  # rewards at the size the optimiser likes, the progress page shows the real ones
    first, last = CONTINUED_RATE if args.continue_from else LEARNING_RATE
    settings = {"n_steps": N_STEPS, "batch_size": BATCH_SIZE, "learning_rate": lambda left: last + (first - last) * left, "target_kl": TARGET_KL, "gamma": GAMMA,
                "seed": args.seed, "verbose": 1}
    if args.continue_from:
        model = PPO.load(args.continue_from, env=env, device="cpu", custom_objects=settings)
    else:
        model = PPO("MlpPolicy", env, policy_kwargs={"net_arch": NET_ARCH, "activation_fn": nn.ELU, "log_std_init": LOG_STD_INIT}, device="cpu", **settings)
        model.policy.log_std.data[18:] = PLACES_LOG_STD_INIT
    model.set_logger(configure(run_dir, ["stdout", "csv"]))
    checkpoints = CheckpointCallback(save_freq=max(CHECKPOINT_EVERY // args.envs, 1), save_path=os.path.join(run_dir, "checkpoints"), name_prefix="ppo")
    try:
        model.learn(total_timesteps=args.steps, callback=[checkpoints, WalkMetrics()])
        model.save(os.path.join(run_dir, "model"))
        print(f"saved {run_dir}/model.zip")
    except KeyboardInterrupt:
        model.save(os.path.join(run_dir, "model_stopped"))
        print(f"\nstopped, saved {run_dir}/model_stopped.zip")
    env.close()


if __name__ == "__main__":
    main()
