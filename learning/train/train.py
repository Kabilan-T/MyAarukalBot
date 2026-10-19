#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Trains the corrections with PPO. Usage: train.py [--steps 4000000]. Watch it with dashboard/serve.py'''

import argparse
import json
import os
import signal
import sys
import time
from collections import deque

os.environ.setdefault("OMP_NUM_THREADS", "1")  # the simulations need the cores

import numpy as np  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback  # noqa: E402
from stable_baselines3.common.env_util import make_vec_env  # noqa: E402
from stable_baselines3.common.logger import configure  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from env import FiveLegEnv  # noqa: E402

RUNS_DIR = os.path.join(HERE, "..", "runs")
NET_ARCH = [128, 128]
LOG_STD_INIT = -2.0  # start near zero corrections, i.e. near plain wave
N_STEPS = 512
BATCH_SIZE = 1536
LEARNING_RATE = 3e-4
CHECKPOINT_EVERY = 250_000
BASELINE_EPISODES = 120
AVERAGE_OVER = 100  # episodes


class WalkMetrics(BaseCallback):
    '''Writes falls, speed error, drift, tilt and leg contact to progress.csv for the progress page.'''

    def __init__(self):
        super().__init__()
        self.recent = deque(maxlen=AVERAGE_OVER)

    def _on_step(self):
        self.recent.extend(info["summary"] for info in self.locals["infos"] if "summary" in info)
        return True

    def _on_rollout_end(self):
        if self.recent:
            for key in self.recent[0]:
                self.logger.record(f"walk/{key}", float(np.mean([s[key] for s in self.recent])))


def make_env():
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C is handled by the main process
    return FiveLegEnv(vary=True)


def measure_plain_wave(env):
    '''The same episodes with zero corrections: the reference line on the progress page.'''
    env.reset()
    zeros = np.zeros((env.num_envs, 18), dtype=np.float32)
    rewards, summaries = [], []
    while len(summaries) < BASELINE_EPISODES:
        for info in env.step(zeros)[3]:
            if "summary" in info:
                summaries.append(info["summary"])
                rewards.append(info["episode"]["r"])
    return {"reward": float(np.mean(rewards)), **{k: float(np.mean([s[k] for s in summaries])) for k in summaries[0]}}


def write_json(path, value):
    with open(path, "w") as f:
        json.dump(value, f, indent=2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", default=time.strftime("trained_model_wave_gait_%Y-%m-%d_%H-%M"), help="results go to runs/<name>")
    parser.add_argument("--steps", type=int, default=4_000_000)
    parser.add_argument("--envs", type=int, default=6)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()

    run_dir = os.path.abspath(os.path.join(RUNS_DIR, args.name))
    if os.path.exists(run_dir):
        parser.error(f"{run_dir} exists already, choose another name")
    os.makedirs(run_dir)
    write_json(os.path.join(run_dir, "config.json"), {"total_steps": args.steps, "envs": args.envs, "seed": args.seed, "pid": os.getpid()})

    env = make_vec_env(make_env, n_envs=args.envs, seed=args.seed, vec_env_cls=SubprocVecEnv)
    baseline = measure_plain_wave(env)
    write_json(os.path.join(run_dir, "baseline.json"), baseline)
    print("plain wave:", {k: round(v, 2) for k, v in baseline.items()})

    model = PPO("MlpPolicy", env, n_steps=N_STEPS, batch_size=BATCH_SIZE, learning_rate=LEARNING_RATE,
                policy_kwargs={"net_arch": NET_ARCH, "log_std_init": LOG_STD_INIT}, seed=args.seed, verbose=1, device="cpu")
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
