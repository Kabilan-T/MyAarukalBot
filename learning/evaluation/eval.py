#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Runs the three replays for each fault and saves their logs in eval_data/<model name>/<fault>/.
Usage: eval.py --model runs/<name>/model.zip --faults femur_rf femur_rf+tibia_lm
--faults all is every single joint, --faults pairs every pair with one leg on each side.'''

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from env import LegFaultEnv  # noqa: E402
from episode_log import add_walk_arguments, open_viewer  # noqa: E402
from fault import FAULTS, LEG_PAIRS, FaultyLegs, fault_name, parse_fault  # noqa: E402
from replay_baseline_gait import walk  # noqa: E402
from replay_trained_gait import load_policy, replay  # noqa: E402
from robot import load  # noqa: E402

DATA_DIR = os.path.join(HERE, "eval_data")
GROUPS = {"all": FAULTS, "pairs": LEG_PAIRS}


def model_name(path):
    '''The run's name, plus the file's own name for anything but the final model.zip.'''
    folder, file = os.path.split(os.path.abspath(path))
    if os.path.basename(folder) == "checkpoints":
        folder = os.path.dirname(folder)
    run, stem = os.path.basename(folder), os.path.splitext(file)[0]
    return run if stem == "model" else f"{run}_{stem}"


def watched(walk_once, model, data, view):
    '''Runs one walk, in a window if wanted. Closing the window stops everything, so no half log is saved.'''
    with open_viewer(model, data, view) as viewer:
        log = walk_once(viewer)
        if view and not viewer.is_running():
            sys.exit("window closed, stopped without saving this fault")
    return log


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, help="path to the trained model.zip")
    parser.add_argument("--faults", required=True, nargs="+", type=lambda text: text if text in GROUPS else fault_name(text), metavar="JOINT_LEG")
    parser.add_argument("--angle", type=float, help="rad the joint is stuck at, default its standing angle")
    add_walk_arguments(parser)
    parser.add_argument("--view", action="store_true", help="watch every walk, one window after the other")
    args = parser.parse_args()

    policy, env, (model, data) = load_policy(args.model), LegFaultEnv(), load()
    name, command = model_name(args.model), (args.vx, args.vy, args.wz)
    healthy = watched(lambda viewer: walk(model, data, command, args.seconds, None, viewer), model, data, args.view)
    print(f"baseline_gait: {healthy.summary()}")
    for fault in [name for given in args.faults for name in GROUPS.get(given, [given])]:
        faults = parse_fault(fault, args.angle)
        broken = FaultyLegs(model, faults)
        logs = {
            "baseline_gait": healthy,
            "baseline_gait_leg_fault": watched(lambda viewer: walk(model, data, command, args.seconds, broken, viewer), model, data, args.view),
            "trained_gait": watched(lambda viewer: replay(policy, env, command, args.seconds, faults, viewer),
                                    env.model, env.data, args.view),
        }
        folder = os.path.join(DATA_DIR, name, fault)
        os.makedirs(folder, exist_ok=True)
        for log_name, log in logs.items():
            log.save(os.path.join(folder, f"{log_name}.csv"))
        with open(os.path.join(folder, "run_config.json"), "w") as f:
            json.dump({"model": os.path.abspath(args.model), "fault": fault, "leg_angles_at_fault": {leg: [round(a, 4) for a in angles.tolist()] for leg, _, angles in faults},
                       "vx": args.vx, "vy": args.vy, "wz": args.wz, "seconds": args.seconds}, f, indent=2)
        print(f"\n{fault}\n  baseline_gait_leg_fault: {logs['baseline_gait_leg_fault'].summary()}\n  trained_gait:            {logs['trained_gait'].summary()}")
    print(f"\nlogs in {os.path.relpath(os.path.join(DATA_DIR, name))}")


if __name__ == "__main__":
    main()
