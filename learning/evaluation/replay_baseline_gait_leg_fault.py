#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''The baseline wave gait on five legs: one joint is stuck and its leg is lifted. Usage: replay_baseline_gait_leg_fault.py --fault femur_rf [--view]'''

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from episode_log import add_walk_arguments, open_viewer  # noqa: E402
from fault import BrokenJoint, add_fault_arguments, parse_fault  # noqa: E402
from replay_baseline_gait import walk  # noqa: E402
from robot import load  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    add_fault_arguments(parser)
    add_walk_arguments(parser)
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()

    model, data = load()
    broken = BrokenJoint(model, *parse_fault(args.fault, args.angle))
    with open_viewer(model, data, args.view) as viewer:
        log = walk(model, data, (args.vx, args.vy, args.wz), args.seconds, broken, viewer)
    print(f"baseline gait, {args.fault} broken:", log.summary())


if __name__ == "__main__":
    main()
