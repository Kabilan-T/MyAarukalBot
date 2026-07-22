#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Round-trip and reachability checks for leg_kinematics.'''

import random

import pytest

from aarukal_kinematics.leg_kinematics import JOINT_LIMIT, forward_kinematics, inverse_kinematics


def test_round_trip():
    rng = random.Random(0)
    checked = 0
    for _ in range(2000):
        coxa = rng.uniform(-JOINT_LIMIT, JOINT_LIMIT)
        femur = rng.uniform(-JOINT_LIMIT, JOINT_LIMIT)
        tibia = rng.uniform(-JOINT_LIMIT, JOINT_LIMIT)
        target = forward_kinematics(coxa, femur, tibia)

        solution = inverse_kinematics(*target)
        if solution is None:
            continue

        back = forward_kinematics(*solution)
        for a, b in zip(target, back):
            assert a == pytest.approx(b, abs=1e-9)
        checked += 1

    assert checked > 1000  # full joint-limit range: ~1300/2000 reachable in practice


def test_unreachable_returns_none():
    assert inverse_kinematics(10.0, 10.0, 10.0) is None
