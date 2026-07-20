import random

import pytest

from aarukal_kinematics.leg_kinematics import forward_kinematics, inverse_kinematics


def test_round_trip():
    rng = random.Random(0)
    checked = 0
    for _ in range(2000):
        coxa = rng.uniform(-0.4, 0.4)
        femur = rng.uniform(-0.6, 0.6)
        tibia = rng.uniform(-0.6, 0.6)
        target = forward_kinematics(coxa, femur, tibia)

        solution = inverse_kinematics(*target)
        if solution is None:
            continue

        back = forward_kinematics(*solution)
        for a, b in zip(target, back):
            assert a == pytest.approx(b, abs=1e-9)
        checked += 1

    assert checked > 1500  # most of the sampled range should be reachable


def test_unreachable_returns_none():
    assert inverse_kinematics(10.0, 10.0, 10.0) is None
