"""Closed-form forward/inverse kinematics for one leg (coxa -> femur -> tibia).

Pure math, no ROS dependency. Positions are in the leg's own local frame
(the coxa joint's zero-position frame), not body_link - see body_frame.py
for that conversion.

Constants below must match leg.xacro's joint origins; re-derive with
scripts/derive_leg_kinematics.py rather than hand-editing them.
"""
import math

L1 = math.hypot(0.0645, 0.0145)
PHI1 = math.atan2(0.0145, 0.0645)
L2 = math.hypot(0.0302, 0.1604)
PHI2 = math.atan2(0.1604, 0.0302)
COXA_BRACKET_Y = 0.054
Z0 = 0.0015

JOINT_LIMIT = 2.6179939  # matches leg.xacro's joint_lower/joint_upper


def forward_kinematics(coxa, femur, tibia):
    """(coxa, femur, tibia) angles in radians -> (x, y, z) foot position."""
    gx = -L1 * math.sin(femur + PHI1) - L2 * math.sin((femur - tibia) + PHI2)
    gy = -L1 * math.cos(femur + PHI1) - L2 * math.cos((femur - tibia) + PHI2) - COXA_BRACKET_Y
    x = gx
    y = gy * math.cos(coxa) - Z0 * math.sin(coxa)
    z = gy * math.sin(coxa) + Z0 * math.cos(coxa)
    return x, y, z


def inverse_kinematics(x, y, z):
    """(x, y, z) target foot position -> (coxa, femur, tibia) angles,
    or None if the target is outside the leg's reach or joint limits."""
    # x and the y-z radius are coxa-invariant (y and z individually are not -
    # they only equal gy/gz when coxa=0). Recover gy from the radius, then
    # solve femur/tibia against (x, gy) as if coxa were zero.
    r_target = math.hypot(y, z)
    if r_target < Z0:
        return None
    gy_target = -math.sqrt(r_target * r_target - Z0 * Z0)

    Px, Py = -x, -(gy_target + COXA_BRACKET_Y)
    d2 = Px * Px + Py * Py
    cos_delta = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1.0 <= cos_delta <= 1.0:
        return None
    delta = math.acos(cos_delta)

    u = math.atan2(Px, Py) - math.atan2(L2 * math.sin(delta), L1 + L2 * math.cos(delta))
    v = u + delta
    femur = u - PHI1
    tibia = -delta + PHI2 - PHI1

    gy = -(L1 * math.cos(u) + L2 * math.cos(v)) - COXA_BRACKET_Y
    coxa = math.atan2(z, y) - math.atan2(Z0, gy)
    coxa = math.atan2(math.sin(coxa), math.cos(coxa))  # wrap to (-pi, pi]

    for angle in (coxa, femur, tibia):
        if not -JOINT_LIMIT <= angle <= JOINT_LIMIT:
            return None
    return coxa, femur, tibia
