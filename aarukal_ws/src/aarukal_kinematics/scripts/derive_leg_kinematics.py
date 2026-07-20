#!/usr/bin/env python3
"""Re-derives leg_kinematics.py's constants from leg.xacro's joint origins.
Only needed if that geometry changes.

    python3 aarukal_ws/src/aarukal_kinematics/scripts/derive_leg_kinematics.py
"""
import math

import sympy as sp

femur, tibia = sp.symbols("femur tibia", real=True)


def rpy_matrix(roll, pitch, yaw):
    Rx = sp.Matrix([[1, 0, 0], [0, sp.cos(roll), -sp.sin(roll)], [0, sp.sin(roll), sp.cos(roll)]])
    Ry = sp.Matrix([[sp.cos(pitch), 0, sp.sin(pitch)], [0, 1, 0], [-sp.sin(pitch), 0, sp.cos(pitch)]])
    Rz = sp.Matrix([[sp.cos(yaw), -sp.sin(yaw), 0], [sp.sin(yaw), sp.cos(yaw), 0], [0, 0, 1]])
    return Rz * Ry * Rx


def transform(xyz, rpy):
    T = sp.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = sp.Matrix(xyz)
    return T


def rot_x(theta):
    T = sp.eye(4)
    T[1, 1] = sp.cos(theta); T[1, 2] = -sp.sin(theta)
    T[2, 1] = sp.sin(theta); T[2, 2] = sp.cos(theta)
    return T


pi = sp.pi
# Must match leg.xacro's coxa_bracket_joint, femur_joint, tibia_joint, tip_joint origins.
COXA_BRACKET = transform((0, sp.Rational(-54, 1000), 0), (0, pi / 2, pi))
FEMUR_FIXED = transform((0, 0, 0), (0, pi, pi))
FEMUR_OFFSET_Y, FEMUR_OFFSET_Z = sp.Rational(-645, 10000), sp.Rational(-145, 10000)
TIBIA_FIXED = transform((0, FEMUR_OFFSET_Y, FEMUR_OFFSET_Z), (-pi / 2, 0, pi))
TIP = transform((sp.Rational(15, 10000), sp.Rational(1604, 10000), sp.Rational(302, 10000)), (0, 0, 0))

G = COXA_BRACKET * FEMUR_FIXED * rot_x(femur) * TIBIA_FIXED * rot_x(tibia) * TIP
gx, gy, gz = [sp.simplify(G[i, 3]) for i in range(3)]

print("gx =", gx)
print("gy =", gy)
print("gz =", gz, "  (must be a constant - if not, the chain no longer")
print("                collapses to a 2-link planar arm and leg_kinematics.py")
print("                needs re-deriving, not just re-numbering)")

if gz.free_symbols:
    raise SystemExit("gz depends on femur/tibia - closed form assumption broken")

# gx = A*sin(femur) + B*cos(femur) + C*sin(femur-tibia) + D*cos(femur-tibia)
#    = L1*sin(femur+PHI1) + L2*sin((femur-tibia)+PHI2)
gx_c = sp.collect(gx, [sp.sin(femur), sp.cos(femur), sp.sin(femur - tibia), sp.cos(femur - tibia)])
A_sin_f = gx_c.coeff(sp.sin(femur))
B_cos_f = gx_c.coeff(sp.cos(femur))
A_sin_ft = gx_c.coeff(sp.sin(femur - tibia))
B_cos_ft = gx_c.coeff(sp.cos(femur - tibia))

L1 = float(sp.sqrt(A_sin_f**2 + B_cos_f**2))
PHI1 = math.atan2(-float(B_cos_f), -float(A_sin_f))
L2 = float(sp.sqrt(A_sin_ft**2 + B_cos_ft**2))
PHI2 = math.atan2(-float(B_cos_ft), -float(A_sin_ft))
Z0 = float(gz)
COXA_BRACKET_Y = -float(gy.subs({femur: 0, tibia: 0})) - L1 * math.cos(PHI1) - L2 * math.cos(PHI2)

print()
print(f"L1 = {L1!r}")
print(f"PHI1 = {PHI1!r}")
print(f"L2 = {L2!r}")
print(f"PHI2 = {PHI2!r}")
print(f"Z0 = {Z0!r}")
print(f"COXA_BRACKET_Y = {COXA_BRACKET_Y!r}")

# Round-trip against the full 4x4 chain (not the collected formula above) as
# an independent check that the collection didn't silently drop a term.
import random

gx_f = sp.lambdify((femur, tibia), gx, "math")
gy_f = sp.lambdify((femur, tibia), gy, "math")
random.seed(0)
worst = 0.0
for _ in range(500):
    f, t = random.uniform(-2, 2), random.uniform(-2, 2)
    u = f + PHI1
    v = (f - t) + PHI2
    gx_closed = -L1 * math.sin(u) - L2 * math.sin(v)
    gy_closed = -L1 * math.cos(u) - L2 * math.cos(v) - COXA_BRACKET_Y
    worst = max(worst, abs(gx_closed - gx_f(f, t)), abs(gy_closed - gy_f(f, t)))
print(f"\nworst closed-form vs chain error: {worst:.2e}")
assert worst < 1e-9
