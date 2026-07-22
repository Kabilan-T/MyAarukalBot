#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Gait definitions: the phase/stride/foot-target math for each gait type.'''

import math


def idle_foot_target(tau, mount, vx, vy, wz, step_height):
    stance_outward = 0.05
    stance_drop = 0.16
    mx, my, mz, _ = mount
    r = math.hypot(mx, my)
    if r < 1e-6:
        ox, oy = 0.0, (1 if my >= 0 else -1) * stance_outward
    else:
        ox, oy = mx / r * stance_outward, my / r * stance_outward
    return mx + ox, my + oy, mz - stance_drop


class Gait:
    '''Generic gait definition'''
    def __init__(self):
        self.offsets = {"rf": 0.0, "lf": 0.0, "rm": 0.0, "lm": 0.0, "rr": 0.0, "lr": 0.0}
        self.duty_factor = 1.0  # fraction of the cycle spent in stance
        self.cycle_hz = 1.0  # stride cycles per second
        self.max_stride = 0.05  # m, half-cycle travel clamp - keeps targets within reach

    def stride(self, mount, vx, vy, wz):
        """Half-cycle (x, y) foot travel for a leg at `mount`, clamped to max_stride."""
        mx, my, _, _ = mount
        sx = vx - wz * my
        sy = vy + wz * mx
        stance_duration = self.duty_factor / self.cycle_hz
        dx, dy = sx * stance_duration, sy * stance_duration
        mag = math.hypot(dx, dy)
        if mag > self.max_stride:
            scale = self.max_stride / mag
            dx, dy = dx * scale, dy * scale
        return dx, dy

    def foot_target(self, tau, mount, vx, vy, wz, step_height):
        """tau in [0, 1): this leg's own phase within the cycle."""
        stance_outward = 0.05
        stance_drop = 0.16
        mx, my, mz, _ = mount
        r = math.hypot(mx, my)
        if r < 1e-6:
            ox, oy = 0.0, (1 if my >= 0 else -1) * stance_outward
        else:
            ox, oy = mx / r * stance_outward, my / r * stance_outward
        nx, ny, nz = mx + ox, my + oy, mz - stance_drop

        dx, dy = self.stride(mount, vx, vy, wz)
        duty = self.duty_factor
        if tau < duty:
            frac = tau / duty  # stance: slides from +half-stride to -half-stride
            x, y, z = nx + dx * (0.5 - frac), ny + dy * (0.5 - frac), nz
        else:
            frac = (tau - duty) / (1 - duty)  # swing: arcs back, lifting at mid-swing
            x = nx + dx * (frac - 0.5)
            y = ny + dy * (frac - 0.5)
            z = nz + step_height * math.sin(math.pi * frac)
        return x, y, z


# Tripod gait: 3-leg swing, 3-leg stance
TRIPOD = Gait()
TRIPOD.offsets = {"rf": 0.0, "lf": 0.5,
                  "rm": 0.5, "lm": 0.0,
                  "rr": 0.0, "lr": 0.5}
TRIPOD.duty_factor = 0.5

# Wave gait: 1-leg swing, 5-leg stance - slow but stable.
WAVE = Gait()
WAVE.offsets = {"rf": 2 / 6, "lf": 5 / 6,
                "rm": 4 / 6, "lm": 1 / 6,
                "rr": 0 / 6, "lr": 3 / 6}
WAVE.duty_factor = 5 / 6

# Ripple gait: 2-leg swing, 4-leg stance - faster than wave
RIPPLE = Gait()
RIPPLE.offsets = {"rf": 2 / 6, "lf": 5 / 6,
                  "rm": 4 / 6, "lm": 1 / 6,
                  "rr": 0 / 6, "lr": 3 / 6}
RIPPLE.duty_factor = 2 / 3


# Idle-standing gait: Default stance position
IDLE_STANDING = Gait()
IDLE_STANDING.foot_target = idle_foot_target

GAITS = {
    "tripod": TRIPOD,
    "wave": WAVE,
    "ripple": RIPPLE,
    "idle_standing": IDLE_STANDING,
}
