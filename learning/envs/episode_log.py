#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''One episode of walking: its arguments, the viewer, and the log with one row per control step.'''

import contextlib
import csv
import threading
import time

import mujoco.viewer
import numpy as np

from gait import CONTROL_HZ, JOINTS, LEGS
from robot import body_velocity, tilt, yaw

FALLEN_TILT_DEG = 45.0
JOINT_NAMES = [f"{joint}_{leg}" for leg in LEGS for joint in JOINTS]
COLUMNS = ["time", "command_vx", "command_vy", "command_wz", "x", "y", "z", "yaw", "tilt", "vx", "vy", "wz", "lifted_leg_touches",
           *(f"angle_{name}" for name in JOINT_NAMES), *(f"target_{name}" for name in JOINT_NAMES)]


def add_walk_arguments(parser):
    parser.add_argument("--vx", type=float, default=0.02, help="m/s, with faulty legs at most 0.02")
    parser.add_argument("--vy", type=float, default=0.0, help="m/s")
    parser.add_argument("--wz", type=float, default=0.0, help="rad/s")
    parser.add_argument("--seconds", type=float, default=30.0)


@contextlib.contextmanager
def open_viewer(model, data, wanted):
    if not wanted:
        yield None
        return
    before = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(model, data)
    window = set(threading.enumerate()) - before
    try:
        yield viewer
    finally:
        viewer.close()
        for thread in window:  # exiting while the window is still closing crashes
            thread.join(timeout=5.0)


class EpisodeLog:
    '''Units are m, rad and s. Time 0 is the first step of walking.'''

    def __init__(self, command, broken=None, viewer=None):
        self.command, self.broken, self.viewer = command, broken, viewer
        self.rows = []

    def record(self, data):
        '''Adds a row. False if the robot fell or the viewer was closed, so the walk should end.'''
        touches = self.broken is not None and self.broken.touches_floor(data)
        self.rows.append([(len(self.rows) + 1) / CONTROL_HZ, *self.command, *data.qpos[:3], yaw(data), tilt(data),
                          *body_velocity(data), data.qvel[5], int(touches), *data.qpos[7:], *data.ctrl])
        if self.viewer is not None:
            if not self.viewer.is_running():
                return False
            self.viewer.sync()
            time.sleep(1.0 / CONTROL_HZ)
        return not self.fell()

    def fell(self):
        return np.degrees(self.rows[-1][COLUMNS.index("tilt")]) > FALLEN_TILT_DEG

    def summary(self):
        rows = np.array(self.rows)
        x, y = (rows[-1, COLUMNS.index(c)] - rows[0, COLUMNS.index(c)] for c in ("x", "y"))
        turned = np.unwrap(rows[:, COLUMNS.index("yaw")])
        seconds = max(rows[-1, 0] - rows[0, 0], 1.0 / CONTROL_HZ)
        return (f"speed {np.hypot(x, y) / seconds:.3f} m/s, drift {np.degrees(turned[-1] - turned[0]) / seconds:+.2f} deg/s, "
                f"largest tilt {np.degrees(rows[:, COLUMNS.index('tilt')].max()):.1f} deg" + (", FELL" if self.fell() else ""))

    def save(self, path):
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(COLUMNS)
            writer.writerows([[f"{v:.6g}" for v in row] for row in self.rows])
