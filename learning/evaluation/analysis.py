#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Plots the three walks eval.py saved, as trajectory.pdf, tilt.pdf and position.pdf in the fault's analysis folder. Usage: analysis.py <model name>/<fault>'''

import argparse
import json
import os

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "eval_data")
WALKS = {  # log name: label and line
    "baseline_gait": ("baseline gait", {"color": "#8a8a8a", "linestyle": "--"}),
    "baseline_gait_leg_fault": ("baseline gait, leg fault", {"color": "#0072b2", "linestyle": "-"}),
    "trained_gait": ("trained gait, leg fault", {"color": "#d55e00", "linestyle": "-"}),
}


def load_walks(folder):
    return {name: np.genfromtxt(os.path.join(folder, f"{name}.csv"), delimiter=",", names=True) for name in WALKS}


def draw(axis, walks, x, y, title, xlabel, ylabel):
    '''One line per walk. x and y take a log and return the values.'''
    for name, log in walks.items():
        label, line = WALKS[name]
        axis.plot(x(log), y(log), label=label, linewidth=1.6, **line)
    axis.set_title(title, fontsize=11, loc="left")
    axis.set_xlabel(xlabel)
    axis.set_ylabel(ylabel)
    axis.grid(color="#e6e6e6", linewidth=0.8)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)


def trajectory(walks):
    figure, (top, side) = plt.subplots(2, 1, figsize=(10, 9), height_ratios=(3, 2), constrained_layout=True)
    draw(top, walks, lambda log: log["x"], lambda log: log["y"], "Top view", "x, forward (m)", "y, sideways (m)")
    draw(side, walks, lambda log: log["x"], lambda log: 100 * log["z"], "Side view, height enlarged", "x, forward (m)", "z, height (cm)")
    top.set_aspect("equal", adjustable="datalim")
    for name, log in walks.items():
        top.plot(log["x"][-1], log["y"][-1], "o", color=WALKS[name][1]["color"], markersize=8)
    top.plot(0, 0, "o", color="black", markersize=6)
    top.annotate("start", (0, 0), textcoords="offset points", xytext=(0, 9), ha="center")
    return figure, top


def tilt(walks):
    figure, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, sharey=True, constrained_layout=True)
    for axis, (name, log) in zip(axes, walks.items()):
        degrees = np.degrees(log["tilt"])
        title = f"{WALKS[name][0]}: mean {degrees.mean():.1f} deg, largest {degrees.max():.1f} deg"
        draw(axis, {name: log}, lambda log: log["time"], lambda log: np.degrees(log["tilt"]), title, "", "tilt (deg)")
    axes[0].set_ylim(bottom=0)
    axes[-1].set_xlabel("time (s)")
    return figure, None


def position(walks):
    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    for axis, key, title, unit, scale in zip(axes, "xyz", ("x, forward", "y, sideways", "z, height"), ("m", "m", "cm"), (1, 1, 100)):
        draw(axis, walks, lambda log: log["time"], lambda log: scale * log[key], title, "time (s)" if key == "z" else "", f"{key} ({unit})")
    return figure, axes[0]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", help="<model name>/<fault>, a folder in eval_data")
    args = parser.parse_args()

    folder = os.path.join(DATA_DIR, args.run)
    if not os.path.exists(os.path.join(folder, "run_config.json")):
        parser.error(f"no logs in {folder}, run eval.py first")
    with open(os.path.join(folder, "run_config.json")) as f:
        config = json.load(f)
    walks = load_walks(folder)
    os.makedirs(os.path.join(folder, "analysis"), exist_ok=True)
    for plot in (trajectory, tilt, position):
        figure, first = plot(walks)
        figure.suptitle(f"{config['fault']} broken, asked for vx {config['vx']} m/s, vy {config['vy']} m/s, wz {config['wz']} rad/s")
        if first is not None:  # the tilt panels are named already
            figure.legend(*first.get_legend_handles_labels(), loc="outside lower center", ncols=3, frameon=False)
        path = os.path.join(folder, "analysis", f"{plot.__name__}.pdf")
        figure.savefig(path)
        print(f"saved {os.path.relpath(path)}")


if __name__ == "__main__":
    main()
