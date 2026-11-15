#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''What the evaluation buttons start: the healthy robot, no model and the model walk 20 s straight ahead at 0.02 m/s.
Makes walks.mp4, walks.json, the logs and the graphs in <out>/<fault>/. Usage: record_runs.py --model runs/<name>/model.zip --out <folder> (--fault femur_rf | --all)'''

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile

os.environ.setdefault("MUJOCO_GL", "glfw")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EVAL_DIR = os.path.join(HERE, "..", "evaluation")
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from env import ACTIONS, EPISODE_STEPS, OBS_SIZE, LegFaultEnv  # noqa: E402
from episode_log import EpisodeLog  # noqa: E402
from fault import FAULTS, LEG_PAIRS, fault_name, parse_fault  # noqa: E402
from gait import CONTROL_HZ, GAIT  # noqa: E402

COMMAND = (0.02, 0.0, 0.0)
WALKS = {"baseline_gait": "healthy robot", "baseline_gait_leg_fault": "fault, no model", "trained_gait": "fault, trained model"}  # log name as in eval.py: label
WIDTH, HEIGHT, EVERY, FPS = 640, 288, 2, 25  # one picture every 2 control steps: real speed
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
LABEL = "drawtext=fontfile={}:text='{}':x=12:y=12:fontsize=20:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=7"
JOINT_INPUTS = 101  # the first models: only joint corrections
OFF_COURSE = 115  # where this input is now
OLDER_INPUTS = {101: list(range(JOINT_INPUTS)), 102: [*range(JOINT_INPUTS), OFF_COURSE], 116: list(range(OFF_COURSE + 1))}


class OlderEnv(LegFaultEnv):
    '''For models trained before the mirroring: a foot's goal may change all the time, and those with only joint corrections walk the normal wave.'''

    def __init__(self, only_joints):
        super().__init__(mirror=False)
        self.only_joints = only_joints

    def reset(self, seed=None, options=None):
        result = super().reset(seed=seed, options=options)
        if self.only_joints:
            self.gait = GAIT
        return result

    def step(self, action):
        self.goals.clear()
        return super().step(action)


class Walker:
    '''A trained model of any age with the environment it knows.'''

    def __init__(self, path):
        self.policy = PPO.load(path, device="cpu")
        inputs = self.policy.observation_space.shape[0]
        if inputs != OBS_SIZE and inputs not in OLDER_INPUTS:
            sys.exit(f"this model has {inputs} inputs, which is not known here")
        self.inputs = OLDER_INPUTS.get(inputs, list(range(OBS_SIZE)))
        self.only_joints = self.policy.action_space.shape[0] < ACTIONS

    def env(self):
        return LegFaultEnv() if len(self.inputs) == OBS_SIZE else OlderEnv(self.only_joints)

    def act(self, obs):
        action = self.policy.predict(obs[self.inputs], deterministic=True)[0]
        return np.append(action, np.zeros(ACTIONS - len(action)))


class Camera:
    '''Writes one walk as a video, faulty legs in red.'''

    def __init__(self, env, path):
        self.data = env.data
        for broken in env.broken.broken:
            for g in broken.geoms:
                env.model.geom_matid[g], env.model.geom_rgba[g, :3] = -1, (0.85, 0.1, 0.1)
        self.renderer = mujoco.Renderer(env.model, HEIGHT, WIDTH)
        self.view = mujoco.MjvCamera()
        self.view.distance, self.view.azimuth, self.view.elevation = 0.85, 115, -22
        self.view.lookat[:] = 0.2, 0.0, 0.06  # does not move, so progress can be seen
        self.video = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS),
                                       "-i", "-", "-c:v", "libx264", "-crf", "16", path], stdin=subprocess.PIPE)

    def picture(self):
        self.renderer.update_scene(self.data, self.view)
        self.video.stdin.write(self.renderer.render().tobytes())

    def close(self):
        self.video.stdin.close()
        self.video.wait()
        self.renderer.close()


def walk(env, fault=None, walker=None, video=None):
    '''One episode, without a model if there is no walker. Returns its log, and the numbers of the training page with how far forward it came in cm.'''
    env.without_faults(fault is None)
    obs, _ = env.reset(options={"faults": parse_fault(fault) if fault else None, "command": COMMAND})
    log = EpisodeLog(COMMAND, env.broken if fault else None)
    camera, start, done = Camera(env, video), env.data.qpos[0], False
    while not done:
        obs, _, fell, timeout, info = env.step(walker.act(obs) if walker else np.zeros(ACTIONS))
        log.record(env.data)
        done = fell or timeout
        if len(log.rows) % EVERY == 0:
            camera.picture()
    camera.close()
    return log, {**info["summary"], "forward": 100.0 * float(env.data.qpos[0] - start)}


def write_json(path, value):
    '''In one go, so the page never reads half a file.'''
    with open(path + ".part", "w") as f:
        json.dump(value, f, indent=2)
    os.replace(path + ".part", path)


def join_videos(parts, path):
    '''The three walks under each other.'''
    filters = [f"[{i}]{LABEL.format(FONT, WALKS[name])}[v{i}]" for i, name in enumerate(parts)]
    together = ";".join(filters) + ";" + "".join(f"[v{i}]" for i in range(len(parts))) + f"vstack=inputs={len(parts)}"
    inputs = [part for video in parts.values() for part in ("-i", video)]
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", *inputs, "-filter_complex", together, "-c:v", "libx264", "-crf", "22", "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", path], check=True)


def record(faults, walker, model_path, out):
    '''Everything for each fault goes to its own folder in out.'''
    plain, trained = LegFaultEnv(), walker.env()
    with tempfile.TemporaryDirectory() as parts_dir:
        parts = {name: os.path.join(parts_dir, f"{name}.mp4") for name in WALKS}
        print("healthy robot")
        healthy = walk(plain, video=parts["baseline_gait"])
        for i, fault in enumerate(faults):
            print(f"fault {i + 1} of {len(faults)}: {fault}")
            walks = {
                "baseline_gait": healthy,
                "baseline_gait_leg_fault": walk(plain, fault, video=parts["baseline_gait_leg_fault"]),
                "trained_gait": walk(trained, fault, walker, parts["trained_gait"]),
            }
            folder = os.path.join(out, fault)
            os.makedirs(folder, exist_ok=True)
            for name, (log, _) in walks.items():
                log.save(os.path.join(folder, f"{name}.csv"))
            write_json(os.path.join(folder, "run_config.json"), {
                "model": os.path.abspath(model_path), "fault": fault, "leg_angles_at_fault": {leg: [round(a, 4) for a in angles.tolist()] for leg, _, angles in parse_fault(fault)},
                "vx": COMMAND[0], "vy": COMMAND[1], "wz": COMMAND[2], "seconds": EPISODE_STEPS / CONTROL_HZ})
            subprocess.run([sys.executable, os.path.join(EVAL_DIR, "analysis.py"), os.path.abspath(folder)], check=True, stdout=subprocess.DEVNULL)
            made = os.path.join(parts_dir, "joined.mp4")
            join_videos(parts, made)
            numbers = {"healthy": healthy[1], "no_model": walks["baseline_gait_leg_fault"][1], "model": walks["trained_gait"][1]}
            write_json(os.path.join(folder, "walks.json"), numbers)
            shutil.copy(made, os.path.join(folder, "walks.mp4.part"))
            os.replace(os.path.join(folder, "walks.mp4.part"), os.path.join(folder, "walks.mp4"))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, help="path to the trained model.zip")
    parser.add_argument("--out", required=True, help="the model's folder in eval_data")
    wanted = parser.add_mutually_exclusive_group(required=True)
    wanted.add_argument("--fault", type=fault_name, metavar="JOINT_LEG", help="femur_rf, or two at once: femur_rf+tibia_lm")
    wanted.add_argument("--all", action="store_true", help="every single joint and every pair of legs")
    args = parser.parse_args()

    signal.signal(signal.SIGTERM, lambda *_: sys.exit("stopped"))  # the Stop button, so the unfinished videos are removed
    print("loading the model")
    record(FAULTS + LEG_PAIRS if args.all else [args.fault], Walker(args.model), args.model, args.out)
    print("done")


if __name__ == "__main__":
    main()
