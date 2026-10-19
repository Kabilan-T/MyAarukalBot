#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Build hexapod.xml for MuJoCo from the robot's URDF. Run it again when the URDF changes.'''

import glob
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "envs"))

from gait import standing_pose  # noqa: E402

WS = os.path.join(HERE, "..", "..", "aarukal_ws")
DESCRIPTION = os.path.join(WS, "src", "aarukal_description")
URDF = os.path.join(HERE, "_hexapod.urdf")  # temporary
OUT = os.path.join(HERE, "hexapod.xml")

TIMESTEP = 0.002
SETTLE_STEPS = 1000  # 2 s
# Joints behave as measured in Gazebo: speed = 10 * (target - angle), so kp = 10 * kv.
KP = 30.0
KV = 3.0
ARMATURE = 0.005  # kg m^2, keeps the stiff control stable
EFFORT_LIMIT = 2.8  # N m, from leg.xacro
JOINT_LIMIT = 2.6179939


def read_urdf():
    '''The URDF as text, with local mesh paths and without the camera mesh, which MuJoCo cannot read.'''
    command = f"source {WS}/install/setup.bash && xacro {DESCRIPTION}/urdf/aarukal_bot.urdf.xacro"
    clean_env = {"HOME": os.environ["HOME"], "PATH": "/usr/local/bin:/usr/bin:/bin"}
    urdf = subprocess.run(["bash", "-c", command], env=clean_env, stdout=subprocess.PIPE, text=True, check=True).stdout
    urdf = urdf.replace("package://aarukal_description/meshes/", "")
    urdf = re.sub(r'<visual>\s*<origin[^>]*/>\s*<geometry>\s*<mesh filename="d435.dae"/>\s*</geometry>\s*</visual>', "", urdf)
    compiler = '<mujoco><compiler meshdir="meshes" balanceinertia="true" discardvisual="false" fusestatic="false"/></mujoco>'
    return re.sub(r"(<robot [^>]*>)", r"\1" + compiler, urdf, count=1)


def convert(urdf):
    '''MuJoCo's own URDF import.'''
    with open(URDF, "w") as f:
        f.write(urdf)
    mujoco.mj_saveLastXML(OUT, mujoco.MjModel.from_xml_path(URDF))
    os.remove(URDF)


def add_floor_and_motors(root):
    '''What a URDF does not have: floor, light, a free body and motors.'''
    ET.SubElement(root, "option", timestep=str(TIMESTEP), integrator="implicitfast")
    # the robot touches the floor, never itself
    ET.SubElement(ET.SubElement(root, "default"), "geom", contype="1", conaffinity="0")

    world = root.find("worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", diffuse="1 1 1")
    ET.SubElement(world, "geom", name="floor", type="plane", size="20 20 0.1", contype="0", conaffinity="1",
                  friction="1 0.005 0.0001", rgba="0.8 0.9 0.8 1")
    base = world.find("body[@name='base_link']")
    base.set("pos", "0 0 0.25")
    joints = list(world.iter("joint"))
    base.insert(0, ET.Element("freejoint", name="root"))

    actuator = ET.SubElement(root, "actuator")
    for joint in joints:
        joint.set("armature", str(ARMATURE))
        ET.SubElement(actuator, "position", name=joint.get("name"), joint=joint.get("name"), kp=str(KP), kv=str(KV),
                      ctrlrange=f"{-JOINT_LIMIT} {JOINT_LIMIT}", forcerange=f"{-EFFORT_LIMIT} {EFFORT_LIMIT}")


def add_standing_pose(root):
    '''Drop the robot onto the floor and save how it stands as the "stand" keyframe.'''
    model = mujoco.MjModel.from_xml_path(OUT)
    data = mujoco.MjData(model)
    data.qpos[7:] = data.ctrl[:] = standing_pose()
    mujoco.mj_step(model, data, SETTLE_STEPS)
    ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="stand",
                  qpos=" ".join(f"{v:.5f}" for v in data.qpos), ctrl=" ".join(f"{v:.5f}" for v in data.ctrl))


def write(tree):
    ET.indent(tree, space="  ")
    tree.write(OUT)


def main():
    os.makedirs(os.path.join(HERE, "meshes"), exist_ok=True)
    for mesh in glob.glob(os.path.join(DESCRIPTION, "meshes", "*.STL")):
        shutil.copy(mesh, os.path.join(HERE, "meshes"))
    convert(read_urdf())
    tree = ET.parse(OUT)
    add_floor_and_motors(tree.getroot())
    write(tree)
    add_standing_pose(tree.getroot())
    write(tree)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
