#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Breaks one joint: its leg's controller is swapped for one that drives only the two other joints. The joint freezes and ignores commands.'''

import argparse
import sys
import tempfile

import rclpy
import yaml
from controller_manager import (
    configure_controller,
    list_controllers,
    load_controller,
    set_controller_parameters,
    switch_controllers,
    unload_controller,
)
from controller_manager_msgs.srv import SwitchController
from rclpy.node import Node

from aarukal_fault_tolerance.legs import JOINTS, LEGS, healthy_joints, leg_controller, two_joint_controller

MANAGER = "/controller_manager"
CONTROLLER_TYPE = "position_controllers/JointGroupPositionController"
SERVICE_TIMEOUT = 10.0
SWITCH_TIMEOUT = 5.0


def swap(node, stop, start):
    '''In one request, so the two healthy joints are never without a controller.'''
    return switch_controllers(node, MANAGER, [stop], [start], SwitchController.Request.STRICT, True, SWITCH_TIMEOUT).ok


def break_joint(node, states, joint, leg):
    for other in LEGS:
        if other[0] == leg[0] and states.get(two_joint_controller(other)) == "active":  # with two on one side the robot cannot stand
            return f"leg {other} on the same side already has a broken joint, restore it first"
    if states.get(leg_controller(leg)) != "active":
        return f"{leg_controller(leg)} is not running"

    name = two_joint_controller(leg)
    if name in states:  # left over from an interrupted run
        unload_controller(node, MANAGER, name)
    joints = [f"{other}_joint_{leg}" for other in healthy_joints(joint)]
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix=f"{name}_") as f:
        yaml.safe_dump({name: {"ros__parameters": {"type": CONTROLLER_TYPE, "joints": joints}}}, f)
        f.flush()
        ready = (
            set_controller_parameters(node, MANAGER, name, "type", CONTROLLER_TYPE)
            and set_controller_parameters(node, MANAGER, name, "params_file", [f.name])
            and load_controller(node, MANAGER, name).ok
            and configure_controller(node, MANAGER, name).ok
        )
    if not ready:
        return f"could not load {name}"
    if not swap(node, leg_controller(leg), name):
        unload_controller(node, MANAGER, name)
        return "the controller swap failed, nothing changed"
    return None


def restore_joint(node, states, joint, leg):
    name = two_joint_controller(leg)
    if states.get(name) != "active":
        return f"leg {leg} has no broken joint"
    claimed = next(c for c in list_controllers(node, MANAGER).controller if c.name == name).claimed_interfaces
    if any(interface.startswith(f"{joint}_joint_") for interface in claimed):
        return f"{joint}_{leg} is not the broken joint of leg {leg}"
    if not swap(node, name, leg_controller(leg)):
        return "the controller swap failed, nothing changed"
    unload_controller(node, MANAGER, name)
    return None


def main():
    parser = argparse.ArgumentParser(description="Break one joint, or restore it.")
    parser.add_argument("joint", choices=[f"{joint}_{leg}" for leg in LEGS for joint in JOINTS], metavar="joint", help="for example femur_rf")
    parser.add_argument("--restore", action="store_true")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    joint, leg = args.joint.split("_")

    rclpy.init()
    node = Node("break_joint")
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)
    try:
        states = {c.name: c.state for c in list_controllers(node, MANAGER, SERVICE_TIMEOUT).controller}
        problem = (restore_joint if args.restore else break_joint)(node, states, joint, leg)
    except RuntimeError as error:
        problem = str(error)
    node.destroy_node()
    rclpy.shutdown()
    if problem:
        sys.exit(f"break_joint: {problem}")
    print(f"{args.joint} is {'restored' if args.restore else 'broken'}")


if __name__ == "__main__":
    main()
