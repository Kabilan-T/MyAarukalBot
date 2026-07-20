"""Type or spin a body-frame (x, y, z) target for each leg; publishes the
resulting joint_states live. No spinning needed - this node only publishes.

    ros2 run aarukal_kinematics leg_movement_check
"""
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from aarukal_kinematics.body_frame import LEGS, body_to_leg_local, leg_local_to_body
from aarukal_kinematics.leg_kinematics import forward_kinematics, inverse_kinematics

# Each leg's foot position at zero joint angles, in body_link coordinates.
# The reachable region sits around this point, not around (0, 0, 0) - that's
# the leg's own mount point on the body, not the body's centre.
REST_POSITION = {leg: leg_local_to_body(leg, *forward_kinematics(0.0, 0.0, 0.0)) for leg in LEGS}

# Row order in the GUI: right/left paired at each body position, front to
# back. Independent of body_frame.LEGS, which stays in its own order since
# self.positions is indexed by that tuple.
DISPLAY_ORDER = ("rf", "lf", "rm", "lm", "rr", "lr")

SPIN_RANGE = (-0.5, 0.5)
SPIN_STEP = 0.005
REACHABLE_TEXT = ("reachable", "#1a7f1a")
UNREACHABLE_TEXT = ("unreachable", "#b3261e")


class LegMovementCheck:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(JointState, "/joint_states", 10)
        self.joint_state = JointState()
        self.positions = []
        for leg in LEGS:
            for joint in ("coxa", "femur", "tibia"):
                self.joint_state.name.append(f"{joint}_joint_{leg}")
            self.positions += [0.0, 0.0, 0.0]

        self.root = tk.Tk()
        self.root.title("Leg Movement Check")
        self.status_labels = {}
        self.continuous_var = tk.BooleanVar(value=False)
        self._build_rows()

        self.root.after(100, self._publish_loop)

    def _build_rows(self):
        header = ("leg", "x", "y", "z", "status")
        for col, text in enumerate(header):
            ttk.Label(self.root, text=text, font=("", 9, "bold")).grid(row=0, column=col, padx=4, pady=2)

        row = 1
        for i, leg in enumerate(DISPLAY_ORDER):
            if i > 0 and i % 2 == 0:
                ttk.Separator(self.root, orient="horizontal").grid(
                    row=row, column=0, columnspan=len(header), sticky="ew", pady=4
                )
                row += 1

            ttk.Label(self.root, text=leg).grid(row=row, column=0, padx=4)
            vars3 = []
            for col, start_value in zip((1, 2, 3), REST_POSITION[leg]):
                var = tk.DoubleVar(value=round(start_value, 3))
                spin = tk.Spinbox(
                    self.root, from_=SPIN_RANGE[0], to=SPIN_RANGE[1],
                    increment=SPIN_STEP, textvariable=var, width=8,
                    command=lambda leg=leg: self._maybe_update(leg),
                )
                spin.bind("<Return>", lambda _, leg=leg: self._maybe_update(leg))
                spin.bind("<FocusOut>", lambda _, leg=leg: self._maybe_update(leg))
                spin.grid(row=row, column=col, padx=2, pady=2)
                vars3.append(var)
            setattr(self, f"_vars_{leg}", vars3)

            status = ttk.Label(self.root, text="reachable (resting)", foreground=REACHABLE_TEXT[1])
            status.grid(row=row, column=4, padx=4)
            self.status_labels[leg] = status

            row += 1

        ttk.Separator(self.root, orient="horizontal").grid(
            row=row, column=0, columnspan=len(header), sticky="ew", pady=4
        )
        row += 1

        ttk.Checkbutton(
            self.root, text="apply on change", variable=self.continuous_var
        ).grid(row=row, column=0, columnspan=2, padx=4, sticky="w")
        ttk.Button(self.root, text="Apply", command=self._apply_all).grid(row=row, column=2, padx=4)
        ttk.Button(self.root, text="Reset", command=self._reset_all).grid(row=row, column=3, padx=4)

    def _maybe_update(self, leg):
        if self.continuous_var.get():
            self._on_change(leg)

    def _apply_all(self):
        for leg in DISPLAY_ORDER:
            self._on_change(leg)

    def _reset_all(self):
        for leg in DISPLAY_ORDER:
            for var, value in zip(getattr(self, f"_vars_{leg}"), REST_POSITION[leg]):
                var.set(round(value, 3))
            self._on_change(leg)

    def _on_change(self, leg):
        try:
            x, y, z = (v.get() for v in getattr(self, f"_vars_{leg}"))
        except tk.TclError:
            return  # mid-edit, not a valid float yet

        local = body_to_leg_local(leg, x, y, z)
        solution = inverse_kinematics(*local)
        label = self.status_labels[leg]

        if solution is None:
            text, color = UNREACHABLE_TEXT
            label.configure(text=text, foreground=color)
            return

        text, color = REACHABLE_TEXT
        label.configure(text=text, foreground=color)
        base = 3 * LEGS.index(leg)
        self.positions[base:base + 3] = list(solution)

    def _publish_loop(self):
        self.joint_state.position = self.positions
        self.joint_state.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(self.joint_state)
        self.root.after(100, self._publish_loop)

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = Node("leg_movement_check")
    check = LegMovementCheck(node)
    check.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
