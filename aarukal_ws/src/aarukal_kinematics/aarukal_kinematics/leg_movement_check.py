#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Publishes a manually-set target for each leg, to check leg kinematics.'''

import signal
import sys

import rclpy
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QLabel,
    QPushButton,
    QWidget,
)
from rclpy.node import Node
from PyQt5.QtCore import QTimer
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


class LegMovementCheck(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.pub = node.create_publisher(JointState, "/joint_states", 10)
        self.joint_state = JointState()
        self.positions = []
        for leg in LEGS:
            for joint in ("coxa", "femur", "tibia"):
                self.joint_state.name.append(f"{joint}_joint_{leg}")
            self.positions += [0.0, 0.0, 0.0]

        self.setWindowTitle("Leg Movement Check")
        self.status_labels = {}
        self.spin_boxes = {}
        self._build_rows()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._publish_loop)
        self.timer.start(100)

    def _build_rows(self):
        layout = QGridLayout(self)
        header = ("leg", "x", "y", "z", "status")
        for col, text in enumerate(header):
            label = QLabel(text)
            label.setStyleSheet("font-weight: bold;")
            layout.addWidget(label, 0, col)

        row = 1
        for i, leg in enumerate(DISPLAY_ORDER):
            if i > 0 and i % 2 == 0:
                sep = QFrame()
                sep.setFrameShape(QFrame.HLine)
                sep.setFrameShadow(QFrame.Sunken)
                layout.addWidget(sep, row, 0, 1, len(header))
                row += 1

            layout.addWidget(QLabel(leg), row, 0)
            boxes = []
            for col, start_value in zip((1, 2, 3), REST_POSITION[leg]):
                box = QDoubleSpinBox()
                box.setRange(*SPIN_RANGE)
                box.setSingleStep(SPIN_STEP)
                box.setDecimals(3)
                box.setValue(round(start_value, 3))
                box.valueChanged.connect(lambda _, leg=leg: self._maybe_update(leg))
                layout.addWidget(box, row, col)
                boxes.append(box)
            self.spin_boxes[leg] = boxes

            status = QLabel("reachable (resting)")
            status.setStyleSheet(f"color: {REACHABLE_TEXT[1]};")
            layout.addWidget(status, row, 4)
            self.status_labels[leg] = status

            row += 1

        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setFrameShadow(QFrame.Sunken)
        layout.addWidget(sep, row, 0, 1, len(header))
        row += 1

        self.continuous_box = QCheckBox("apply on change")
        layout.addWidget(self.continuous_box, row, 0, 1, 2)
        apply_button = QPushButton("Apply")
        apply_button.clicked.connect(self._apply_all)
        layout.addWidget(apply_button, row, 2)
        reset_button = QPushButton("Reset")
        reset_button.clicked.connect(self._reset_all)
        layout.addWidget(reset_button, row, 3)

    def _maybe_update(self, leg):
        if self.continuous_box.isChecked():
            self._on_change(leg)

    def _apply_all(self):
        for leg in DISPLAY_ORDER:
            self._on_change(leg)

    def _reset_all(self):
        for leg in DISPLAY_ORDER:
            for box, value in zip(self.spin_boxes[leg], REST_POSITION[leg]):
                box.blockSignals(True)
                box.setValue(round(value, 3))
                box.blockSignals(False)
            self._on_change(leg)

    def _on_change(self, leg):
        x, y, z = (box.value() for box in self.spin_boxes[leg])

        local = body_to_leg_local(leg, x, y, z)
        solution = inverse_kinematics(*local)
        label = self.status_labels[leg]

        if solution is None:
            text, color = UNREACHABLE_TEXT
            label.setText(text)
            label.setStyleSheet(f"color: {color};")
            return

        text, color = REACHABLE_TEXT
        label.setText(text)
        label.setStyleSheet(f"color: {color};")
        base = 3 * LEGS.index(leg)
        self.positions[base:base + 3] = list(solution)

    def _publish_loop(self):
        self.joint_state.position = self.positions
        self.joint_state.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(self.joint_state)


def main():
    rclpy.init()
    node = Node("leg_movement_check")
    app = QApplication(sys.argv)
    check = LegMovementCheck(node)
    check.show()
    signal.signal(signal.SIGINT, lambda *args: app.quit())
    app.exec_()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
