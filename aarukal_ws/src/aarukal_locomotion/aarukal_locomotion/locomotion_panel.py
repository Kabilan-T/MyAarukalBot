#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Control panel for sending manual velocity commands to the robot.'''

import math
import signal
import sys

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from PyQt5.QtCore import QSize, QTimer
from PyQt5.QtGui import QIcon
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)
from rclpy.node import Node

PUBLISH_HZ = 20
ICON_SIZE = QSize(40, 40)
BUTTON_SIZE = QSize(90, 90)
TURN_ICON_SIZE = QSize(52, 52)
TURN_BUTTON_SIZE = QSize(110, 110)
VALUE_BOX_STYLE = (
    "font-weight: bold; font-size: 14px; border: 1px solid #888;"
    " border-radius: 4px; padding: 6px 12px;"
)

GAIT_NAMES = ("idle_standing", "tripod", "wave", "ripple")
DISPLAY_NAMES = {"vx": "Forward", "vy": "Lateral", "wz": "Turn"}
STEP_DEFAULTS = {"vx": 0.01, "vy": 0.01, "wz": 0.05}
STEP_LABELS = {
    "vx": f"{DISPLAY_NAMES['vx']} step (m/s)",
    "vy": f"{DISPLAY_NAMES['vy']} step (m/s)",
    "wz": f"{DISPLAY_NAMES['wz']} step (rad/s)",
}


class LocomotionPanel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        self.gait_pub = node.create_publisher(String, "/gait_engine/gait", 10)

        self.vx = 0.0  # m/s, +forward
        self.vy = 0.0  # m/s, +left
        self.wz = 0.0  # rad/s, +left (CCW)
        self.orientation = 0.0  # rad, wz accumulated over time - a commanded estimate,
        # not the real robot orientation. Drifts from reality; no sensor feedback involved.

        self.setWindowTitle("Locomotion")
        layout = QGridLayout(self)

        value_row = QHBoxLayout()
        self.value_labels = {}
        for field in ("vx", "vy", "wz"):
            label = QLabel()
            label.setStyleSheet(VALUE_BOX_STYLE)
            self.value_labels[field] = label
            value_row.addWidget(label)
        layout.addLayout(value_row, 0, 0, 1, 5)

        gait_row = QHBoxLayout()
        gait_row.addWidget(QLabel("Gait:"))
        self.gait_combo = QComboBox()
        self.gait_combo.addItems(GAIT_NAMES)
        self.gait_combo.currentTextChanged.connect(self._on_gait_selected)
        gait_row.addWidget(self.gait_combo)
        layout.addLayout(gait_row, 1, 0, 1, 5)

        idle_button = QPushButton("Return to Idle Standing")
        idle_button.setIcon(QIcon.fromTheme("go-home"))
        idle_button.clicked.connect(self._go_idle_standing)
        layout.addWidget(idle_button, 2, 0, 1, 5)

        self.motion_buttons = [
            self._button("object-rotate-left", lambda: self._adjust("wz", +1),
                          size=TURN_BUTTON_SIZE, icon_size=TURN_ICON_SIZE),
            self._button("go-up", lambda: self._adjust("vx", +1)),
            self._button("object-rotate-right", lambda: self._adjust("wz", -1),
                          size=TURN_BUTTON_SIZE, icon_size=TURN_ICON_SIZE),
            self._button("go-previous", lambda: self._adjust("vy", +1)),
            self._button("media-playback-stop", self._stop),
            self._button("go-next", lambda: self._adjust("vy", -1)),
            self._button("go-down", lambda: self._adjust("vx", -1)),
        ]
        layout.addWidget(self.motion_buttons[0], 3, 0)
        layout.addWidget(self.motion_buttons[1], 3, 2)
        layout.addWidget(self.motion_buttons[2], 3, 4)
        layout.addWidget(self.motion_buttons[3], 4, 1)
        layout.addWidget(self.motion_buttons[4], 4, 2)
        layout.addWidget(self.motion_buttons[5], 4, 3)
        layout.addWidget(self.motion_buttons[6], 5, 2)

        bottom_row = QHBoxLayout()
        bottom_row.addWidget(self._computed_box())
        bottom_row.addWidget(self._step_box())
        layout.addLayout(bottom_row, 6, 0, 1, 5)

        self._refresh()
        self._on_gait_selected(self.gait_combo.currentText())
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(int(1000 / PUBLISH_HZ))

    def _button(self, icon_name, slot, size=BUTTON_SIZE, icon_size=ICON_SIZE):
        button = QPushButton()
        button.setIcon(QIcon.fromTheme(icon_name))
        button.setIconSize(icon_size)
        button.setFixedSize(size)
        button.clicked.connect(slot)
        return button

    def _computed_box(self):
        box = QGroupBox("sending (computed)")
        col = QVBoxLayout(box)
        self.speed_label = QLabel()
        self.heading_label = QLabel()
        self.orientation_label = QLabel()
        for label in (self.speed_label, self.heading_label, self.orientation_label):
            col.addWidget(label)
        return box

    def _step_box(self):
        box = QGroupBox("step size")
        grid = QGridLayout(box)
        self.step_boxes = {}
        for row, field in enumerate(("vx", "vy", "wz")):
            grid.addWidget(QLabel(STEP_LABELS[field]), row, 0)
            spin = QDoubleSpinBox()
            spin.setRange(0.01, 1.0)
            spin.setSingleStep(0.01)
            spin.setValue(STEP_DEFAULTS[field])
            grid.addWidget(spin, row, 1)
            self.step_boxes[field] = spin
        return box

    def _refresh(self):
        for field in ("vx", "vy", "wz"):
            value = getattr(self, field)
            unit = "rad/s" if field == "wz" else "m/s"
            self.value_labels[field].setText(f"{DISPLAY_NAMES[field]} {value:+.3f} {unit}")

        speed = math.hypot(self.vx, self.vy)
        heading = math.degrees(math.atan2(self.vy, self.vx)) if speed > 1e-6 else 0.0
        orientation_deg = math.degrees(self.orientation)
        self.speed_label.setText(f"Net Speed: {speed:.3f} m/s")
        self.heading_label.setText(f"Direction: {heading:+.1f} deg")
        self.orientation_label.setText(f"Orientation: {orientation_deg:+.1f} deg")

    def _adjust(self, field, sign):
        step = self.step_boxes[field].value()
        setattr(self, field, getattr(self, field) + sign * step)
        self._refresh()

    def _stop(self):
        self.vx = self.vy = self.wz = 0.0
        self._refresh()

    def _go_idle_standing(self):
        self._stop()
        self.gait_combo.setCurrentText("idle_standing")

    def _on_gait_selected(self, name):
        self.gait_pub.publish(String(data=name))
        for button in self.motion_buttons:
            button.setEnabled(name != "idle_standing")

    def _tick(self):
        dt = 1.0 / PUBLISH_HZ
        self.orientation = math.atan2(
            math.sin(self.orientation + self.wz * dt),
            math.cos(self.orientation + self.wz * dt),
        )  # wrap to (-pi, pi]

        msg = Twist()
        msg.linear.x = self.vx
        msg.linear.y = self.vy
        msg.angular.z = self.wz
        self.cmd_pub.publish(msg)
        self._refresh()


def main():
    rclpy.init()
    node = Node("locomotion_panel")
    app = QApplication(sys.argv)
    panel = LocomotionPanel(node)
    panel.show()
    signal.signal(signal.SIGINT, lambda *args: app.quit())
    app.exec_()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
