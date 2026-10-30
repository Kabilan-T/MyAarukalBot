#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''How joint_status tells the others about a broken joint.'''

from rclpy.qos import DurabilityPolicy, QoSProfile

FAILED_TOPIC = "/joint_status/failed"  # std_msgs/String, name of the broken joint, empty = all OK
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # late subscribers get the last value
