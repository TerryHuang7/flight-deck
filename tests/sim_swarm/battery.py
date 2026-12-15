#!/usr/bin/env python3
"""A battery reading for simulated drones (the multirotor simulator publishes none, and
swarm_hold.py, like mission_autofly.py, will not fly without one). Simulator only (domain 42).
usage: python3 battery.py [--volts 3.9] names..."""
import argparse
import os
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

assert os.environ.get('ROS_DOMAIN_ID') == '42', 'the simulator only (ROS domain 42)'
ap = argparse.ArgumentParser()
ap.add_argument('--volts', type=float, default=3.9)
ap.add_argument('names', nargs='+')
args = ap.parse_args()
rclpy.init()
node = rclpy.create_node('fake_batteries')
pubs = [node.create_publisher(BatteryState, f'/{n}/sensor_measurements/battery', qos_profile_sensor_data) for n in args.names]
try:
    while rclpy.ok():
        for p in pubs:
            m = BatteryState()
            m.voltage = args.volts
            p.publish(m)
        time.sleep(0.2)
except KeyboardInterrupt:
    pass
