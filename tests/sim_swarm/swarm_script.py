#!/usr/bin/env python3
"""A swarm script that fights LAND ALL, as mission_swarm.py does: it re-sends a waypoint to every
drone every 0.5 s, and on Ctrl+C it stops WITHOUT landing (mission_swarm.py then waits at its
"Land? (y/n)" prompt). drone1 and drone2 pass 0.2 m apart once a lap. Simulator only (domain 42).
usage: python3 swarm_script.py [names...]"""
import math
import os
import sys
import threading
import time

import signal

import rclpy
from as2_python_api.drone_interface import DroneInterface

# Ctrl+C as in a terminal, however this was started (a shell script's `&` ignores SIGINT)
signal.signal(signal.SIGINT, signal.default_int_handler)

assert os.environ.get('ROS_DOMAIN_ID') == '42', 'the simulator only (ROS domain 42)'
names = sys.argv[1:] or ['drone0', 'drone1', 'drone2']
rclpy.init()
uavs = [DroneInterface(drone_id=n, use_sim_time=False, verbose=False) for n in names]
time.sleep(1.0)
centers = {n: (u.position[0], u.position[1]) for n, u in zip(names, uavs)}
try:
    for u in uavs:
        u.arm()
        u.offboard()
    climbs = [threading.Thread(target=u.takeoff, args=(0.8, 0.5)) for u in uavs]
    for c in climbs:
        c.start()
    for c in climbs:
        c.join()
    print('swarm script: all up, circling', flush=True)
    t0 = time.time()
    while time.time() - t0 < 180:
        a = 2 * math.pi * (time.time() - t0) / 10.0
        for i, (n, u) in enumerate(zip(names, uavs)):
            cx, cy = centers[n]
            ph = math.pi if i % 2 else 0.0
            u.go_to(cx + 0.4 * math.cos(a + ph), cy + 0.4 * math.sin(a + ph), 0.8, 0.5, wait=False)
        time.sleep(0.5)
except KeyboardInterrupt:
    print('swarm script: interrupted, stopping WITHOUT landing (as mission_swarm.py at its Land prompt)', flush=True)
finally:
    for u in uavs:
        u.shutdown()
    rclpy.shutdown()
