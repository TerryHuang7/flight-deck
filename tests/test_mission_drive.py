#!/usr/bin/env python3
"""Unit tests for mission_autofly.py --drive: the speeds, the fence and the key reader.

These are the limits Flight Deck's keyboard driving relies on, whatever the page sends.
Needs ROS 2 and CW2's install sourced (the script imports rclpy and Aerostack2 at the top):
  source /opt/ros/humble/setup.bash; source ~/challenge_multi_drone_cw/install/setup.bash
  python3 tests/test_mission_drive.py
"""
import math
import os
import sys

sys.path.insert(0, os.environ.get('BRUSHLESS_DIR', '/home/drone/project_gazebo_ws/src/project_crazyflie_brushless'))
import mission_autofly as m  # noqa: E402

failures = 0


def check(name, ok, detail=''):
    global failures
    print(f'{"PASS" if ok else "FAIL"} {name}{"" if ok else f": {detail}"}')
    failures += not ok


def close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


S, VZ, W = m.DRIVE_SPEED, m.DRIVE_VZ, m.DRIVE_YAW_RATE
HOME, GROUND = (2.0, -1.0, 0.5), 0.02  # take-off point in the arena; floor height
mid = (2.0, -1.0, 0.52 + 0.5)  # at home, 0.5 m up

# fence_axis
check('free: the full speed', m.fence_axis(0.3, 0.0, -1, 1) == 0.3)
check('near the fence: slowed', abs(m.fence_axis(0.3, 0.9, -1, 1) - 0.1) < 1e-9, m.fence_axis(0.3, 0.9, -1, 1))
check('at the fence: stopped', m.fence_axis(0.3, 1.0, -1, 1) == 0.0)
check('outside: no further out', m.fence_axis(0.3, 1.3, -1, 1) == 0.0)
check('outside: back in at full speed', m.fence_axis(-0.3, 1.3, -1, 1) == -0.3)
check('other side mirrored', abs(m.fence_axis(-0.3, -0.95, -1, 1) + 0.05) < 1e-9)

# drive_velocity: the drone's own directions, then the fence
check('forward, facing +x', close(m.drive_velocity((1, 0, 0, 0), mid, 0.0, HOME, GROUND), (S, 0, 0, 0)))
check('forward, facing +y', close(m.drive_velocity((1, 0, 0, 0), mid, math.pi / 2, HOME, GROUND), (0, S, 0, 0)))
check('left, facing +x is +y', close(m.drive_velocity((0, 1, 0, 0), mid, 0.0, HOME, GROUND), (0, S, 0, 0)))
check('back, facing -x is +x', close(m.drive_velocity((-1, 0, 0, 0), mid, math.pi, HOME, GROUND), (S, 0, 0, 0)))
v = m.drive_velocity((1, 1, 0, 0), mid, 0.3, HOME, GROUND)
check('diagonal no faster', abs(math.hypot(v[0], v[1]) - S) < 1e-9, v)
check('turn left (Q) is +yaw rate', m.drive_velocity((0, 0, 0, 1), mid, 0, HOME, GROUND)[3] == W)
check('values beyond 1 count as 1', close(m.drive_velocity((5, 0, -7, 0), mid, 0, HOME, GROUND), (S, 0, -VZ, 0)))
near_x = (HOME[0] + 0.95, HOME[1], mid[2])
check('fence ahead slows forward', abs(m.drive_velocity((1, 0, 0, 0), near_x, 0, HOME, GROUND)[0] - 0.05) < 1e-9)
check('fence behind: forward away from it is free', m.drive_velocity((-1, 0, 0, 0), near_x, 0, HOME, GROUND)[0] == -S)
top = (HOME[0], HOME[1], GROUND + m.DRIVE_HEIGHT[1])
bottom = (HOME[0], HOME[1], GROUND + m.DRIVE_HEIGHT[0])
check('ceiling: no higher', m.drive_velocity((0, 0, 1, 0), top, 0, HOME, GROUND)[2] == 0.0)
check('floor margin: no lower', m.drive_velocity((0, 0, -1, 0), bottom, 0, HOME, GROUND)[2] == 0.0)
check('ceiling: down is free', m.drive_velocity((0, 0, -1, 0), top, 0, HOME, GROUND)[2] == -VZ)

# Holding still (no Aerostack2 hover: its mode switch takes about a second)
check('toward: proportional', abs(m.toward(1.0, 0.8, 1.0, 0.3) - 0.2) < 1e-9)
check('toward: clamped', m.toward(5.0, 0.0, 1.0, 0.3) == 0.3 and m.toward(-5.0, 0.0, 1.0, 0.3) == -0.3)
st = m.Stillness()
check('keys down: driving, nothing held', st.update(True, 10.0, (1.0, 2.0)) is None)
check('released: brakes first', st.update(False, 10.1, (1.1, 2.0)) == 'brake')
check('still braking at 0.29 s', st.update(False, 10.39, (1.15, 2.0)) == 'brake')
check('then holds where it stopped', st.update(False, 10.4, (1.16, 2.0)) == (1.16, 2.0))
check('and keeps that point', st.update(False, 11.0, (1.20, 2.0)) == (1.16, 2.0))
check('a new key press forgets it', st.update(True, 11.1, (1.2, 2.0)) is None and st.target is None)
st = m.Stillness()
st.update(True, 20.0, 0.5)
st.update(False, 20.0, 0.5, moving=True)
check('still moving after 0.3 s: keeps braking', st.update(False, 20.5, 0.55, moving=True) == 'brake')
check('slowed down: holds there', st.update(False, 20.6, 0.56, moving=False) == 0.56)
st = m.Stillness()
st.update(False, 30.0, 0.0, moving=True)
check('braking gives up at 1 s even if it still moves', st.update(False, 31.0, 0.2, moving=True) == 0.2)

# DriveCommands: non-blocking, newest line wins, rubbish ignored, end of input noticed
r, w = os.pipe()
reader = m.DriveCommands(os.fdopen(r, 'rb', buffering=0))
check('nothing yet', reader.poll() is None and not reader.closed)
os.write(w, b'drive 1 0 0 0\n')
check('one key state', reader.poll() == (1, 0, 0, 0))
os.write(w, b'drive 0 1 0 0\ndrive 0 0 1 0\nhello\ndrive x 0 0 0\ndrive 0 0 0 -1\n')
check('the newest wins, rubbish ignored', reader.poll() == (0, 0, 0, -1))
os.write(w, b'drive 9 0')
check('half a line waits', reader.poll() is None)
os.write(w, b' 0 0\n')
check('then it counts (clamped)', reader.poll() == (1, 0, 0, 0))
os.close(w)
reader.poll()
check('end of input (the helper gone)', reader.closed)

print(f'{"all passed" if not failures else f"{failures} FAILED"}')
sys.exit(1 if failures else 0)
