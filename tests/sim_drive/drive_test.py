#!/usr/bin/env python3
"""Fly mission_autofly.py --hold --drive in Aerostack2's simulator (ROS domain 42) with key
states on stdin, as Flight Deck's helper writes them, and measure what the drone does.

Run A: forward, stop, turn left 90 deg, forward into the fence, up into the ceiling, a page
that dies mid-key (stale), then stdin closed (helper gone): it must land by itself.
Run B: forward, then Ctrl+C (Land) while moving: it must stop and land.
"""
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from as2_msgs.msg import ControllerInfo
from rclpy.qos import qos_profile_sensor_data

BRUSHLESS = os.environ.get("BRUSHLESS_DIR", "/home/drone/project_gazebo_ws/src/project_crazyflie_brushless")
assert os.environ.get('ROS_DOMAIN_ID') == '42', 'run on ROS domain 42 only'

rclpy.init()
node = rclpy.create_node('drive_test')
pose = {}


def on_pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    pose.update(x=p.x, y=p.y, z=p.z, yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), t=time.time())


node.create_subscription(PoseStamped, '/crazy01/self_localization/pose', on_pose, qos_profile_sensor_data)
ctrl = {}
node.create_subscription(ControllerInfo, '/crazy01/controller/info',
                         lambda m: ctrl.update(inp=(m.input_control_mode.control_mode, m.input_control_mode.yaw_mode)), 10)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

results = []


def report(name, ok, detail):
    results.append(ok)
    print(f'{"PASS" if ok else "FAIL"} {name}: {detail}', flush=True)


def snap():
    return dict(pose)


class Mission:
    def __init__(self):
        self.lines = []
        self.proc = subprocess.Popen(
            ['python3', '-u', 'mission_autofly.py', '-n', 'crazy01', '--hold', '--drive', '--height', '0.5'],
            cwd=BRUSHLESS, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            start_new_session=True)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for raw in self.proc.stdout:
            text = raw.decode(errors='replace').rstrip()
            self.lines.append(text)
            print(f'    [mission] {text}', flush=True)

    def wait_line(self, text, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if any(text in t for t in self.lines):
                return True
            if self.proc.poll() is not None:
                return any(text in t for t in self.lines)
            time.sleep(0.05)
        return False

    def send(self, cmd):
        self.proc.stdin.write(f'drive {" ".join(str(c) for c in cmd)}\n'.encode())
        self.proc.stdin.flush()

    def hold(self, cmd, seconds):
        """Like Flight Deck: the key state every 0.1 s while held, one release at the end."""
        end = time.time() + seconds
        while time.time() < end:
            self.send(cmd)
            time.sleep(0.1)
        self.send((0, 0, 0, 0))


def dist(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------ run A
end = time.time() + 30
while not pose and time.time() < end:
    time.sleep(0.1)
assert pose, 'no pose from the simulator'
ground = snap()
print(f'ground: x {ground["x"]:.2f} y {ground["y"]:.2f} z {ground["z"]:.2f}', flush=True)
m = Mission()
assert m.wait_line('Keyboard driving on', 90), 'driving never started'
time.sleep(1.0)
home = snap()
yaw0 = home['yaw']
print(f'home: x {home["x"]:.2f} y {home["y"]:.2f} z {home["z"]:.2f} yaw {math.degrees(yaw0):.0f}', flush=True)

m.hold((1, 0, 0, 0), 2.0)
time.sleep(0.5)
a = snap()
time.sleep(1.0)
b = snap()
along = (a['x'] - home['x']) * math.cos(yaw0) + (a['y'] - home['y']) * math.sin(yaw0)
side = -(a['x'] - home['x']) * math.sin(yaw0) + (a['y'] - home['y']) * math.cos(yaw0)
report('W 2 s moves forward along the nose', 0.45 <= along <= 0.7 and abs(side) < 0.1, f'{along:.2f} m forward, {side:+.2f} m sideways')
report('released: it stops and holds', dist(a, b) < 0.05, f'{dist(a, b):.3f} m in the second after')

print(f'before Q: controller {ctrl.get("inp")} yaw {math.degrees(pose["yaw"]):.0f}', flush=True)
t_q = time.time()
end_q = t_q + 2.0
while time.time() < end_q:
    m.send((0, 0, 0, 1))
    time.sleep(0.1)
    print(f'  Q t+{time.time() - t_q:.1f}s controller {ctrl.get("inp")} yaw {math.degrees(pose["yaw"]):.0f}', flush=True)
m.send((0, 0, 0, 0))
time.sleep(1.0)
c = snap()
turned = math.degrees(wrap(c['yaw'] - yaw0))
report('Q 2 s turns left about 90 deg', 70 <= turned <= 105, f'{turned:+.0f} deg')
t0 = snap()
m.hold((1, 0, 0, 0), 0.3)
time.sleep(1.5)
t1 = snap()
report('a 0.3 s tap of W moves it (no dead time)', 0.01 <= dist(t0, t1) <= 0.2, f'{dist(t0, t1):.3f} m')

m.hold((1, 0, 0, 0), 10.0)
time.sleep(1.0)
d = snap()
off = max(abs(d['x'] - home['x']), abs(d['y'] - home['y']))
report('W 10 s stops at the 1 m fence', 0.8 <= off <= 1.1, f'{off:.2f} m from the take-off point (x {d["x"] - home["x"]:+.2f}, y {d["y"] - home["y"]:+.2f})')
heading = math.atan2(d['y'] - c['y'], d['x'] - c['x'])
report('...going the way it then faced', abs(math.degrees(wrap(heading - c['yaw']))) < 25, f'moved at {math.degrees(heading):.0f} deg, faced {math.degrees(c["yaw"]):.0f} deg')

m.hold((0, 0, 1, 0), 5.0)
time.sleep(1.0)
e = snap()
height = e['z'] - ground['z']
report('R 5 s stops at the 1.0 m ceiling', 0.85 <= height <= 1.1, f'{height:.2f} m above the floor')

m.hold((-1, 0, -1, 0), 3.0)  # back towards home, and down
time.sleep(1.0)
f0 = snap()
m.send((0, -1, 0, 0))  # a page that dies with D held: one key state, then silence
time.sleep(2.5)
f1 = snap()
report('a page that dies mid-key: it stops within 0.3 s', dist(f0, f1) < 0.25, f'{dist(f0, f1):.2f} m after the last key state')

m.proc.stdin.close()  # the helper gone
landed = m.wait_line('Disarmed', 40)
m.proc.wait(timeout=20)
g = snap()
report('stdin closed (helper gone): it lands by itself', landed and any('helper is gone' in t for t in m.lines)
       and g['z'] - ground['z'] < 0.1, f'exit {m.proc.returncode}, {g["z"] - ground["z"]:.2f} m up')

# ------------------------------------------------------------------ run B
time.sleep(3)
m = Mission()
assert m.wait_line('Keyboard driving on', 90), 'driving never started (run B)'
time.sleep(1.0)
start = snap()
t_end = time.time() + 1.5
while time.time() < t_end:
    m.send((0, 1, 0, 0))
    time.sleep(0.1)
moving = snap()
os.killpg(m.proc.pid, signal.SIGINT)  # Land while A is still held (the helper stops forwarding keys)
landed = m.wait_line('Disarmed', 40)
m.proc.wait(timeout=20)
h = snap()
report('Land while moving: stops, lands, disarms', landed and h['z'] - ground['z'] < 0.1 and dist(moving, h) < 0.35
       and not any('KILL SWITCH' in t for t in m.lines),
       f'{dist(start, moving):.2f} m driven, then {dist(moving, h):.2f} m more before landing; exit {m.proc.returncode}')

# ------------------------------------------------------------------ run C: the helper dies
# Both pipes break at once: stdin ends and nobody reads stdout any more.
time.sleep(3)
proc = subprocess.Popen(['python3', '-u', 'mission_autofly.py', '-n', 'crazy01', '--hold', '--drive', '--height', '0.5'],
                        cwd=BRUSHLESS, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        start_new_session=True)
end = time.time() + 90
while time.time() < end:
    line = proc.stdout.readline().decode(errors='replace')
    if not line or 'Keyboard driving on' in line:
        break
time.sleep(1.0)
up = snap()
proc.stdout.close()
proc.stdin.close()
try:
    proc.wait(timeout=40)
except subprocess.TimeoutExpired:
    pass
k = snap()
report('the helper dies (stdin ends, stdout unread): it still lands and exits',
       proc.returncode is not None and up['z'] - ground['z'] > 0.3 and k['z'] - ground['z'] < 0.1,
       f'was {up["z"] - ground["z"]:.2f} m up, now {k["z"] - ground["z"]:.2f} m; exit {proc.returncode}')
if proc.returncode is None:
    os.killpg(proc.pid, signal.SIGKILL)

print(f'{sum(results)}/{len(results)} passed', flush=True)
sys.exit(0 if all(results) else 1)
