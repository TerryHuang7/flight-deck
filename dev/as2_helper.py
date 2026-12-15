#!/usr/bin/env python3
"""Flight Deck's Aerostack2 helper: lets the page fly the Brushless (crazy01) under
OptiTrack through the project's own scripts.

A web page cannot start programs, so this runs on the drone laptop, next to
Aerostack2, and does only these things, whatever the page sends:
  takeoff  start Aerostack2 with ./start_terminals.bash --optitrack (its three
           terminal windows open as usual), wait until Aerostack2 reports crazy01
           connected, then run  mission_autofly.py -n crazy01 --hold --height H
  drive    the page's keys (forward, left, up, turn: each -1, 0 or 1) to the script's stdin
           (mission_autofly.py --drive), which holds the speeds, the fence and the timeouts
  land     one Ctrl+C to the mission script: its own stop-and-land
  stop     Aerostack2's kill switch (AlertEvent KILL_SWITCH on /crazy01/alert_event),
           published directly, as mission_autofly.py's second Ctrl+C does: the
           motors stop at once. Then the script's one Ctrl+C, so that it ends.
After every flight it stops Aerostack2 (./stop_tmuxinator.bash crazy01) and tells the
page the Crazyradio is free again. It streams Aerostack2's state, the drone's pose
(from OptiTrack, through Aerostack2), the battery and the script's output.

Safety:
  - mission_autofly.py takes a SECOND Ctrl+C as its kill switch. So the script gets
    exactly one per flight from here, however often Land is pressed, and it runs in
    its own session: a Ctrl+C typed in a terminal never reaches it directly.
  - If the page goes away during a flight (tab closed or reloaded), the drone lands.
  - Ctrl+C in this terminal (or start.sh's) during a flight lands the drone, stops
    Aerostack2, then exits; Ctrl+C again cuts the motors, as in mission_autofly.py.
    A plain kill (SIGTERM) or a closed terminal (SIGHUP) lands too, never cuts.
  - The flight is refused if brushless_env.bash says the patched Crazyflie platform
    is not the one found, exactly as that warning tells a person not to fly.
  - It listens on 127.0.0.1 only and accepts pages from --origin only (browsers let
    any website open a WebSocket to localhost).

Needs ROS 2 with CW2's install (as2_msgs): ./start.sh runs it through
brushless_env.bash. --simulate needs neither: it fakes Aerostack2 and the flight, for
testing the page (nothing is started, nothing flies).

usage: python3 dev/as2_helper.py [--port 8767] [--origin http://127.0.0.1:8765]
                                 [--project DIR] [--simulate]
"""
import argparse
import asyncio
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

import websockets

NAMESPACE = 'crazy01'  # config/config_optitrack.yaml: AS2 namespace and Motive rigid body
DRIVE_READY = 'Keyboard driving on'  # mission_autofly.py --drive prints it once keys count
# The Crazyflie platform node, which holds the Crazyradio: its executable starts the command line
# (…/lib/as2_platform_crazyflie/as2_platform_crazyflie_swarm_node). A bare "as2_platform_crazyflie"
# also matches anything that merely mentions the package, e.g. a path to its config files.
PLATFORM_PROCESS = r'^\S*lib/as2_platform_crazyflie/as2_platform_crazyflie'
MOCAP_TOPIC = '/optitrack/rigid_bodies'  # config/config_optitrack.yaml: mocap_topic
MIN_MOCAP_HZ = 30  # mission_autofly.py MIN_MOCAP_HZ: fewer frames/s of the drone and it refuses
# The mission script's output, for the third window (start_terminals.bash --watch=FILE).
MISSION_LOG = Path(os.environ.get('XDG_RUNTIME_DIR') or tempfile.gettempdir()) / 'flight_deck_mission.log'
FLIGHT_OVER = '=== Flight over'  # the log's last line: the window stops following there
NET_CHECK_S = 2.0  # how often to look for a change of this laptop's network
# Flight review: every armed Aerostack2 flight of these drones is recorded, whoever flies it.
FLIGHTS_DIR = Path(__file__).resolve().parent.parent / 'flights'  # .gitignore'd: never published
WATCH = {'crazy01': 'optitrack', 'cf_brushless': 'flow'}  # namespace -> setup (config_optitrack.yaml, config.yaml)
HEIGHTS = (0.5, 0.7, 1.0)  # what the page offers; mission_autofly.py accepts 0.4 to 1.5
CONNECT_TIMEOUT_S = 60  # Aerostack2 start until crazy01 reports connected
STOP_TIMEOUT_S = 20  # stop script until the Crazyflie platform has let go of the radio
END_AFTER_KILL_S = 20  # after STOP, how long the mission script may take to end by itself
# Multi mode's swarm take-off (op swarm_takeoff): Flight Deck starts Aerostack2 for exactly the
# drones ticked on the page, then dev/swarm_hold.py takes them off, holds and lands them.
SWARM_MAX = 8
SWARM_NAME_RE = re.compile(r'[A-Za-z_][A-Za-z0-9_]{0,31}')  # a ROS namespace (js/fleetstore.js NAME_RE)
SWARM_URI_RE = re.compile(r'radio://0/(\d{1,3})/(250K|1M|2M)/[0-9A-Fa-f]{10}')
SWARM_HOLD = Path(__file__).resolve().parent / 'swarm_hold.py'
CW2_WS = Path(os.environ.get('CW2_WS', '/home/drone/challenge_multi_drone_cw'))  # its install has the patched Crazyflie platform
SWARM_SIM_CONFIG = CW2_WS / 'src/challenge_multi_drone/config_sim/config_multicopter'  # --swarm-sim (tests)
SWARM_LAND_WAIT_S = 45  # before stopping Aerostack2, a drone still in the air is landed first: this long at most
STATE_NAMES = {-1: 'EMERGENCY', 0: 'DISARMED', 1: 'LANDED', 2: 'TAKING_OFF', 3: 'FLYING', 4: 'LANDING'}
# Printed by bash -i without a terminal: noise, not news.
BASH_NOISE = ('bash: cannot set terminal process group', 'bash: no job control in this shell')


def log(text):
    """Print to the terminal that started the helper, if it is still there (closed: SIGHUP)."""
    try:
        print(text, flush=True)
    except OSError:
        pass


def local_addresses():
    """This laptop's IPv4 addresses (not loopback or docker), or None if they cannot be read.
    ROS 2's DDS announces the addresses it found when it started, so after the laptop joins
    another network (the arena Wi-Fi) it can neither find nor be found until it restarts."""
    try:
        out = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    addrs = set()
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[1] != 'lo' and not parts[1].startswith(('docker', 'br-', 'veth')):
            addrs.add(f'{parts[1]} {parts[3]}')
    return frozenset(addrs)


def runs_python(pid):
    """Has bash exec'd Python yet? Until then a Ctrl+C could be lost in bash's start-up."""
    try:
        with open(f'/proc/{pid}/comm') as f:
            return f.read().startswith('python')
    except OSError:
        return False


def yaw_of(q):
    """Yaw (rad) of a geometry_msgs quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def find_script(ns):
    """The Python script flying `ns`, best guess from the running processes (or None)."""
    found = find_scripts([ns])
    return found[0][1] if found else None


def kill_all(links, repeats=50):
    """The kill switch to several drones, interleaved: every drone in each round, for 0.5 s."""
    for i in range(repeats):
        for link in links:
            link.kill_switch(repeats=1)
        if i + 1 < repeats:
            time.sleep(0.01)


def find_scripts(names):
    """Python scripts flying these drones: [(pid, 'script args')]. A script counts if one of
    the names is among its arguments, or if its name says mission or swarm and it gives no -n
    (it flies its default names, as mission_swarm.py does)."""
    me = os.getpid()
    out = []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit() or int(d.name) == me:
            continue
        try:
            args = (d / 'cmdline').read_bytes().decode(errors='replace').split('\0')[:-1]
        except OSError:
            continue
        if not args or 'python' not in Path(args[0]).name:
            continue
        py = [a for a in args[1:] if a.endswith('.py') and 'as2_helper' not in a and '/ros2' not in a]
        if not py:
            continue
        rest = args[args.index(py[0]) + 1:]
        mission = any(w in Path(py[0]).name.lower() for w in ('mission', 'swarm'))
        if any(n in rest for n in names) or (mission and '-n' not in rest and '--namespaces' not in rest):
            out.append((int(d.name), ' '.join([Path(py[0]).name] + rest)))
    return out


class FlightRecorder:
    """Every armed Aerostack2 flight of one drone, whoever flies it (Flight Deck or a script),
    saved as a Flight Deck flight log (js/review.js) in FLIGHTS_DIR. Fed from the ROS thread
    (pose, setpoints, battery, platform state) and from the helper (keys, its script's lines)."""

    PRE_S = 3  # kept from before the arming: the drone on the floor
    POSE_DT = 0.04  # 25 Hz path
    REF_DT = 0.04
    BATTERY_DT = 0.5
    END_AFTER_S = 1.0  # disarmed this long: the flight is over
    END_ON_FLOOR_S = 3.0  # or landed (or stopped) this long, even still armed
    SILENT_S = 3.0  # Aerostack2 quiet this long (stopped): the flight is over

    def __init__(self, ns, setup, on_saved, folder=FLIGHTS_DIR, flown_by=lambda: None):
        self.ns, self.setup, self.on_saved, self.folder, self.flown_by = ns, setup, on_saved, folder, flown_by
        self.lock = threading.Lock()
        self._reset()

    def _reset(self):
        self.pose = deque()  # (t, x, y, z, yaw)
        self.ref = []
        self.battery = []
        self.events = []
        self.recording = False
        self.start = 0.0
        self.airborne = False
        self.state = None
        self.armed = None
        self.info_at = 0.0
        self.disarmed_at = None
        self.floor_at = None
        self.how = None
        self.target = None
        self.fence = None
        self.took_off_ref_z = None

    # ---- feeds
    def on_pose(self, t, x, y, z, yaw):
        with self.lock:
            if self.pose and t - self.pose[-1][0] < self.POSE_DT - 0.002:  # 2 ms: timing jitter
                return
            self.pose.append((t, x, y, z, yaw))
            if not self.recording:
                while self.pose and t - self.pose[0][0] > self.PRE_S:
                    self.pose.popleft()
            elif len(self.pose) > 1 and z - self.pose[0][3] > 0.1:
                self.airborne = True

    def on_ref(self, t, x, y, z):
        with self.lock:
            if self.state == 'TAKING_OFF':
                self.took_off_ref_z = z
            if self.recording and (not self.ref or t - self.ref[-1][0] >= self.REF_DT - 0.002):
                self.ref.append((t, x, y, z))

    def on_battery(self, t, v):
        with self.lock:
            if not self.recording:
                self.battery = [(t, v)]  # the battery just before
            elif not self.battery or t - self.battery[-1][0] >= self.BATTERY_DT:
                self.battery.append((t, v))

    def on_info(self, t, armed, state):
        saved = None
        with self.lock:
            self.info_at = t
            if (armed or state in ('TAKING_OFF', 'FLYING')) and not self.recording:
                self._begin(t)
            if self.recording:
                if self.armed is not None and armed != self.armed:
                    self._event(t, 'armed' if armed else 'disarmed')
                if state != self.state:
                    if state == 'TAKING_OFF':
                        self._event(t, 'takeoff')
                    elif state == 'FLYING' and self.state == 'TAKING_OFF':
                        self._event(t, 'flying')
                        if self.target is None and self.took_off_ref_z is not None and self.pose:
                            self.target = round(self.took_off_ref_z - self.pose[0][3], 3)
                    elif state == 'LANDING':
                        self._event(t, 'landing')
                    elif state in ('LANDED', 'DISARMED') and self.state in ('LANDING', 'FLYING', 'TAKING_OFF'):
                        self._event(t, 'landed')
                    elif state == 'EMERGENCY' and not any(e['kind'] == 'stop' for e in self.events):
                        self._event(t, 'stop')  # once: the kill switch's alert may have said so already
                    if state in ('TAKING_OFF', 'FLYING', 'LANDING'):
                        self.airborne = True
                self.disarmed_at = None if armed else (self.disarmed_at or t)
                down = self.airborne and state in ('LANDED', 'DISARMED', 'EMERGENCY')
                self.floor_at = (self.floor_at or t) if down else None
                if ((self.disarmed_at is not None and t - self.disarmed_at >= self.END_AFTER_S)
                        or (self.floor_at is not None and t - self.floor_at >= self.END_ON_FLOOR_S)):
                    saved = self._finish()
            self.state, self.armed = state, armed
        if saved:
            self.on_saved(saved)

    def on_alert(self, t, kill_switch):
        with self.lock:
            if self.recording and kill_switch and not any(e['kind'] == 'stop' for e in self.events):
                self._event(t, 'stop')

    def note(self, kind, text=None, t=None):
        """From the helper: 'keys' (which keys), 'drive' (its line), 'target', 'note'."""
        t = time.time() if t is None else t
        with self.lock:
            if kind == 'target':
                self.target = float(text)
                return
            if not self.recording:
                return
            if kind == 'drive' and self.pose:
                # "Keyboard driving on: 0.3 m/s, within 1.0 m of the take-off point and 0.3 to 1.0 m high"
                m = re.search(r'within ([\d.]+) m .*?([\d.]+) to ([\d.]+) m high', text or '')
                if m:
                    _, x, y, _, _ = self.pose[-1]
                    self.fence = {'x': round(x, 3), 'y': round(y, 3), 'half': float(m[1]), 'zmin': float(m[2]), 'zmax': float(m[3])}
            self._event(t, kind, text)

    def tick(self, t=None):
        """Ends a recording whose Aerostack2 went quiet (stopped mid-flight, or crashed)."""
        t = time.time() if t is None else t
        saved = None
        with self.lock:
            if self.recording and t - self.info_at > self.SILENT_S:
                self._event(self.info_at, 'note', 'Aerostack2 stopped reporting')
                saved = self._finish()
        if saved:
            self.on_saved(saved)

    # ---- the log
    def _begin(self, t):
        self.recording = True
        self.start = self.pose[0][0] if self.pose else t
        self.battery = [(max(bt, self.start), v) for bt, v in self.battery]
        script = None if self.flown_by() else find_script(self.ns)
        self.how = self.flown_by() or (f'script: {script}' if script else 'Aerostack2 (script not found)')

    def _event(self, t, kind, text=None):
        e = {'t': round(max(0.0, t - self.start), 3), 'kind': kind}
        if text:
            e['text'] = text
        self.events.append(e)

    def _finish(self):
        """The finished flight's log (saved), or None if it never left the floor."""
        pose = [p for p in self.pose if p[0] >= self.start]
        log = None
        if self.airborne and len(pose) >= 2:
            T = lambda t: round(t - self.start, 3)  # noqa: E731
            stamp = time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(self.start))
            log = {
                'format': 'flightdeck-log', 'version': 1, 'id': f'{stamp}_{self.ns}', 'drone': self.ns,
                'setup': self.setup, 'source': 'aerostack2',
                'started': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(self.start)),
                'how': self.how,
                'path': {'optitrack': 'OptiTrack, through Aerostack2', 'flow': "Aerostack2's pose (the Flow-deck estimate)",
                         'sim': "the simulator's true pose, through Aerostack2"}.get(self.setup, "Aerostack2's pose"),
                'pose': {'t': [T(p[0]) for p in pose], 'x': [round(p[1], 3) for p in pose], 'y': [round(p[2], 3) for p in pose],
                         'z': [round(p[3], 3) for p in pose], 'yaw': [round(p[4], 3) for p in pose]},
                'events': self.events,
            }
            if self.ref:
                log['ref'] = {'t': [T(r[0]) for r in self.ref], 'x': [round(r[1], 3) for r in self.ref],
                              'y': [round(r[2], 3) for r in self.ref], 'z': [round(r[3], 3) for r in self.ref]}
            if self.battery:
                log['battery'] = {'t': [T(b[0]) for b in self.battery], 'v': [round(b[1], 3) for b in self.battery]}
            if self.target is not None:
                log['target'] = {'z': self.target}
            if self.fence:
                log['fence'] = self.fence
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                (self.folder / f"{log['id']}.json").write_text(json.dumps(log, separators=(',', ':')))
            except OSError as e:
                log['saveError'] = str(e)
        tail = list(self.pose)[-1:]
        self._reset()
        self.pose.extend(tail)
        return log


def list_flights(folder=FLIGHTS_DIR):
    """The saved flights, newest first: [{id, drone, setup, started, how, seconds}]."""
    out = []
    for f in sorted(folder.glob('*.json'), reverse=True) if folder.is_dir() else []:
        try:
            log = json.loads(f.read_text())
            t = log['pose']['t']
            out.append({'id': log['id'], 'drone': log.get('drone'), 'setup': log.get('setup'), 'started': log.get('started'),
                        'how': log.get('how'), 'seconds': t[-1] - t[0] if t else 0})
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return out


def read_flight(flight_id, folder=FLIGHTS_DIR):
    """One saved flight's log, or None. Only plain ids from list_flights(): no paths."""
    if not re.fullmatch(r'[\w.-]+', flight_id or ''):
        return None
    f = folder / f'{flight_id}.json'
    try:
        return json.loads(f.read_text()) if f.is_file() else None
    except (OSError, ValueError):
        return None


# The swarm monitor: every Aerostack2 drone on the network, found by its platform/info topic.
SWARM_DISCOVER_S = 2.0  # how often to look for new drones
SWARM_ACTIVE_S = 3.0  # platform/info this recent: that drone's Aerostack2 is running
SWARM_FORGET_S = 60.0  # silent this long: no longer listed
MOVE_BEHAVIORS = ('GoToBehavior', 'FollowPathBehavior', 'FollowReferenceBehavior', 'TrajectoryGeneratorBehavior')
LAND_SPEED = 0.2
LAND_WAIT_S = 40.0  # Land all: how long a drone may take to reach the floor before it is left armed
AS2_DISARM_WAIT_S = 4.0  # Aerostack2's land behaviour disarms on touchdown, giving up after 3 s
FLOOR_TOLERANCE_M = 0.15  # 'LANDED' further than this above where it took off: not believed
POSE_FRESH_S = 1.0  # a pose older than this says nothing about where the drone is now  # m/s, as mission_autofly.py SPEED
ESTIMATOR_SETUP = {'mocap_pose': 'optitrack', 'raw_odometry': 'flow', 'ground_truth': 'sim'}


class DroneLink:
    """One Aerostack2 drone, whoever flies it: its platform state, pose and battery (for the
    page), its flight recorder, its kill switch, and its land action with the stop services
    of its moving behaviours (Land all). Built in the ROS thread."""

    def __init__(self, node, name, setup, on_flight, flown_by, flights_dir):
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
        from as2_msgs.action import Land
        from as2_msgs.msg import AlertEvent, PlatformInfo
        from geometry_msgs.msg import PoseStamped
        from rcl_interfaces.srv import GetParameters
        from sensor_msgs.msg import BatteryState
        from std_srvs.srv import SetBool, Trigger
        self.node, self.name = node, name
        self.Land, self.AlertEvent, self.Trigger, self.GetParameters = Land, AlertEvent, Trigger, GetParameters
        self.SetBool = SetBool
        self.setup = setup  # 'optitrack' | 'flow' | 'sim', or None until its state estimator answers
        self.info = None
        self.info_at = 0.0
        self.pose = None
        self.floor_z = None  # its height on the floor before this flight (None: never seen down)
        self._flown = False  # left the floor since it was last disarmed: floor_z is frozen
        self.battery = None
        self.recorder = FlightRecorder(name, setup or 'unknown', on_flight, folder=flights_dir, flown_by=flown_by)
        rec = self.recorder
        node.create_subscription(PlatformInfo, f'/{name}/platform/info', self._on_info, qos_profile_system_default)
        node.create_subscription(PoseStamped, f'/{name}/self_localization/pose', self._on_pose, qos_profile_sensor_data)
        node.create_subscription(
            PoseStamped, f'/{name}/motion_reference/pose',
            lambda m: rec.on_ref(time.time(), m.pose.position.x, m.pose.position.y, m.pose.position.z), qos_profile_sensor_data)
        node.create_subscription(BatteryState, f'/{name}/sensor_measurements/battery', self._on_battery, qos_profile_sensor_data)
        node.create_subscription(
            AlertEvent, f'/{name}/alert_event',
            lambda m: rec.on_alert(time.time(), m.alert == AlertEvent.KILL_SWITCH), qos_profile_system_default)
        self.alert_pub = node.create_publisher(AlertEvent, f'/{name}/alert_event', qos_profile_system_default)
        self.land_client = ActionClient(node, Land, f'/{name}/LandBehavior')
        self.stop_clients = [node.create_client(Trigger, f'/{name}/{b}/_behavior/stop') for b in MOVE_BEHAVIORS]
        self.param_client = node.create_client(GetParameters, f'/{name}/state_estimator/get_parameters')
        self.offboard_client = node.create_client(SetBool, f'/{name}/set_offboard_mode')
        self.arming_client = node.create_client(SetBool, f'/{name}/set_arming_state')
        self._asking = False

    def _on_info(self, m):
        state = STATE_NAMES.get(m.status.state, str(m.status.state))
        now = time.time()
        self.info = {'connected': m.connected, 'armed': m.armed, 'state': state}
        self.info_at = now
        if state in ('TAKING_OFF', 'FLYING', 'LANDING'):
            self._flown = True
        elif state == 'DISARMED':
            self._flown = False
        self.recorder.on_info(now, m.armed, state)

    def _on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        now = time.time()
        self.pose = {'x': p.x, 'y': p.y, 'z': p.z, 'qx': q.x, 'qy': q.y, 'qz': q.z, 'qw': q.w, 'at': now}
        if not self._flown and self.info and self.info['state'] in ('DISARMED', 'LANDED'):
            self.floor_z = p.z
        self.recorder.on_pose(now, p.x, p.y, p.z, yaw_of(q))

    def _on_battery(self, m):
        self.battery = m.voltage
        self.recorder.on_battery(time.time(), m.voltage)

    def ask_estimator(self):
        """Which pose this drone flies on (OptiTrack, Flow deck, simulator): once, when it answers."""
        if self.setup or self._asking or not self.param_client.service_is_ready():
            return
        self._asking = True
        future = self.param_client.call_async(self.GetParameters.Request(names=['plugin_name']))

        def done(f):
            self._asking = False
            try:
                plugin = f.result().values[0].string_value
            except Exception:
                return
            self.setup = ESTIMATOR_SETUP.get(plugin, plugin or None)
            if self.setup:
                self.recorder.setup = self.setup
        future.add_done_callback(done)

    def state(self):
        return self.info['state'] if self.info and time.time() - self.info_at < SWARM_ACTIVE_S else None

    def height_above_floor(self):
        """How far above where it sat before this flight, by a fresh pose; None if unknown."""
        p = self.pose
        if self.floor_z is None or not p or time.time() - p['at'] > POSE_FRESH_S:
            return None
        return p['z'] - self.floor_z

    def status(self, now):
        info = self.info or {}
        p = self.pose
        return {
            'name': self.name, 'setup': self.setup, 'active': now - self.info_at < SWARM_ACTIVE_S,
            'connected': info.get('connected'), 'armed': info.get('armed'), 'state': info.get('state'),
            'infoAge': round(now - self.info_at, 2), 'battery': self.battery,
            'pose': {k: round(p[k], 4) for k in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')} if p else None,
            'poseAge': round(now - p['at'], 2) if p else None,
        }

    def kill_switch(self, repeats=50):
        """Aerostack2's kill switch for this drone, as mission_autofly.py sends it (0.5 s)."""
        msg = self.AlertEvent()
        msg.alert = self.AlertEvent.KILL_SWITCH
        msg.description = 'Flight Deck STOP'
        for i in range(repeats):
            self.alert_pub.publish(msg)
            if i + 1 < repeats:
                time.sleep(0.01)

    def stop_moves(self):
        """Stop whatever moving behaviour runs (go-to, path, trajectory): it then hovers."""
        for c in self.stop_clients:
            if c.service_is_ready():
                c.call_async(self.Trigger.Request())

    def land(self):
        """Aerostack2's own landing (its land behaviour, LAND_SPEED). False if it is not reachable."""
        if not self.land_client.server_is_ready():
            return False
        self.land_client.send_goal_async(self.Land.Goal(land_speed=LAND_SPEED))
        return True

    def disarm(self):
        """Out of offboard, then disarmed, as mission_autofly.py ends (uav.manual(), uav.disarm()):
        an armed Brushless idles its props on the floor. False if the platform does not answer.
        Aerostack2's land behaviour does this itself on touchdown (land_behavior.cpp
        on_execution_end); this is for when its disarm failed. ON THE FLOOR ONLY: Aerostack2 passes a disarm on in any state (as2_core aerial_platform.cpp
        setArmingState), and the Crazyflie platform's is a stop setpoint (crazyflie_platform.cpp
        ownSetArmingState: sendStop): motors off wherever the drone is."""
        if not (self.offboard_client.service_is_ready() and self.arming_client.service_is_ready()):
            return False
        self.offboard_client.call_async(self.SetBool.Request(data=False))
        self.arming_client.call_async(self.SetBool.Request(data=False))
        return True


class Ros:
    """Aerostack2's view of the drones, from a ROS node spun in a thread: crazy01 for Flight
    Deck's own take-off, and every other Aerostack2 drone on the network for the swarm monitor."""

    def __init__(self, on_flight=lambda log: None, flown_by=lambda ns: None, flights_dir=FLIGHTS_DIR):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        # No rclpy Ctrl+C handler (as in mission_autofly.py): it would shut ROS down
        # here first, and then the kill switch could no longer be published.
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        self.rclpy = rclpy
        self.node = rclpy.create_node('flight_deck_as2_helper')
        self._on_flight, self._flown_by, self._flights_dir = on_flight, flown_by, flights_dir
        self.drones = {}  # name -> DroneLink
        for name, setup in WATCH.items():  # known before they appear: their first flight is recorded too
            self._add(name, setup)
        self.node.create_timer(SWARM_DISCOVER_S, self._discover)
        # The arena's OptiTrack stream, so that Take off can say at once when it is missing
        # instead of starting Aerostack2 for nothing (mission_autofly.py still checks it).
        self.mocap_at = 0.0  # arrival of the stream's last frame (any rigid bodies)
        self.mocap_bodies = []
        self.body_times = deque(maxlen=400)  # arrivals of frames with crazy01 in them
        self.all_body_times = {}  # every rigid body's frame arrivals: a swarm take-off checks each drone's
        self.mocap_error = None
        try:
            from mocap4r2_msgs.msg import RigidBodies
            # As mission_autofly.py check_optitrack() subscribes: reliable, depth 100.
            self.node.create_subscription(RigidBodies, MOCAP_TOPIC, self._on_mocap, 100)
        except ImportError as e:
            self.mocap_error = str(e)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _add(self, name, setup=None):
        self.drones[name] = DroneLink(self.node, name, setup, self._on_flight,
                                      lambda n=name: self._flown_by(n), self._flights_dir)

    def _discover(self):
        """New drones: any /<name>/platform/info on the network (ROS thread, every SWARM_DISCOVER_S)."""
        for topic, types in self.node.get_topic_names_and_types():
            m = re.fullmatch(r'/([A-Za-z_][A-Za-z0-9_]*)/platform/info', topic)
            if m and 'as2_msgs/msg/PlatformInfo' in types and m[1] not in self.drones:
                log(f'[as2_helper] Aerostack2 drone found: {m[1]}')
                self._add(m[1])
        for link in self.drones.values():
            link.ask_estimator()

    @property
    def recorders(self):
        return {name: link.recorder for name, link in self.drones.items()}

    def swarm(self):
        """Every drone heard from in the last SWARM_FORGET_S, for the page."""
        now = time.time()
        return [link.status(now) for name, link in sorted(self.drones.items())
                if link.info_at and now - link.info_at < SWARM_FORGET_S]

    # crazy01, for Flight Deck's own take-off (as before the swarm monitor)
    @property
    def info(self):
        return self.drones[NAMESPACE].info

    @property
    def info_at(self):
        return self.drones[NAMESPACE].info_at

    @property
    def pose(self):
        return self.drones[NAMESPACE].pose

    @property
    def battery(self):
        return self.drones[NAMESPACE].battery

    def _spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:  # shut down (close): spin ends with an exception
            pass

    def close(self):
        """Stop ROS before the process ends: a spin thread still in ROS at exit aborts the
        process ("terminate called without an active exception", core dump)."""
        try:
            self.rclpy.shutdown()
        except Exception:
            pass
        self.thread.join(timeout=2)

    def _on_mocap(self, msg):
        now = time.time()
        names = [rb.rigid_body_name for rb in msg.rigidbodies]
        if NAMESPACE in names:
            self.body_times.append(now)
        for name in names:
            times = self.all_body_times.get(name)
            if times is None:
                times = self.all_body_times[name] = deque(maxlen=400)
            times.append(now)
        self.mocap_bodies = names
        self.mocap_at = now

    def optitrack(self):
        """The OptiTrack stream as it reaches this laptop (None: cannot tell, no mocap4r2_msgs)."""
        if self.mocap_error:
            return None
        now = time.time()
        return mocap_summary(now, self.mocap_at, self.mocap_bodies, list(self.body_times),
                             body_rates(now, {n: list(t) for n, t in list(self.all_body_times.items())}))

    def as2(self):
        """crazy01's Aerostack2 platform info, or None when it has gone quiet (not running)."""
        return self.info if self.info and time.time() - self.info_at < 3 else None

    def kill_switch(self, repeats=50):
        """crazy01's kill switch (Flight Deck's own flight)."""
        self.drones[NAMESPACE].kill_switch(repeats)


class Helper:
    def __init__(self, project, simulate, flights_dir=None, swarm_sim=False):
        self.project = Path(project)
        self.simulate = simulate
        # Tests (ROS domain 42 only): a swarm take-off launches Aerostack2's multirotor simulator
        # instead of the Crazyflie platform; everything else is the real flight.
        self.swarm_sim = swarm_sim
        self.swarm_flight = None  # Flight Deck's own swarm flight: {names, height, setup}
        self.swarm_procs = []  # its Aerostack2 processes, each in its own process group
        self.swarm_dir = None  # its config and Aerostack2's output
        self.sim_swarm_recorders = {}  # simulate mode: the swarm flight's recorders
        self.loop = asyncio.get_running_loop()
        self.ros = None
        self.ros_error = None
        # Flight review: recorded flights go to the page; simulated ones never to FLIGHTS_DIR
        self.flights_dir = (Path(flights_dir) if flights_dir
                            else Path(tempfile.mkdtemp(prefix='flightdeck_sim_flights_')) if simulate else FLIGHTS_DIR)
        self.sim_recorder = None
        if simulate:
            self.sim_recorder = FlightRecorder(NAMESPACE, 'optitrack', self._flight_from_ros, folder=self.flights_dir,
                                               flown_by=lambda: 'Flight Deck take-off (simulated helper)')
        else:
            try:
                self.ros = Ros(self._flight_from_ros, self._flown_by, self.flights_dir)
            except Exception as e:  # no ROS environment: report it to the page
                self.ros_error = f'{type(e).__name__}: {e}'
        self.page = None
        self.phase = 'idle'
        self.message = ''
        self.lines = []
        self.flight = None  # the running flight task
        self.proc = None  # the mission script
        self.cancelled = False  # Land, Cancel or STOP was asked for this flight
        self.sigint_sent = False  # the script's one Ctrl+C has gone out (a second one is its kill switch)
        self.radio_free = True
        self.sim = None  # simulated drone (simulate mode)
        self.sim_fleet = None  # simulate mode: --sim-swarm N drones (the swarm monitor's tests)
        self.interrupted = set()  # scripts already sent a Ctrl+C by Land all
        self.sim_mocap = 'ok'  # simulate mode: the OptiTrack stream to pretend (ok, none, nobody, slow)
        self.sim_refuse = None  # simulate mode: make the mission refuse with this reason
        self.result = None  # how the last flight ended: {flew, text}, for the page
        self.refusal = None  # mission_autofly.py's "NOT FLYING: ..." reason
        self.took_off = False  # mission_autofly.py said "Taking off to ..."
        self.drive_on = False  # mission_autofly.py said DRIVE_READY: the page's keys count
        self.last_keys = [0, 0, 0, 0]
        self.mission_log = None  # MISSION_LOG, open during a flight

    # ------------------------------------------------------------- reporting

    def _flown_by(self, ns):
        """Who flies `ns` now, if it is Flight Deck's own take-off (else the recorder looks for a script)."""
        if self.swarm_flight and ns in self.swarm_flight['names'] and self._own_flight():
            return 'Flight Deck swarm take-off (swarm_hold.py)'
        if ns == NAMESPACE and self.flight and not self.flight.done():
            return 'Flight Deck take-off (mission_autofly.py --hold --drive)'
        return None

    def _flight_from_ros(self, flight):
        """A recorder finished a flight (any thread): tell the page."""
        self.loop.call_soon_threadsafe(self._flight_saved, flight)

    def _flight_saved(self, flight):
        secs = flight['pose']['t'][-1] - flight['pose']['t'][0]
        where = (f"saved to {self.flights_dir / (flight['id'] + '.json')}" if 'saveError' not in flight
                 else f"NOT saved: {flight['saveError']}")
        log(f"[as2_helper] flight recorded ({flight['drone']}, {secs:.0f} s, {flight['how']}): {where}")
        asyncio.ensure_future(self.send({'ev': 'flight', 'log': flight}))

    def recorders(self):
        if self.simulate:
            return [self.sim_recorder, *self.sim_swarm_recorders.values()]
        return list(self.ros.recorders.values()) if self.ros else []

    def status(self):
        if self.simulate:
            as2, pose, battery = self.sim and self.sim.as2(), self.sim and self.sim.pose(), 3.95
            if as2 and pose:
                now = time.time()
                q = pose
                self.sim_recorder.on_pose(now, q['x'], q['y'], q['z'], math.atan2(2 * q['qw'] * q['qz'], 1 - 2 * q['qz'] * q['qz']))
                self.sim_recorder.on_battery(now, battery)
                self.sim_recorder.on_info(now, as2['armed'], as2['state'])
            if self.sim_swarm_recorders and isinstance(self.sim_fleet, SimSwarmFlight):
                now = time.time()
                for d in self.sim_fleet.status():
                    rec = self.sim_swarm_recorders.get(d['name'])
                    if rec:
                        q = d['pose']
                        rec.on_pose(now, q['x'], q['y'], q['z'], math.atan2(2 * q['qw'] * q['qz'], 1 - 2 * q['qz'] * q['qz']))
                        rec.on_battery(now, d['battery'])
                        rec.on_info(now, d['armed'], d['state'])
        else:
            as2 = self.ros.as2() if self.ros else None
            pose = self.ros.pose if self.ros and self.ros.pose and time.time() - self.ros.pose['at'] < 1 else None
            battery = self.ros.battery if self.ros else None
        return {
            'ev': 'status', 'phase': self.phase, 'message': self.message, 'as2': as2, 'pose': pose,
            'battery': battery, 'ros': bool(self.ros) or self.simulate, 'rosError': self.ros_error,
            'simulated': self.simulate, 'radioFree': self.radio_free, 'tmux': self._tmux_running(),
            'optitrack': self._optitrack(), 'result': self.result, 'drive': self.driving(),
            'swarm': self.swarm_status(), 'swarmFlight': self.swarm_flight,
        }

    def _optitrack(self):
        if not self.simulate:
            return self.ros.optitrack() if self.ros else None
        t = time.time()
        if self.sim_mocap == 'none':
            return mocap_summary(t, 0.0, [], [])
        swarm = [f'drone{i}' for i in range(10)]  # the demo's swarm drones, named in Motive as their namespaces
        bodies = ['orkar_agv101'] + ([] if self.sim_mocap == 'nobody' else [NAMESPACE, *swarm])
        hz = 12 if self.sim_mocap == 'slow' else 75
        times = [] if self.sim_mocap == 'nobody' else [t - i / hz for i in range(2 * hz)][::-1]
        return mocap_summary(t, t, bodies, times, {} if self.sim_mocap == 'nobody' else {b: hz for b in [NAMESPACE, *swarm]})

    def set_phase(self, phase, message=''):
        self.phase = phase
        self.message = message
        log(f'[as2_helper] {phase}: {message}')
        self._to_mission_log(f'[Flight Deck] {message}')

    async def send(self, obj):
        if self.page:
            try:
                await self.page.send(json.dumps(obj))
            except websockets.ConnectionClosed:
                pass

    async def line(self, text):
        self.lines = (self.lines + [text])[-200:]
        log(f'[mission] {text}')
        self._to_mission_log(text)
        rec = self._my_recorder()
        if text.startswith(DRIVE_READY):
            self.drive_on = True
            if rec:
                rec.note('drive', text)
        m = re.match(r'Taking off to ([\d.]+) m', text)
        if m and rec:
            rec.note('target', m[1])
        if m and self.swarm_flight:
            for rec in self._swarm_recorders():
                rec.note('target', m[1])
        if text.startswith('NOT FLYING:'):
            self.refusal = text[len('NOT FLYING:'):].strip()
        elif text.startswith('Taking off to'):
            self.took_off = True
        await self.send({'ev': 'line', 'text': text})

    def _to_mission_log(self, text):
        if self.mission_log:
            try:
                self.mission_log.write(text + '\n')
                self.mission_log.flush()
            except OSError:
                pass

    def _open_mission_log(self, height):
        try:
            self.mission_log = open(MISSION_LOG, 'w')
        except OSError as e:
            log(f'[as2_helper] cannot write {MISSION_LOG}: {e}')
            return
        self._to_mission_log(
            f'Flight Deck runs: python3 mission_autofly.py -n {NAMESPACE} --hold --height {height:.2f}\n'
            'once Aerostack2 is up. Nothing to type here: Land and STOP are in Flight Deck (Space = STOP).\n')

    def _close_mission_log(self):
        r = self.result or {}
        self._to_mission_log(f'{FLIGHT_OVER}: {"flew" if r.get("flew") else "did not take off"}. {r.get("text", "")} ===')
        if self.mission_log:
            self.mission_log.close()
            self.mission_log = None

    def _tmux_running(self, max_age=1.0):
        """Is a tmux server (Aerostack2's sessions) running? Cached: the status goes out 10 times a second."""
        if self.simulate:
            return bool(self.sim and self.sim.running)
        now = time.time()
        if now - getattr(self, '_tmux_at', 0) > max_age:
            self._tmux = shutil.which('tmux') is not None and subprocess.run(['tmux', 'ls'], capture_output=True).returncode == 0
            self._tmux_at = now
        return self._tmux

    # ------------------------------------------------------------- the flight

    async def takeoff(self, height):
        if self.flight and not self.flight.done():
            return 'A flight is already in progress.'
        if height not in HEIGHTS:
            return f'Height must be one of {HEIGHTS} m.'
        if not self.simulate and not self.ros:
            return f'No ROS in this helper ({self.ros_error}): start Flight Deck with ./start.sh.'
        if self._tmux_running(max_age=0):
            return 'Aerostack2 (tmux) is already running: stop it first (./stop_tmuxinator.bash in the brushless folder).'
        self.cancelled = False
        self.sigint_sent = False
        self.lines = []
        self.result = self.refusal = None
        self.drive_on = False
        self.took_off = False
        self.flight = asyncio.create_task(self._fly(height))
        return None

    async def _fly(self, height):
        try:
            self.radio_free = False
            self._open_mission_log(height)
            if self.simulate:
                self.sim = SimDrone()
            self.set_phase('starting', 'Starting Aerostack2: ./start_terminals.bash --optitrack')
            if self.simulate:
                await asyncio.sleep(1.5)
                self.sim.start()
            else:
                # Its third window shows this flight's mission output (MISSION_LOG), not a prompt.
                out = await asyncio.to_thread(subprocess.run, ['./start_terminals.bash', '--optitrack', f'--watch={MISSION_LOG}'],
                                              cwd=self.project, capture_output=True, text=True)
                for t in (out.stdout + out.stderr).splitlines():
                    await self.line(t)
                if out.returncode != 0:
                    raise FlightAbort('start_terminals.bash failed (its output is above)')
            self.set_phase('connecting', f'Waiting for Aerostack2 to connect to {NAMESPACE}')
            deadline = time.time() + CONNECT_TIMEOUT_S
            while not self._as2_connected():
                if self.cancelled:
                    raise FlightAbort('Cancelled before take-off')
                if time.time() > deadline:
                    raise FlightAbort(f'Aerostack2 did not connect to {NAMESPACE} within {CONNECT_TIMEOUT_S} s (drone on? radio free?)')
                await asyncio.sleep(0.25)
            if self.cancelled:
                raise FlightAbort('Cancelled before take-off')
            self.set_phase('preflight', 'mission_autofly.py: preflight checks')
            code = await (self._sim_mission(height) if self.simulate else self._mission(height))
            if self.took_off:
                self.result = {'flew': True, 'text': f'mission_autofly.py ended (exit code {code}): {self._last_line()}'}
                self.set_phase('landed', f'mission_autofly.py ended (exit code {code})')
            else:
                # mission_autofly.py exits 0 after its "NOT FLYING: ..." too: that is not a landing.
                why = self.refusal or ('cancelled before take-off' if self.cancelled
                                       else f'mission_autofly.py ended before taking off (exit code {code}): {self._last_line()}')
                self.result = {'flew': False, 'text': why}
                self.set_phase('aborted', f'Did not take off: {why}')
        except FlightAbort as e:
            self.result = {'flew': self.took_off, 'text': str(e)}
            self.set_phase('aborted', str(e))
            await self.line(f'NOT FLYING: {e}')
        except Exception as e:  # never leave Aerostack2 running because of a bug here
            self.result = {'flew': self.took_off, 'text': f'Helper error: {type(e).__name__}: {e}'}
            self.set_phase('aborted', self.result['text'])
        finally:
            await self._stop_as2()
            self._close_mission_log()

    def _last_line(self):
        return next((t for t in reversed(self.lines) if t.strip()), '')

    def _as2_connected(self):
        info = self.sim.as2() if self.simulate else (self.ros.as2() if self.ros else None)
        return bool(info and info['connected'])

    async def _mission(self, height):
        env_file = self.project / 'brushless_env.bash'
        cmd = f'exec python3 -u mission_autofly.py -n {NAMESPACE} --hold --drive --height {height:.2f}'
        # An interactive shell, as start_terminals.bash opens: ~/.bashrc only sets up ROS when interactive.
        # In its own session, so a Ctrl+C typed in the helper's terminal reaches only the
        # helper, which passes on one; the script would take a second as its kill switch.
        proc = self.proc = await asyncio.create_subprocess_exec(
            'bash', '--rcfile', str(env_file), '-i', '-c', cmd, cwd=self.project, start_new_session=True,
            # stdin: the page's keys (--drive). If this helper dies, it closes and the script lands.
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        courier = asyncio.create_task(self._pass_on_ctrl_c(proc))
        try:
            async for raw in proc.stdout:
                text = raw.decode(errors='replace').rstrip()
                if not text or text.startswith(BASH_NOISE):
                    continue
                await self.line(text)
                if 'NOT CW2' in text:  # brushless_env.bash: "... NOT CW2's patched one: do not fly"
                    # SIGKILL: bash is still reading brushless_env.bash, and an interactive
                    # bash ignores SIGTERM, so it would go on to start the script.
                    proc.kill()
                    raise FlightAbort("brushless_env.bash: the Crazyflie platform is not CW2's patched one. Not flying.")
            return await proc.wait()
        finally:
            if proc.returncode is None:
                self.cancelled = True  # the courier's one Ctrl+C: the script lands and ends
                await proc.wait()
            courier.cancel()
            self.proc = None

    def mission_running(self):
        """Is mission_autofly.py (or the simulated mission) still running?"""
        if self.simulate:
            return bool(self.sim and self.sim.mission)
        return bool(self.proc and self.proc.returncode is None)

    async def _pass_on_ctrl_c(self, proc):
        """Land, Cancel and STOP become exactly one Ctrl+C for the mission script.

        A second one is its kill switch, so Land pressed twice, or Land and then the tab
        closed, must not send another. It waits until bash has exec'd Python: a Ctrl+C
        that reached bash while it was still reading brushless_env.bash could be lost,
        and the script would then fly.
        """
        while proc.returncode is None and not self.sigint_sent:
            if self.cancelled and runs_python(proc.pid):
                proc.send_signal(signal.SIGINT)
                self.sigint_sent = True
                log(f'[as2_helper] Ctrl+C sent to {"swarm_hold.py" if self.swarm_flight else "mission_autofly.py"}')
                return
            await asyncio.sleep(0.05)

    async def _stop_as2(self):
        self.set_phase('stopping', 'Stopping Aerostack2 so Flight Deck can have the Crazyradio back')
        if self.simulate:
            await asyncio.sleep(1.5)
            self.sim.running = False
        else:
            await asyncio.to_thread(subprocess.run, ['./stop_tmuxinator.bash', NAMESPACE], cwd=self.project, capture_output=True)
            deadline = time.time() + STOP_TIMEOUT_S
            while time.time() < deadline:
                platform_up = subprocess.run(['pgrep', '-f', PLATFORM_PROCESS], capture_output=True).returncode == 0
                if not platform_up and not self._tmux_running(max_age=0):
                    break
                await asyncio.sleep(0.5)
            else:
                self.set_phase('idle', 'Aerostack2 did not stop: run ./stop_tmuxinator.bash, then press Connect')
                return
        self.radio_free = True
        last = next((t for t in reversed(self.lines) if t.strip()), '')
        self.set_phase('idle', last)

    # ------------------------------------------------------------- the swarm flight (Multi mode)

    async def swarm_takeoff(self, drones, height, setup):
        """Multi mode's Take off: start Aerostack2 for exactly these drones ([{name, uri}]) and
        let swarm_hold.py take them off, hold and land them. Returns why not, or None."""
        why = swarm_request_problem(drones, height, setup)
        if why:
            return why
        if self.flight and not self.flight.done():
            return 'A flight is already in progress.'
        if not self.simulate and not self.ros:
            return f'No ROS in this helper ({self.ros_error}): start Flight Deck with ./start.sh.'
        if self.swarm_sim and os.environ.get('ROS_DOMAIN_ID') != '42':
            return '--swarm-sim runs on ROS domain 42 only.'
        if not self.simulate and not self.swarm_sim and await asyncio.to_thread(
                lambda: subprocess.run(['pgrep', '-f', PLATFORM_PROCESS], capture_output=True).returncode == 0):
            return "Aerostack2's Crazyflie platform is already running (it holds the Crazyradio): stop it first."
        self.cancelled = False
        self.sigint_sent = False
        self.lines = []
        self.result = self.refusal = None
        self.drive_on = False
        self.took_off = False
        self.swarm_flight = {'names': [d['name'] for d in drones], 'height': height, 'setup': setup}
        self.flight = asyncio.create_task(self._fly_swarm(drones, height, setup))
        return None

    def _swarm_recorders(self):
        names = self.swarm_flight['names'] if self.swarm_flight else []
        if self.simulate:
            return [self.sim_swarm_recorders[n] for n in names if n in self.sim_swarm_recorders]
        return [self.ros.drones[n].recorder for n in names if self.ros and n in self.ros.drones]

    def _swarm_connected(self, name):
        if self.simulate:
            return bool(self.sim_fleet and name in self.sim_fleet.drones)
        link = self.ros.drones.get(name) if self.ros else None
        return bool(link and link.info and link.info.get('connected') and time.time() - link.info_at < SWARM_ACTIVE_S)

    async def _fly_swarm(self, drones, height, setup):
        names = [d['name'] for d in drones]
        listed = ', '.join(names)
        try:
            self.radio_free = False
            if self.simulate:
                self.set_phase('starting', f'Starting Aerostack2 for {listed} (simulated)')
                await asyncio.sleep(1.5)
                self.sim_fleet = SimSwarmFlight(names, height)
                self.sim_swarm_recorders = {n: FlightRecorder(
                    n, 'sim', self._flight_from_ros, folder=self.flights_dir,
                    flown_by=lambda: 'Flight Deck swarm take-off (simulated helper)') for n in names}
            else:
                self.set_phase('starting', f'Starting Aerostack2 for {listed}')
                await self._launch_swarm(drones, setup)
            self.set_phase('connecting', f'Waiting for Aerostack2 to connect to {listed}')
            deadline = time.time() + CONNECT_TIMEOUT_S
            while True:
                missing = [n for n in names if not self._swarm_connected(n)]
                if not missing:
                    break
                if self.cancelled:
                    raise FlightAbort('Cancelled before take-off')
                if time.time() > deadline:
                    raise FlightAbort(f'Aerostack2 did not connect to {", ".join(missing)} within {CONNECT_TIMEOUT_S} s '
                                      '(switched on? its URI right? the Crazyradio free?)')
                await asyncio.sleep(0.25)
            if setup == 'optitrack' and not self.simulate and not self.swarm_sim and self.ros:
                ot = self.ros.optitrack()
                if ot:  # without mocap4r2_msgs it cannot tell: swarm_hold.py still checks the positions
                    slow = [(n, ot['rates'].get(n, 0)) for n in names if ot['rates'].get(n, 0) < MIN_MOCAP_HZ]
                    if slow:
                        raise FlightAbort('OptiTrack: ' + '; '.join(
                            f'{n} {"is not in the stream" if not hz else f"at {hz} frames/s"}' for n, hz in slow)
                            + f'. Each drone needs a rigid body named like it in Motive, at {MIN_MOCAP_HZ} frames/s or more.')
            if self.cancelled:
                raise FlightAbort('Cancelled before take-off')
            self.set_phase('preflight', 'swarm_hold.py: preflight checks')
            shared = setup == 'optitrack' or self.swarm_sim or self.simulate
            code = await (self._sim_swarm_mission(names, height) if self.simulate else self._swarm_mission(names, height, shared))
            if self.took_off:
                self.result = {'flew': True, 'text': f'swarm_hold.py ended (exit code {code}): {self._last_line()}'}
                self.set_phase('landed', f'swarm_hold.py ended (exit code {code})')
            else:
                why = self.refusal or ('cancelled before take-off' if self.cancelled
                                       else f'swarm_hold.py ended before taking off (exit code {code}): {self._last_line()}')
                self.result = {'flew': False, 'text': why}
                self.set_phase('aborted', f'Did not take off: {why}')
        except FlightAbort as e:
            self.result = {'flew': self.took_off, 'text': str(e)}
            self.set_phase('aborted', str(e))
            await self.line(f'NOT FLYING: {e}')
        except Exception as e:  # never leave Aerostack2 running because of a bug here
            self.result = {'flew': self.took_off, 'text': f'Helper error: {type(e).__name__}: {e}'}
            self.set_phase('aborted', self.result['text'])
        finally:
            await self._stop_swarm_as2()

    async def _launch_swarm(self, drones, setup):
        """Aerostack2 for exactly these drones, each process in its own process group (stopped
        by _stop_swarm_as2): the Crazyflie platform (one process, every drone in the config), and
        per drone the state estimator, the speed controller and the motion behaviours, as the
        brushless project's tmuxinator template starts them, without its behaviour tree (it would
        fly trees/square.xml on a "start" event). The environment is this helper's own (./start.sh:
        ROS and CW2's install), whose ROS_DOMAIN_ID it keeps."""
        names = [d['name'] for d in drones]
        self.swarm_dir = Path(tempfile.mkdtemp(prefix='flightdeck_swarm_'))
        if self.swarm_sim:
            cfg = SWARM_SIM_CONFIG / 'config.yaml'
            pid = SWARM_SIM_CONFIG / 'pid_speed_controller.yaml'
            platform = [['ros2', 'launch', 'as2_platform_multirotor_simulator', 'as2_platform_multirotor_simulator.launch.py',
                         f'namespace:={n}', f'config_file:={cfg}', f'uav_config:={SWARM_SIM_CONFIG / "uav_config.yaml"}',
                         f'world_config:={SWARM_SIM_CONFIG / "world_swarm.yaml"}',
                         f'control_modes_file:={CW2_WS / "src/as2_platform_crazyflie/config/control_modes.yaml"}'] for n in names]
        else:
            prefix = await asyncio.to_thread(lambda: subprocess.run(
                ['ros2', 'pkg', 'prefix', 'as2_platform_crazyflie'], capture_output=True, text=True).stdout.strip())
            if not prefix.startswith(str(CW2_WS)):
                raise FlightAbort(f"The Crazyflie platform here is {prefix or 'not found'}, not CW2's patched one "
                                  f'({CW2_WS}): start Flight Deck with ./start.sh. Not flying.')
            base = self.project / 'config' / ('config_optitrack.yaml' if setup == 'optitrack' else 'config.yaml')
            cfg = self.swarm_dir / 'config.yaml'
            cfg.write_text(swarm_config(base.read_text(), drones, setup))
            pid = self.project / 'config' / 'pid_speed_controller.yaml'
            platform = [['ros2', 'launch', 'as2_platform_crazyflie', 'crazyflie_swarm_launch.py', f'swarm_config_file:={cfg}']]
        cmds = list(platform)
        for n in names:
            cmds += [
                ['ros2', 'launch', 'as2_state_estimator', 'state_estimator_launch.py', f'namespace:={n}', f'config_file:={cfg}'],
                ['ros2', 'launch', 'as2_motion_controller', 'controller_launch.py', f'namespace:={n}', f'config_file:={cfg}',
                 'plugin_name:=pid_speed_controller', f'plugin_config_file:={pid}'],
                ['ros2', 'launch', 'as2_behaviors_motion', 'motion_behaviors_launch.py', f'namespace:={n}', f'config_file:={cfg}'],
            ]
        out = open(self.swarm_dir / 'aerostack2.log', 'wb')
        try:
            for cmd in cmds:
                self.swarm_procs.append(await asyncio.create_subprocess_exec(
                    *cmd, stdin=asyncio.subprocess.DEVNULL, stdout=out, stderr=asyncio.subprocess.STDOUT, start_new_session=True))
        finally:
            out.close()  # each process has its own copy
        await self.line(f'Aerostack2 started for {", ".join(names)} ({len(cmds)} processes); config and output: {self.swarm_dir}')

    async def _swarm_mission(self, names, height, shared_frame):
        cmd = [sys.executable, '-u', str(SWARM_HOLD), '-n', *names, '--height', f'{height:.2f}']
        if shared_frame:
            cmd.append('--shared-frame')
        # Its own session, so a Ctrl+C typed in the helper's terminal reaches only the helper,
        # which passes on exactly one (a second is the script's kill switch).
        proc = self.proc = await asyncio.create_subprocess_exec(
            *cmd, cwd=str(SWARM_HOLD.parent), start_new_session=True,
            # stdin: if this helper dies, it closes and the script lands them.
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        courier = asyncio.create_task(self._pass_on_ctrl_c(proc))
        try:
            async for raw in proc.stdout:
                text = raw.decode(errors='replace').rstrip()
                if text and not text.startswith('[INFO]'):
                    await self.line(text)
            return await proc.wait()
        finally:
            if proc.returncode is None:
                self.cancelled = True  # the courier's one Ctrl+C: the script lands them and ends
                await proc.wait()
            courier.cancel()
            self.proc = None

    async def _sim_swarm_mission(self, names, height):
        """simulate mode: swarm_hold.py's flight, faked on SimSwarmFlight (its lines, its numbers)."""
        f = self.sim_fleet
        await self.line('Batteries: ' + ', '.join(f"{n} {f.drones[n]['battery']:.2f} V" for n in names))
        await self.line(f'Taking off to {height:.2f} m: {", ".join(names)}')
        self.took_off = True
        f.takeoff()
        start = time.time()
        hovering = landing = False
        while True:
            await asyncio.sleep(0.1)
            states = [f.state(n) for n in names]
            if not hovering and all(st == 'FLYING' for st in states):
                hovering = True
                await self.line(f'Hovering: {", ".join(names)}. Land all and STOP ALL are in Flight Deck (simulated).')
            if not landing and (self.cancelled or time.time() - start > 120):
                landing = True
                await self.line('Ctrl+C: landing them all.' if self.cancelled else 'Hold limit of 120 s reached: landing')
                f.land(None)
            if all(st in ('DISARMED', 'EMERGENCY') for st in states):
                break
        down = [n for n in names if f.state(n) == 'DISARMED']
        stopped = [n for n in names if f.state(n) == 'EMERGENCY']
        await self.line(f'Disarmed: {", ".join(down)}' if down else 'Every drone was stopped (kill switch): power-cycle them')
        if down and stopped:
            await self.line(f'Stopped (kill switch): {", ".join(stopped)}')
        return 0

    async def _land_before_stop(self, names):
        """Never stop Aerostack2 under a drone still in the air (its script died?): it would lose
        its link, level out and drop at 2 s. Land it with Aerostack2 first."""
        airborne = ('TAKING_OFF', 'FLYING', 'LANDING')
        if self.simulate:
            up = [n for n in names if self.sim_fleet and self.sim_fleet.state(n) in airborne]
        else:
            up = [n for n in names if self.ros and n in self.ros.drones and self.ros.drones[n].state() in airborne]
        if not up:
            return
        await self.line(f'Still in the air: {", ".join(up)}. Landing before stopping Aerostack2.')
        for n in up:
            if self.simulate:
                self.sim_fleet.land(n)
            else:
                asyncio.create_task(self._land_one(self.ros.drones[n]))
        deadline = time.time() + SWARM_LAND_WAIT_S
        while time.time() < deadline:
            if self.simulate:
                still = [n for n in up if self.sim_fleet.state(n) in airborne]
            else:
                still = [n for n in up if self.ros.drones[n].state() in airborne]
            if not still:
                return
            await asyncio.sleep(0.3)
        await self.line(f'NOT LANDED after {SWARM_LAND_WAIT_S} s: {", ".join(still)}. Stopping Aerostack2 anyway.')

    async def _stop_swarm_as2(self):
        self.set_phase('stopping', 'Stopping Aerostack2 so Flight Deck can have the Crazyradio back')
        names = self.swarm_flight['names'] if self.swarm_flight else []
        try:
            await self._land_before_stop(names)
        except Exception as e:
            log(f'[as2_helper] landing before stopping failed: {e}')
        if self.simulate:
            await asyncio.sleep(1.5)
            self.sim_fleet = None
        else:
            for proc in self.swarm_procs:
                if proc.returncode is None:
                    try:
                        os.killpg(proc.pid, signal.SIGINT)  # ros2 launch shuts its nodes down
                    except OSError:
                        pass
            deadline = time.time() + STOP_TIMEOUT_S
            while time.time() < deadline and any(p.returncode is None for p in self.swarm_procs):
                await asyncio.sleep(0.3)
            for proc in self.swarm_procs:
                if proc.returncode is None:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except OSError:
                        pass
            self.swarm_procs = []
            if not self.swarm_sim:
                platform_up = await asyncio.to_thread(
                    lambda: subprocess.run(['pgrep', '-f', PLATFORM_PROCESS], capture_output=True).returncode == 0)
                if platform_up:
                    self.swarm_flight = None
                    self.set_phase('idle', 'Aerostack2 did not stop: its Crazyflie platform still holds the radio '
                                           '(pkill -f as2_platform_crazyflie), then press Connect')
                    return
        self.swarm_flight = None
        self.radio_free = True
        self.set_phase('idle', self._last_line())

    # ------------------------------------------------------------- the swarm monitor

    def swarm_status(self):
        if self.simulate:
            return self.sim_fleet.status() if self.sim_fleet else []
        return self.ros.swarm() if self.ros else []

    def _own_flight(self):
        return bool(self.flight and not self.flight.done())

    def _targets(self, ns):
        names = [d['name'] for d in self.swarm_status() if d['active']]
        return [ns] if ns else names

    def _interrupt_scripts(self, names, again=False):
        """One Ctrl+C to the scripts flying these drones, so that they send no more moves.
        Never twice for a Land (a second Ctrl+C is mission_autofly.py's kill switch)."""
        own = self.proc.pid if self.proc and self.proc.returncode is None else None
        for pid, text in find_scripts(names):
            if pid == own or (pid in self.interrupted and not again):
                continue
            try:
                os.kill(pid, signal.SIGINT)
                self.interrupted.add(pid)
                log(f'[as2_helper] Ctrl+C sent to {text} (pid {pid})')
            except OSError as e:
                log(f'[as2_helper] could not interrupt {text}: {e}')

    def _own_names(self):
        """The drones Flight Deck flies now: its swarm flight's, or crazy01 (its single take-off)."""
        if not self._own_flight():
            return set()
        return set(self.swarm_flight['names']) if self.swarm_flight else {NAMESPACE}

    async def swarm_stop(self, ns=None):
        """STOP for one drone or all: the kill switch to each at once (motors cut, the drone
        locked until power-cycled), then the scripts flying them get their Ctrl+C."""
        names = self._targets(ns)
        log(f'[as2_helper] STOP {"all" if ns is None else ns}: kill switch to {", ".join(names) or "no drone"}')
        # Flight Deck's own flight ends with this STOP: all of its swarm, or its single drone.
        ends_own = self._own_flight() and (ns is None or (ns == NAMESPACE and not self.swarm_flight))
        if self.simulate:
            for n in names:
                if self.sim_fleet:
                    self.sim_fleet.kill(n)
            if ends_own:
                await self.stop()
            return
        own_single = ends_own and not self.swarm_flight
        links = [self.ros.drones[n] for n in names if self.ros and n in self.ros.drones and not (own_single and n == NAMESPACE)]
        for link in links:
            link.kill_switch(repeats=1)  # first, every drone, before anything else
        if ends_own:
            await self.stop()  # Flight Deck's own flight: its kill switch and its script's Ctrl+C
        if ns is None:
            self._interrupt_scripts(names, again=True)
        await asyncio.to_thread(kill_all, links)  # then repeated for 0.5 s, as mission_autofly.py does

    async def swarm_land(self, ns=None):
        """Land one drone or all with Aerostack2's own landing, whatever script flies them.
        Flight Deck's own flight: its script lands its drones (its one Ctrl+C, see land);
        one drone of its swarm: Aerostack2 lands that one, the others keep hovering."""
        names = self._targets(ns)
        own = self._own_names()
        log(f'[as2_helper] Land {"all" if ns is None else ns}: {", ".join(names) or "no drone"}')
        if self.simulate:
            for n in names:
                if self.sim_fleet:
                    self.sim_fleet.land(n)
            if self._own_flight() and (ns is None or (ns == NAMESPACE and not self.swarm_flight)):
                await self.land()
            return
        if ns is None:
            self._interrupt_scripts(names)  # first: no more moves from them (never our own script: see land)
            if own:
                await self.land()
            for n in names:
                if n not in own and self.ros and n in self.ros.drones:
                    asyncio.create_task(self._land_one(self.ros.drones[n]))
            return
        if ns in own and not self.swarm_flight:
            await self.land()  # the single take-off: its script lands it
        elif self.ros and ns in self.ros.drones:
            asyncio.create_task(self._land_one(self.ros.drones[ns]))

    async def _land_one(self, link):
        # As mission_autofly.py stop_and_land(): a climb is let finish (Aerostack2 cannot land
        # mid-climb, and cancelling a take-off sends it to EMERGENCY).
        deadline = time.time() + 15
        while link.state() == 'TAKING_OFF' and time.time() < deadline:
            await asyncio.sleep(0.1)
        if link.state() != 'FLYING':
            return
        link.recorder.note('note', 'Flight Deck: Land')
        link.stop_moves()
        await asyncio.sleep(0.3)
        if not link.land():
            log(f'[as2_helper] {link.name}: its land behaviour does not answer')
            return
        # Aerostack2's land behaviour disarms it on touchdown. If that fails, an armed Brushless
        # idles its props on the floor: disarm it then, and only then, near the floor it took
        # off from (see DroneLink.disarm). A drone still up after LAND_WAIT_S, or gone quiet, is
        # left armed and said so.
        deadline = time.time() + LAND_WAIT_S
        while time.time() < deadline and link.state() not in ('LANDED', 'DISARMED', 'EMERGENCY'):
            await asyncio.sleep(0.2)
        settle = time.time() + AS2_DISARM_WAIT_S
        while time.time() < settle and link.state() == 'LANDED':
            await asyncio.sleep(0.2)
        state, up = link.state(), link.height_above_floor()
        if state == 'DISARMED':
            log(f'[as2_helper] {link.name}: landed and disarmed')
        elif state == 'EMERGENCY':
            log(f'[as2_helper] {link.name}: EMERGENCY after Land (stopped, or its landing failed): left as it is')
        elif state != 'LANDED':
            log(f'[as2_helper] {link.name}: {state or "no report"} {LAND_WAIT_S:.0f} s after Land: left armed '
                '(a disarm would stop its motors wherever it is)')
        elif up is not None and up > FLOOR_TOLERANCE_M:
            log(f'[as2_helper] {link.name}: Aerostack2 says landed, but it is {up:.2f} m above where it took off: left armed')
        else:
            log(f"[as2_helper] {link.name}: landed, but Aerostack2 left it armed: "
                f"{'disarmed by Flight Deck' if link.disarm() else 'NOT disarmed: its platform does not answer'}")

    def _my_recorder(self):
        """The recorder of the drone this helper flies (crazy01); none during a swarm flight."""
        if self.swarm_flight:
            return None
        if self.simulate:
            return self.sim_recorder
        return self.ros.recorders.get(NAMESPACE) if self.ros else None

    def driving(self):
        """Do the page's keys count now? Not before the script says so, never after Land or STOP."""
        return self.drive_on and not self.cancelled and self.mission_running()

    def drive(self, msg):
        """A key state from the page: forward, left, up, turn, each -1, 0 or 1."""
        try:
            keys = [int(msg[k]) for k in ('fwd', 'left', 'up', 'turn')]
        except (KeyError, TypeError, ValueError):
            return
        if any(k not in (-1, 0, 1) for k in keys) or not self.driving():
            return
        if keys != self.last_keys:  # changes only (held keys repeat every 0.1 s)
            self.last_keys = keys
            axes = (('forward', 'back'), ('left', 'right'), ('up', 'down'), ('turn left', 'turn right'))
            names = [plus if k == 1 else minus for (plus, minus), k in zip(axes, keys) if k]
            log(f'[as2_helper] keys: {", ".join(names) or "none"}')
            rec = self._my_recorder()
            if rec:
                rec.note('keys', ', '.join(names) or 'none')
        if self.simulate:
            self.sim.drive(keys)
            return
        try:
            self.proc.stdin.write(f'drive {keys[0]} {keys[1]} {keys[2]} {keys[3]}\n'.encode())
        except (BrokenPipeError, ConnectionResetError, AttributeError):
            pass

    async def land(self):
        """Land in the air, Cancel before take-off: the script's one Ctrl+C (see _pass_on_ctrl_c)."""
        self.cancelled = True
        if self.simulate and self.sim and self.sim.mission:
            self.sim.land_requested = True

    async def stop(self):
        """STOP: the kill switch at once, then the script's one Ctrl+C so that it ends."""
        if self.swarm_flight:  # every drone of Flight Deck's swarm flight
            names = self.swarm_flight['names']
            links = []
            if self.simulate:
                for n in names:
                    if self.sim_fleet:
                        self.sim_fleet.kill(n)
            elif self.ros:
                links = [self.ros.drones[n] for n in names if n in self.ros.drones]
                for link in links:
                    link.kill_switch(repeats=1)
            self.cancelled = True
            if links:
                await asyncio.to_thread(kill_all, links)
            await self.line('KILL SWITCH: motors cut (Flight Deck STOP ALL)')
            if self.proc and self.proc.returncode is None:
                asyncio.create_task(self._end_after_kill(self.proc))
            return
        if self.simulate:
            if self.sim:
                self.sim.kill()
        elif self.ros:
            self.ros.kill_switch(repeats=1)  # before anything else
        self.cancelled = True
        if self.ros and not self.simulate:
            await asyncio.to_thread(self.ros.kill_switch)  # and repeated for 0.5 s, as mission_autofly.py does
        await self.line('KILL SWITCH: motors cut (Flight Deck STOP)')
        if self.proc and self.proc.returncode is None:
            asyncio.create_task(self._end_after_kill(self.proc))

    async def _end_after_kill(self, proc):
        """After STOP the drone is locked until it is power-cycled, so a script that
        has not ended by itself can be ended: Aerostack2 can then be stopped."""
        try:
            await asyncio.wait_for(proc.wait(), END_AFTER_KILL_S)
        except asyncio.TimeoutError:
            await self.line(f'The flight script did not end {END_AFTER_KILL_S} s after the kill switch: ending it')
            proc.kill()

    # ------------------------------------------------------------- simulate mode

    async def _sim_mission(self, height):
        sim = self.sim
        sim.mission = True
        try:
            await self.line('Battery: 3.95 V')
            # mission_autofly.py's own OptiTrack refusals, for the stream being pretended
            refusal = self.sim_refuse or {
                'none': f"no OptiTrack data on {MOCAP_TOPIC}. Is this laptop on the arena network and the arena's OptiTrack stream running?",
                'nobody': f'OptiTrack streams orkar_agv101 but no "{NAMESPACE}". Name the rigid body "{NAMESPACE}" in Motive (or change rigid_body_name in config/config_optitrack.yaml).',
                'slow': f'only 12 OptiTrack frames/s of "{NAMESPACE}" reach this laptop (need {MIN_MOCAP_HZ}). Is it on the arena network by cable?',
            }.get(self.sim_mocap)
            await asyncio.sleep(1.0)
            if refusal:
                await self.line(f'NOT FLYING: {refusal}')
                return 0
            await self.line('OptiTrack: "crazy01" at 75 Hz, x +0.31 y -0.18 z +0.02 m, yaw +21 deg, tilt 0.8 deg (simulated)')
            if sim.dead or sim.land_requested:
                return 1
            await self.line(f'Taking off to {height:.2f} m!')
            sim.fly_to(height)
            while sim.z < height - 0.01 and not sim.dead and not sim.land_requested:
                await asyncio.sleep(0.05)
            if not sim.dead and not sim.land_requested:
                await self.line(f'Hovering at {height:.2f} m until Ctrl+C (at most 120 s)')
                await self.line(f'{DRIVE_READY}: 0.3 m/s, within 1.0 m of the take-off point and 0.3 to 1.0 m high. '
                                'Lands by itself after 120 s without a key. (simulated)')
                while not sim.dead and not sim.land_requested:
                    await asyncio.sleep(0.05)
            if sim.dead:
                return 130
            await self.line('Ctrl+C: stopping the move and landing. Press Ctrl+C again to cut the motors.')
            sim.fly_to(0)
            while sim.z > 0.005 and not sim.dead:
                await asyncio.sleep(0.05)
            sim.disarm()
            await self.line('On the ground')
            await self.line('Disarmed')
            return 0
        finally:
            sim.mission = False


class SimDrone:
    """--simulate: Aerostack2 and crazy01 as the page would see them (no ROS, no radio). Driving
    follows mission_autofly.py --drive roughly: 0.3 m/s, 0.2 m/s up and down, 45 deg/s, inside
    1 m of the take-off point and 0.3 to 1.0 m high; a key state older than 0.3 s is released."""

    def __init__(self):
        self.running = False
        self.mission = False
        self.dead = False
        self.land_requested = False
        self.armed = False
        self.x, self.y, self.yaw = 0.31, -0.18, math.radians(21)
        self.home = (self.x, self.y)
        self.z = 0.0
        self.target = 0.0
        self.keys, self.keys_at = (0, 0, 0, 0), 0.0
        self.t = time.time()

    def start(self):
        self.running = True

    def fly_to(self, z):
        self.armed = True
        self.target = z

    def disarm(self):
        self.armed = False

    def kill(self):
        self.dead = True
        self.armed = False

    def drive(self, keys):
        self.keys, self.keys_at = tuple(keys), time.time()

    def _step(self):
        now = time.time()
        dt, self.t = now - self.t, now
        if self.dead:
            self.z = max(0.0, self.z - 3.0 * dt)
            return
        fwd, left, up, turn = self.keys if now - self.keys_at < 0.3 and self.mission else (0, 0, 0, 0)
        if up and self.target > 0.25:  # driving: move the hover height within 0.3 to 1.0 m
            self.target = max(0.3, min(1.0, self.target + 0.2 * up * dt))
        step = 0.2 * dt  # Aerostack2 take-off and land speed in mission_autofly.py
        self.z += max(-step, min(step, self.target - self.z))
        self.yaw += math.radians(45) * turn * dt
        vx = 0.3 * (fwd * math.cos(self.yaw) - left * math.sin(self.yaw))
        vy = 0.3 * (fwd * math.sin(self.yaw) + left * math.cos(self.yaw))
        self.x = max(self.home[0] - 1.0, min(self.home[0] + 1.0, self.x + vx * dt))
        self.y = max(self.home[1] - 1.0, min(self.home[1] + 1.0, self.y + vy * dt))

    def as2(self):
        if not self.running:
            return None
        self._step()
        if self.dead:
            state = 'EMERGENCY'
        elif not self.armed:
            state = 'DISARMED'
        elif self.target > self.z + 0.01:
            state = 'TAKING_OFF'
        elif self.target < self.z - 0.01:
            state = 'LANDING'
        else:
            state = 'FLYING' if self.z > 0.02 else 'LANDED'
        return {'connected': True, 'armed': self.armed, 'state': state}

    def pose(self):
        if not self.running:
            return None
        self._step()
        t = time.time()
        wob = 0.012 if self.z > 0.05 else 0.0  # a hovering drone wanders a little
        return {'x': self.x + wob * math.sin(t * 1.3), 'y': self.y + wob * math.cos(t * 0.9), 'z': self.z,
                'qx': 0.0, 'qy': 0.0, 'qz': math.sin(self.yaw / 2), 'qw': math.cos(self.yaw / 2), 'at': t}


class SimFleet:
    """--sim-swarm N: N simulated Aerostack2 drones (drone0, drone1, ...) circling at their own
    heights, for testing the page's swarm monitor (no ROS, nothing flies). drone0 and drone1
    circle side by side in step, so that once a lap they pass 0.25 m apart."""

    LAP_S = 12.0

    def __init__(self, n):
        layout = [((0.0, 0.0), 0.5, 0.8, 0.0), ((1.25, 0.0), 0.5, 0.8, math.pi), ((0.6, 1.3), 0.4, 1.0, 0.0),
                  ((-1.2, 1.0), 0.4, 0.6, 1.0), ((1.8, 1.4), 0.3, 0.9, 2.0)]
        self.t0 = time.time()
        self.drones = {}
        for i in range(n):
            c, r, h, phase = layout[i % len(layout)]
            c = (c[0], c[1] + 3.0 * (i // len(layout)))  # more than 5: another row further on
            self.drones[f'drone{i}'] = {'c': c, 'r': r, 'h': h, 'phase': phase, 'state': 'FLYING', 'z': h,
                                        'battery': 3.95 - 0.04 * i, 't': time.time()}

    def _step(self, d, now):
        dt, d['t'] = now - d['t'], now
        if d['state'] == 'EMERGENCY':
            d['z'] = max(0.0, d['z'] - 3.0 * dt)
        elif d['state'] == 'LANDING':
            d['z'] = max(0.0, d['z'] - 0.2 * dt)
            if d['z'] == 0.0:
                d['state'] = 'DISARMED'

    def _xy(self, d, now):
        if d['state'] != 'FLYING':
            return d.setdefault('stopped_xy', self._circle(d, now))
        return self._circle(d, now)

    def _circle(self, d, now):
        a = d['phase'] + 2 * math.pi * (now - self.t0) / self.LAP_S
        return (d['c'][0] + d['r'] * math.cos(a), d['c'][1] + d['r'] * math.sin(a))

    def status(self):
        now = time.time()
        out = []
        for name, d in self.drones.items():
            self._step(d, now)
            x, y = self._xy(d, now)
            yaw = d['phase'] + 2 * math.pi * (now - self.t0) / self.LAP_S + math.pi / 2
            out.append({'name': name, 'setup': 'sim', 'active': True, 'connected': True,
                        'armed': d['state'] not in ('DISARMED', 'EMERGENCY'), 'state': d['state'], 'infoAge': 0.05,
                        'battery': d['battery'], 'poseAge': 0.05,
                        'pose': {'x': round(x, 4), 'y': round(y, 4), 'z': round(d['z'], 4),
                                 'qx': 0.0, 'qy': 0.0, 'qz': round(math.sin(yaw / 2), 4), 'qw': round(math.cos(yaw / 2), 4)}})
        return out

    def kill(self, name):
        if name in self.drones and self.drones[name]['state'] in ('FLYING', 'LANDING'):
            self._xy(self.drones[name], time.time())
            self.drones[name]['stopped_xy'] = self._circle(self.drones[name], time.time())
            self.drones[name]['state'] = 'EMERGENCY'

    def land(self, name):
        if name in self.drones and self.drones[name]['state'] == 'FLYING':
            self.drones[name]['stopped_xy'] = self._circle(self.drones[name], time.time())
            self.drones[name]['state'] = 'LANDING'


class SimSwarmFlight:
    """simulate mode: Multi mode's swarm take-off, faked (the demo, the page's tests: nothing
    flies). The named drones stand on the floor 1 m apart (CW2's world_swarm.yaml places, then
    a grid), climb at swarm_hold.py's 0.2 m/s to the height, hover with a little sway, and land
    at 0.2 m/s when told (a climb finishes first); STOP drops one. The swarm monitor's status
    format, so the page sees it as it sees a real swarm."""

    PLACES = [(-1.0, 0.0), (1.0, 0.0), (0.0, 0.0), (0.0, 1.0), (0.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    SPEED = 0.2

    def __init__(self, names, height):
        self.height = height
        self.t0 = time.time()
        self.drones = {}
        for i, n in enumerate(names):
            x, y = self.PLACES[i % len(self.PLACES)]
            self.drones[n] = {'x': x + 3.0 * (i // len(self.PLACES)), 'y': y, 'z': 0.0, 'state': 'DISARMED',
                              'armed': False, 't': time.time(), 'battery': 3.98 - 0.03 * i, 'sway': 0.7 * i,
                              'land_after_climb': False, 'down_at': None}

    def state(self, name):
        d = self.drones.get(name)
        if not d:
            return None
        self._step(d, time.time())
        return d['state']

    def takeoff(self):
        for d in self.drones.values():
            if d['state'] == 'DISARMED':
                d.update(state='TAKING_OFF', armed=True, t=time.time())

    def land(self, name):
        for n, d in self.drones.items():
            if name not in (None, n):
                continue
            if d['state'] == 'FLYING':
                d['state'] = 'LANDING'
            elif d['state'] == 'TAKING_OFF':
                d['land_after_climb'] = True  # Aerostack2 cannot land mid-climb

    def kill(self, name):
        d = self.drones.get(name)
        if d and d['state'] in ('TAKING_OFF', 'FLYING', 'LANDING', 'LANDED'):
            d.update(state='EMERGENCY', armed=False)

    def _step(self, d, now):
        dt, d['t'] = now - d['t'], now
        if d['state'] == 'TAKING_OFF':
            d['z'] = min(self.height, d['z'] + self.SPEED * dt)
            if d['z'] >= self.height:
                d['state'] = 'LANDING' if d['land_after_climb'] else 'FLYING'
        elif d['state'] == 'LANDING':
            d['z'] = max(0.0, d['z'] - self.SPEED * dt)
            if d['z'] == 0.0:
                d.update(state='LANDED', down_at=now)
        elif d['state'] == 'LANDED' and now - d['down_at'] > 0.5:
            d.update(state='DISARMED', armed=False)  # Aerostack2's land behaviour disarms on touchdown
        elif d['state'] == 'EMERGENCY':
            d['z'] = max(0.0, d['z'] - 3.0 * dt)

    def status(self):
        now = time.time()
        out = []
        for name, d in self.drones.items():
            self._step(d, now)
            up = d['state'] in ('TAKING_OFF', 'FLYING', 'LANDING')
            a = now - self.t0 + d['sway']
            x = d['x'] + (0.03 * math.sin(0.9 * a) if up else 0.0)
            y = d['y'] + (0.03 * math.cos(0.7 * a) if up else 0.0)
            out.append({'name': name, 'setup': 'sim', 'active': True, 'connected': True, 'armed': d['armed'],
                        'state': d['state'], 'infoAge': 0.05, 'battery': d['battery'], 'poseAge': 0.05,
                        'pose': {'x': round(x, 4), 'y': round(y, 4), 'z': round(d['z'], 4),
                                 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}})
        return out


class FlightAbort(Exception):
    pass


def mocap_summary(now, last_frame_at, bodies, body_times, rates=None):
    """The OptiTrack stream for the page: is it there, is crazy01 in it, how many frames/s
    of crazy01 arrive (mission_autofly.py's rate formula, over the last 2 s), and of every
    rigid body (rates: a swarm take-off needs each drone's)."""
    recent = [t for t in body_times if now - t <= 2.0]
    seen = bool(recent) and now - recent[-1] < 0.5
    hz = (len(recent) - 1) / max(recent[-1] - recent[0], 1e-3) if seen and len(recent) >= 2 else 0
    return {'topic': MOCAP_TOPIC, 'body': NAMESPACE, 'minHz': MIN_MOCAP_HZ, 'stream': now - last_frame_at < 1.0,
            'bodies': sorted(bodies), 'seen': seen, 'hz': round(hz), 'rates': rates or {}}


def body_rates(now, times_by_body):
    """Frames/s of each rigid body seen in the last 0.5 s, over the last 2 s (mission_autofly.py's formula)."""
    out = {}
    for name, times in times_by_body.items():
        recent = [t for t in times if now - t <= 2.0]
        if len(recent) >= 2 and now - recent[-1] < 0.5:
            out[name] = round((len(recent) - 1) / max(recent[-1] - recent[0], 1e-3))
    return out


def swarm_config(base, drones, setup):
    """Aerostack2's config for a swarm take-off: `base`'s global sections (the brushless
    project's config.yaml for the Flow deck, config_optitrack.yaml for OptiTrack: the settings
    flown on crazy01), then a block per drone: its URI, and with OptiTrack its rigid body,
    named like the drone. The Crazyflie platform connects to every drone listed."""
    lines = base.splitlines()
    first = next((i for i, line in enumerate(lines) if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*:\s*', line)), len(lines))
    head = lines[:first]
    while head and (not head[-1].strip() or head[-1].lstrip().startswith('#')):
        head.pop()  # the base's comments about its own drone
    out = head + ['', '# Flight Deck, Multi mode: the drones ticked on the page']
    for d in drones:
        out += ['', f"{d['name']}:", '  platform:', '    ros__parameters:', f"      uri: {d['uri']}"]
        if setup == 'optitrack':
            out += ['  state_estimator:', '    ros__parameters:', f"      rigid_body_name: \"{d['name']}\""]
    return '\n'.join(out) + '\n'


def swarm_request_problem(drones, height, setup):
    """Why a swarm take-off request cannot be flown as it is, or None."""
    if not isinstance(drones, list) or not 1 <= len(drones) <= SWARM_MAX:
        return f'1 to {SWARM_MAX} drones.'
    names, uris = set(), set()
    for d in drones:
        if not isinstance(d, dict) or not isinstance(d.get('name'), str) or not isinstance(d.get('uri'), str):
            return 'Each drone needs a name and a URI.'
        if not SWARM_NAME_RE.fullmatch(d['name']):
            return f"{d['name']!r} is not an Aerostack2 namespace (letters, digits and _, not starting with a digit)."
        m = SWARM_URI_RE.fullmatch(d['uri'])
        if not m or int(m[1]) > 125:
            return f"{d['uri']!r} is not a radio URI (radio://0/<channel 0-125>/<rate>/<10 hex digits>)."
        if d['name'] in names or d['uri'].upper() in uris:
            return f"{d['name']} ({d['uri']}) is listed twice."
        names.add(d['name'])
        uris.add(d['uri'].upper())
    if height not in HEIGHTS:
        return f'Height must be one of {HEIGHTS} m.'
    if setup not in ('flow', 'optitrack'):
        return 'Setup must be flow or optitrack.'
    return None


async def main():
    ap = argparse.ArgumentParser(description='Flight Deck Aerostack2 helper')
    ap.add_argument('--port', type=int, default=8767)
    ap.add_argument('--origin', default='http://127.0.0.1:8765')
    ap.add_argument('--project', default='/home/drone/project_gazebo_ws/src/project_crazyflie_brushless')
    ap.add_argument('--simulate', action='store_true', help='fake Aerostack2 and the flight (testing the page)')
    ap.add_argument('--sim-mocap', choices=('ok', 'none', 'nobody', 'slow'), default='ok',
                    help='--simulate: the OptiTrack stream to pretend (none: no data, nobody: no crazy01, slow: 12 Hz)')
    ap.add_argument('--sim-refuse', metavar='REASON', help='--simulate: the mission refuses to fly with this reason')
    ap.add_argument('--flights', metavar='DIR', help=f'where recorded flights are saved (default {FLIGHTS_DIR})')
    ap.add_argument('--sim-swarm', type=int, default=0, metavar='N', help='--simulate: N drones flying for the swarm monitor')
    ap.add_argument('--swarm-sim', action='store_true',
                    help="tests, ROS domain 42 only: a swarm take-off launches Aerostack2's multirotor simulator, not the Crazyflie platform")
    args = ap.parse_args()
    if args.swarm_sim and os.environ.get('ROS_DOMAIN_ID') != '42':
        ap.error('--swarm-sim runs on ROS domain 42 only (never next to real drones)')
    helper = Helper(args.project, args.simulate, args.flights, swarm_sim=args.swarm_sim)
    helper.sim_mocap, helper.sim_refuse = args.sim_mocap, args.sim_refuse
    if args.simulate and args.sim_swarm > 0:
        helper.sim_fleet = SimFleet(args.sim_swarm)
    busy = asyncio.Lock()

    async def handler(ws):
        if busy.locked():
            await ws.close(1013, 'Aerostack2 helper already in use by another page')
            return
        async with busy:
            helper.page = ws
            log(f'[as2_helper] page connected from {ws.request.headers.get("Origin")}')
            pump = asyncio.create_task(status_pump(helper))
            try:
                async for raw in ws:
                    try:
                        msg = json.loads(raw)
                    except ValueError:
                        continue
                    op = msg.get('op')
                    if op == 'takeoff':
                        h = msg.get('height')
                        err = await helper.takeoff(float(h)) if isinstance(h, (int, float)) else 'Height missing.'
                        if err:
                            await helper.send({'ev': 'error', 'message': err})
                    elif op == 'swarm_takeoff':  # Multi mode's Take off: the ticked drones
                        h = msg.get('height')
                        err = (await helper.swarm_takeoff(msg.get('drones'), float(h), msg.get('setup'))
                               if isinstance(h, (int, float)) else 'Height missing.')
                        if err:
                            await helper.send({'ev': 'error', 'message': err})
                    elif op == 'land':
                        await helper.land()
                    elif op == 'drive':
                        helper.drive(msg)
                    elif op == 'swarm_stop':  # the swarm monitor: one drone (ns) or all
                        await helper.swarm_stop(msg.get('ns'))
                    elif op == 'swarm_land':
                        await helper.swarm_land(msg.get('ns'))
                    elif op == 'stop':
                        await helper.stop()
                    elif op == 'lines':
                        await helper.send({'ev': 'lines', 'lines': helper.lines})
                    elif op == 'flights':  # Flight review: the saved flights
                        await helper.send({'ev': 'flights', 'list': list_flights(helper.flights_dir)})
                    elif op == 'flight':
                        flight = read_flight(msg.get('id'), helper.flights_dir)
                        await helper.send({'ev': 'flightlog', 'id': msg.get('id'), 'log': flight})
            except websockets.ConnectionClosed:
                pass  # the page went away without closing (tab killed): handled below
            finally:
                pump.cancel()
                helper.page = None
                log('[as2_helper] page disconnected')
                if helper.flight and not helper.flight.done():
                    log('[as2_helper] page left during a flight: landing')
                    await helper.land()

    async def status_pump(h):
        reported = None
        while True:
            try:
                await h.send(h.status())
            except Exception as e:  # a bad field must not silence the page for the rest of a flight
                if repr(e) != reported:
                    reported = repr(e)
                    log(f'[as2_helper] status error: {reported}')
                await h.send({'ev': 'status', 'phase': h.phase, 'message': h.message, 'radioFree': h.radio_free,
                              'ros': bool(h.ros) or h.simulate, 'simulated': h.simulate, 'as2': None, 'pose': None,
                              'tmux': False, 'optitrack': None, 'result': h.result, 'statusError': reported})
            await asyncio.sleep(0.1)

    # Ctrl+C, kill or a closed terminal: never just vanish from under a flying drone.
    quit_now = asyncio.Event()
    restart = asyncio.Event()  # set by watch_network() below
    ctrl_c = 0

    def on_signal(sig):
        nonlocal ctrl_c
        restart.clear()  # asked to stop: stop, never restart
        if sig == signal.SIGHUP:  # the terminal is gone: nowhere left to print
            sys.stdout = sys.stderr = open(os.devnull, 'w')
        quit_now.set()
        if not (helper.flight and not helper.flight.done()):
            return
        if sig == signal.SIGINT:
            ctrl_c += 1
        if ctrl_c >= 2 and helper.mission_running():
            log('[as2_helper] Ctrl+C again: KILL SWITCH')
            asyncio.ensure_future(helper.stop())
        elif ctrl_c >= 2:  # the script has ended: nothing in the air to cut
            log('[as2_helper] still stopping Aerostack2')
        else:
            log(f'[as2_helper] {signal.Signals(sig).name} during a flight: landing it, then stopping Aerostack2'
                f'{" (Ctrl+C again cuts the motors)" if sig == signal.SIGINT else ""}')
            asyncio.ensure_future(helper.land())

    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        loop.add_signal_handler(sig, on_signal, sig)

    # A network change (joining the arena Wi-Fi after starting) leaves ROS blind: start afresh,
    # never during a flight, and only once the new addresses have held for two checks.
    async def watch_network():
        start = local_addresses()
        last = start
        while not helper.simulate and start is not None:
            await asyncio.sleep(NET_CHECK_S)
            now = local_addresses()
            settled = now is not None and now == last and bool(now)
            last = now
            if quit_now.is_set():
                return
            if settled and now != start and not (helper.flight and not helper.flight.done()):
                log(f'[as2_helper] network changed ({", ".join(sorted(start)) or "none"} -> '
                    f'{", ".join(sorted(now))}): restarting so that ROS sees the new network')
                restart.set()
                quit_now.set()
                return

    asyncio.create_task(watch_network())

    async def end_silent_recordings():  # a flight whose Aerostack2 stopped reporting
        while True:
            await asyncio.sleep(1)
            for rec in helper.recorders():
                rec.tick()

    asyncio.create_task(end_silent_recordings())

    log(f'as2_helper on ws://127.0.0.1:{args.port} for pages from {args.origin}'
        f'{" (SIMULATED: nothing is started, nothing flies)" if args.simulate else ""}'
        f'{"" if args.simulate or helper.ros else f" WITHOUT ROS: {helper.ros_error}"}')
    async with websockets.serve(handler, '127.0.0.1', args.port, origins=[args.origin], max_size=1 << 16):
        await quit_now.wait()
        if helper.flight and not helper.flight.done():
            await helper.flight  # lands, then stops Aerostack2; the page can still press STOP meanwhile
    if helper.ros:
        helper.ros.close()
    if restart.is_set():
        os.execv(sys.executable, [sys.executable] + sys.orig_argv[1:])  # same pid: start.sh still tracks it
    log('[as2_helper] stopped')


if __name__ == '__main__':
    asyncio.run(main())
