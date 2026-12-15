#!/usr/bin/env python3
"""Flight Deck's swarm take-off: the named drones climb together, hover until told to
land, then land together. Run by Flight Deck's Aerostack2 helper (dev/as2_helper.py, Multi
mode's Take off) once it has started Aerostack2 for exactly these drones. It is
mission_autofly.py --hold for several drones, with its numbers and its safety:

  preflight, each drone: Aerostack2 connected and DISARMED (not left in EMERGENCY or in a
    half-finished flight), battery at least MIN_BATTERY_V. With --shared-frame (OptiTrack,
    or the simulator) every pair also at least MIN_SEPARATION_M apart before anything arms;
    Flow-deck drones each measure from where they started, so there it cannot be checked.
  take-off: arm and offboard each, then all climb together to --height at SPEED. If one
    fails, the others land again.
  hold: hover until Ctrl+C, the line "land" on stdin, stdin closing (the helper gone), every
    drone down (landed or stopped one by one from Flight Deck), or HOLD_LIMIT_S.
  Ctrl+C once  -> land them all (0.2 m/s). A climb is let finish first: Aerostack2 cannot
                  land from TAKING_OFF, and cancelling a take-off sends it to EMERGENCY.
  Ctrl+C again -> KILL SWITCH for every drone: motors cut at once, they drop.
  Each drone is disarmed at the end, never while Aerostack2 says it is in the air.

usage: python3 swarm_hold.py -n drone0 drone1 [...] --height 0.5 [--shared-frame] [-s]
"""
import argparse
import itertools
import math
import signal
import sys
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from as2_msgs.msg import AlertEvent, PlatformStatus
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from as2_python_api.drone_interface import DroneInterface

# mission_autofly.py's numbers
SPEED = 0.2             # m/s, climb and descent (MotionCommander's default)
HOLD_LIMIT_S = 120      # land by itself after this long, in case nobody presses Land
MIN_BATTERY_V = 3.7     # resting voltage of the 1-cell LiPo: below this, charge first
HEIGHT_RANGE = (0.4, 1.5)  # m
# Flight Deck's swarm monitor warns under this distance (js/swarm.js SWARM.warnM)
MIN_SEPARATION_M = 0.5
PREFLIGHT_S = 8         # how long to wait for every drone's first answers

AIRBORNE = (PlatformStatus.TAKING_OFF, PlatformStatus.FLYING, PlatformStatus.LANDING)
STATE_NAMES = {PlatformStatus.EMERGENCY: 'EMERGENCY', PlatformStatus.DISARMED: 'DISARMED',
               PlatformStatus.LANDED: 'LANDED', PlatformStatus.TAKING_OFF: 'TAKING_OFF',
               PlatformStatus.FLYING: 'FLYING', PlatformStatus.LANDING: 'LANDING'}


class PreflightFailed(Exception):
    pass


class QuietWhenUnread:
    """stdout that drops what nobody reads any more (as mission_autofly.py): if the helper
    dies, a print must not raise BrokenPipeError and skip the landing."""

    def __init__(self, stream):
        self.stream = stream

    def write(self, text):
        try:
            return self.stream.write(text)
        except OSError:
            return len(text)

    def flush(self):
        try:
            self.stream.flush()
        except OSError:
            pass

    def __getattr__(self, name):
        return getattr(self.stream, name)


class Drone:
    """One drone of the swarm: its DroneInterface and its battery readings."""

    def __init__(self, name, use_sim_time):
        self.name = name
        self.uav = DroneInterface(drone_id=name, use_sim_time=use_sim_time, verbose=False)
        self.volts = []
        self.uav.create_subscription(BatteryState, 'sensor_measurements/battery',
                                     lambda m: self.volts.append(m.voltage), qos_profile_sensor_data)
        # Its own pose subscription: DroneInterface.position reads (0, 0, 0) until a pose arrived,
        # which would look like every drone standing in one spot.
        self.xy = None
        self.uav.create_subscription(PoseStamped, 'self_localization/pose',
                                     lambda m: setattr(self, 'xy', (m.pose.position.x, m.pose.position.y)),
                                     qos_profile_sensor_data)
        self.started = False  # armed by this script: there is something to undo
        self.failed = None    # what went wrong in its take-off

    @property
    def state(self):
        return self.uav.info['state']

    def state_name(self):
        return STATE_NAMES.get(self.state, str(self.state))


def together(drones, task):
    """Run task(drone) for every drone at once (threads); wait for all."""
    threads = [threading.Thread(target=task, args=(d,), daemon=True) for d in drones]
    for t in threads:
        t.start()
    for t in threads:
        while t.is_alive():
            t.join(0.1)  # in short slices, so a Ctrl+C reaches this thread


def preflight(drones, shared_frame):
    deadline = time.time() + PREFLIGHT_S
    while time.time() < deadline and not all(d.uav.info['connected'] and d.volts and (d.xy or not shared_frame)
                                             for d in drones):
        time.sleep(0.1)
    problems = []
    for d in drones:
        if not d.uav.info['connected']:
            problems.append(f'{d.name}: Aerostack2 is not connected to it')
        elif d.state != PlatformStatus.DISARMED:
            why = 'left by a kill switch' if d.state == PlatformStatus.EMERGENCY else 'left over from an earlier run'
            problems.append(f'{d.name}: Aerostack2 is in {d.state_name()} ({why}): switch it off and on')
        elif not d.volts:
            problems.append(f'{d.name}: no battery reading')
        elif d.volts[-1] < MIN_BATTERY_V:
            problems.append(f'{d.name}: battery {d.volts[-1]:.2f} V is below {MIN_BATTERY_V} V: charge it first')
        elif shared_frame and not d.xy:
            problems.append(f'{d.name}: no position from Aerostack2 (OptiTrack: is its rigid body named {d.name}?)')
    if problems:
        raise PreflightFailed('; '.join(problems))
    print('Batteries: ' + ', '.join(f'{d.name} {d.volts[-1]:.2f} V' for d in drones))
    if not shared_frame:
        print('Positions: each drone measures from where it started (Flow deck), so their distances '
              'cannot be checked here: they must stand at least 1 m apart.')
        return
    gaps = [(math.dist(a.xy, b.xy), a, b) for a, b in itertools.combinations(drones, 2)]
    for gap, a, b in gaps:
        if gap < MIN_SEPARATION_M:
            raise PreflightFailed(f'{a.name} and {b.name} stand {gap:.2f} m apart: move them at least '
                                  f'{MIN_SEPARATION_M} m apart before taking off')
    if gaps:
        print(f'Positions: closest pair {min(g for g, _, _ in gaps):.2f} m apart (at least {MIN_SEPARATION_M} m)')


def kill_switch(drones):
    """Aerostack2's kill switch for every drone, repeated for 0.5 s (as mission_autofly.py)."""
    msg = AlertEvent()
    msg.alert = AlertEvent.KILL_SWITCH
    for _ in range(50):
        for d in drones:
            d.uav.alert_pub.publish(msg)
        time.sleep(0.01)


def wait_while(d, states, seconds):
    deadline = time.time() + seconds
    while d.state in states and time.time() < deadline:
        time.sleep(0.1)
    return d.state


def stop_and_land(d):
    """Cancel its move and land it (mission_autofly.py stop_and_land): a climb finishes first."""
    try:
        d.uav.go_to.stop()
        d.uav.follow_path.stop()
    except Exception:
        pass
    if wait_while(d, (PlatformStatus.TAKING_OFF,), 15) == PlatformStatus.FLYING:
        d.uav.land(speed=SPEED)
    wait_while(d, (PlatformStatus.LANDING,), 15)


def take_off(drones, height):
    for d in drones:
        if not d.uav.arm():
            raise PreflightFailed(f'{d.name}: arming failed (the drone refused, or its platform did not answer)')
        d.started = True
        if not d.uav.offboard():
            raise PreflightFailed(f'{d.name}: offboard mode failed')
    print(f'Taking off to {height:.2f} m: {", ".join(d.name for d in drones)}', flush=True)

    def climb(d):
        try:
            if not d.uav.takeoff(height=height, speed=SPEED):
                d.failed = 'take-off failed'
        except Exception as e:
            d.failed = f'take-off error: {e}'
    together(drones, climb)
    bad = [d for d in drones if d.failed]
    if bad:
        raise PreflightFailed('; '.join(f'{d.name}: {d.failed}' for d in bad) + ': landing the others')


def hold(drones, land_asked):
    print(f'Hovering: {", ".join(d.name for d in drones)}. Land all and STOP ALL are in Flight Deck '
          f'(at most {HOLD_LIMIT_S} s, then they land by themselves).', flush=True)
    start = time.time()
    while not land_asked.is_set():
        if time.time() - start > HOLD_LIMIT_S:
            print(f'Hold limit of {HOLD_LIMIT_S} s reached: landing')
            return
        if not any(d.state in AIRBORNE for d in drones):
            print('Every drone is down (landed or stopped from Flight Deck)')
            return
        time.sleep(0.1)
    print('Asked to land')


def land_all(drones):
    up = [d for d in drones if d.state in AIRBORNE]
    if not up:
        return
    print(f'Landing: {", ".join(d.name for d in up)}', flush=True)
    together(up, stop_and_land)


def stay_until_down(drones):
    """Never leave a drone in the air: retry its landing; Ctrl+C cuts the motors."""
    for _ in range(3):
        up = [d for d in drones if d.state in AIRBORNE]
        if not up:
            return
        print(f'Still up: {", ".join(f"{d.name} ({d.state_name()})" for d in up)}: retrying the landing. '
              'Ctrl+C cuts the motors.')
        together(up, stop_and_land)


def read_stdin(land_asked):
    """The helper's line "land", or stdin closing (the helper gone): land."""
    try:
        for line in sys.stdin:
            if line.strip() == 'land':
                break
    except Exception:
        pass
    land_asked.set()


def main():
    sys.stdout = QuietWhenUnread(sys.stdout)
    ap = argparse.ArgumentParser(description='Flight Deck: take several drones off, hover, land them')
    ap.add_argument('-n', '--names', nargs='+', required=True, help='the drones (Aerostack2 namespaces)')
    ap.add_argument('--height', type=float, required=True, help=f'm, {HEIGHT_RANGE[0]} to {HEIGHT_RANGE[1]}')
    ap.add_argument('--shared-frame', action='store_true',
                    help='positions share one frame (OptiTrack or the simulator): check their separation')
    ap.add_argument('-s', '--use_sim_time', action='store_true', help='use simulation time')
    args = ap.parse_args()
    if not HEIGHT_RANGE[0] <= args.height <= HEIGHT_RANGE[1]:
        ap.error(f'--height must be between {HEIGHT_RANGE[0]} and {HEIGHT_RANGE[1]} m')
    if len(set(args.names)) != len(args.names):
        ap.error('each drone once')

    # Ctrl+C lands, whoever started this: a process started in the background by a shell
    # script inherits Ctrl+C as ignored, and then Land would do nothing until HOLD_LIMIT_S.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    # Ctrl+C stays with this script: rclpy's own handler would shut ROS down first, and then
    # the drones could no longer be told to land or stop.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    drones = [Drone(n, args.use_sim_time) for n in args.names]
    land_asked = threading.Event()
    threading.Thread(target=read_stdin, args=(land_asked,), daemon=True).start()
    killed = False
    code = 0
    try:
        preflight(drones, args.shared_frame)
        take_off(drones, args.height)
        hold(drones, land_asked)
        land_all(drones)
    except PreflightFailed as err:
        if any(d.started for d in drones):
            print(f'{err}')
            code = 1
            try:
                land_all(drones)
            except KeyboardInterrupt:
                kill_switch(drones)
                killed = True
                print('KILL SWITCH: motors cut')
        else:
            print(f'NOT FLYING: {err}')
            code = 2
    except KeyboardInterrupt:
        if not any(d.started for d in drones):
            print('\nCtrl+C before arming: nothing to stop')
        else:
            print('\nCtrl+C: landing them all. Press Ctrl+C again to cut every motor.', flush=True)
            try:
                land_all(drones)
            except KeyboardInterrupt:
                kill_switch(drones)
                killed = True
                print('KILL SWITCH: motors cut')
    finally:
        started = [d for d in drones if d.started]
        if started:
            if not killed:
                try:
                    stay_until_down(started)
                except KeyboardInterrupt:
                    kill_switch(started)
                    print('KILL SWITCH: motors cut')
            for d in started:
                if d.state in AIRBORNE:
                    print(f'{d.name} is still {d.state_name()}: NOT disarmed (a disarm would stop its motors in the air)')
                    continue
                d.uav.manual()
                if d.uav.info['armed']:
                    d.uav.disarm()
            down = [d.name for d in started if d.state not in AIRBORNE]
            print(f'Disarmed: {", ".join(down)}')
            print('Battery now: ' + ', '.join(f'{d.name} {d.volts[-1]:.2f} V' for d in started if d.volts))
        for d in drones:
            d.uav.shutdown()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
