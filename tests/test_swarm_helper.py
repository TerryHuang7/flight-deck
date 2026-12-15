#!/usr/bin/env python3
"""Tests for the swarm monitor in dev/as2_helper.py, with no ROS: which running scripts LAND
ALL and STOP ALL interrupt, and how often; when a drone landed by LAND ALL gets disarmed.

LAND ALL sends each script flying the swarm one Ctrl+C (so that it sends no more moves), and
never a second one: mission_autofly.py takes a second Ctrl+C as its kill switch. STOP ALL
may send another (the motors are cut already). Scripts flying other drones are left alone.

Aerostack2's land behaviour disarms a drone on touchdown; the helper disarms one only if that
failed, and only on the floor: a Crazyflie's disarm turns its motors off wherever it is
(crazyflie_platform.cpp ownSetArmingState: sendStop), and Aerostack2 passes it on in any state.

usage: python3 tests/test_swarm_helper.py
"""
import asyncio
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'dev'))
import as2_helper as h  # noqa: E402

failures = 0


def check(name, ok, detail=''):
    global failures
    print(f'{"PASS" if ok else "FAIL"} {name}{"" if ok else f": {detail}"}')
    failures += not ok


DUMMY = """import signal, sys, time
log = sys.argv[1]
def on_int(*_):
    open(log, 'a').write('ctrl-c\\n')
signal.signal(signal.SIGINT, on_int)
open(log, 'a').write('started\\n')
end = time.time() + 30
while time.time() < end:
    time.sleep(0.05)
"""


class FakeLink:
    """A drone for Helper._land_one: flying until Land, then these states at these times
    (seconds after Land; None = gone quiet), this far above the floor it took off from."""

    def __init__(self, name, states, up=0.0):
        self.name, self.states, self.up = name, states, up
        self.landed_at = None
        self.disarmed = 0
        self.recorder = NS(note=lambda *a: None)

    def state(self):
        if self.landed_at is None:
            return 'FLYING'
        now = [st for after, st in self.states if time.time() - self.landed_at >= after]
        return now[-1] if now else 'FLYING'

    def stop_moves(self):
        pass

    def land(self):
        self.landed_at = time.time()
        return True

    def disarm(self):
        self.disarmed += 1
        return True

    def height_above_floor(self):
        return self.up


async def land_then_disarm(helper):
    h.LAND_WAIT_S, h.AS2_DISARM_WAIT_S = 1.0, 0.5  # 40 s and 4 s in flight
    cases = {
        'lands, Aerostack2 disarms it': FakeLink('i', [(0.2, 'LANDING'), (0.6, 'LANDED'), (0.7, 'DISARMED')], up=0.01),
        'lands, Aerostack2 left it armed': FakeLink('a', [(0.2, 'LANDING'), (0.6, 'LANDED')], up=0.01),
        'lands, left armed; the helper started mid-flight, floor unknown': FakeLink('b', [(0.3, 'LANDED')], up=None),
        'still flying at the deadline (its land refused)': FakeLink('c', []),
        'still landing at the deadline': FakeLink('d', [(0.2, 'LANDING')]),
        'gone quiet (no report)': FakeLink('e', [(0.2, None)]),
        'says LANDED, but 0.5 m above its floor': FakeLink('f', [(0.2, 'LANDED')], up=0.5),
        'stopped while landing': FakeLink('g', [(0.2, 'EMERGENCY')]),
        'disarmed by its own script': FakeLink('h', [(0.3, 'DISARMED')]),
    }
    t0 = time.time()
    await asyncio.gather(*(helper._land_one(link) for link in cases.values()))
    got = {k: link.disarmed for k, link in cases.items()}
    want = {k: int('left it armed' in k or 'left armed;' in k) for k in cases}
    check('the helper disarms a drone only on the floor, if Aerostack2 did not', got == want,
          {k: f'disarmed {got[k]}x, want {want[k]}' for k in cases if got[k] != want[k]})
    check('...and gives up on the others at the deadline', time.time() - t0 < 3, f'{time.time() - t0:.1f} s')


def floor_tracking(tmp):
    """DroneLink remembers where the drone sat before it flew; a landing is compared with that."""
    link = object.__new__(h.DroneLink)
    link.name, link.info, link.info_at, link.pose, link.floor_z, link._flown = 'drone0', None, 0.0, None, None, False
    link.recorder = h.FlightRecorder('drone0', 'sim', lambda log: None, folder=tmp / 'flights')
    q = NS(x=0.0, y=0.0, z=0.0, w=1.0)

    def at(code, z, armed=True):
        link._on_info(NS(connected=True, armed=armed, status=NS(state=code)))
        link._on_pose(NS(pose=NS(position=NS(x=0.0, y=0.0, z=z), orientation=q)))
        up = link.height_above_floor()
        return None if up is None else round(up, 2)

    at(0, 0.20, armed=False)  # DISARMED, on a 0.2 m stand
    at(1, 0.21)  # armed: LANDED
    seen = [at(2, 0.5), at(3, 1.0), at(4, 0.3), at(1, 0.22), at(1, 0.7)]  # off, up, down, LANDED, "LANDED" up high
    check('the floor height is frozen from take-off to disarm', seen == [0.29, 0.79, 0.09, 0.01, 0.49], seen)
    at(0, 0.23, armed=False)
    check('...and follows the drone again once it is disarmed', round(link.floor_z, 2) == 0.23, link.floor_z)
    link.pose['at'] -= 2
    check('a stale pose says nothing', link.height_above_floor() is None, link.height_above_floor())


async def main():
    tmp = Path(tempfile.mkdtemp(prefix='flightdeck_swarm_test_'))
    procs = {}
    for name, args in (('mission_swarm.py', ['-n', 'drone0', 'drone1']),  # flies them
                       ('mission_x.py', []),  # a mission script on its default names
                       ('mission_y.py', ['-n', 'crazy07']),  # flies another drone
                       ('plot_tool.py', ['drone9'])):  # not flying anything we stop
        script = tmp / name
        script.write_text(DUMMY)
        log = tmp / f'{name}.log'
        procs[name] = (subprocess.Popen([sys.executable, str(script), str(log)] + args), log)
    for _ in range(100):
        if all(log.exists() for _, log in procs.values()):
            break
        time.sleep(0.05)

    def count(name):
        log = procs[name][1]
        return log.read_text().count('ctrl-c') if log.exists() else 0

    found = {text.split()[0] for _, text in h.find_scripts(['drone0', 'drone1'])}
    check('scripts flying drone0/drone1 found: by name, or a mission script on its defaults',
          found == {'mission_swarm.py', 'mission_x.py'}, found)

    helper = h.Helper(tmp, simulate=True)
    helper._interrupt_scripts(['drone0', 'drone1'])
    time.sleep(0.4)
    check('LAND ALL: one Ctrl+C each', count('mission_swarm.py') == 1 and count('mission_x.py') == 1,
          {n: count(n) for n in procs})
    check('...and none to scripts flying other drones, or to other tools',
          count('mission_y.py') == 0 and count('plot_tool.py') == 0, {n: count(n) for n in procs})
    helper._interrupt_scripts(['drone0', 'drone1'])
    time.sleep(0.4)
    check('LAND ALL again: no second Ctrl+C (it would be a kill switch)', count('mission_swarm.py') == 1, count('mission_swarm.py'))
    helper._interrupt_scripts(['drone0', 'drone1'], again=True)
    time.sleep(0.4)
    check('STOP ALL after it: may interrupt again (the motors are cut already)', count('mission_swarm.py') == 2, count('mission_swarm.py'))
    for p, _ in procs.values():
        p.kill()
        p.wait()

    # the simulated fleet answers STOP and Land per drone, and for all
    helper.sim_fleet = h.SimFleet(3)
    await helper.swarm_stop('drone2')
    await helper.swarm_land(None)
    states = {d['name']: d['state'] for d in helper.swarm_status()}
    check('simulated fleet: STOP one, then Land all', states == {'drone0': 'LANDING', 'drone1': 'LANDING', 'drone2': 'EMERGENCY'}, states)

    await land_then_disarm(helper)
    floor_tracking(tmp)
    swarm_config_checks()
    await swarm_flight_checks(tmp)


# ---------------------------------------------------------------- the swarm take-off (Multi mode)

def swarm_config_checks():
    import yaml
    project = Path('/home/drone/project_gazebo_ws/src/project_crazyflie_brushless')
    drones = [{'name': 'drone0', 'uri': 'radio://0/85/2M/E7E7E7E701'}, {'name': 'drone1', 'uri': 'radio://0/85/2M/E7E7E7E702'}]
    for setup, base in (('flow', 'config.yaml'), ('optitrack', 'config_optitrack.yaml')):
        path = project / 'config' / base
        if not path.exists():
            check(f'swarm config ({setup}): base config present', False, path)
            continue
        text = h.swarm_config(path.read_text(), drones, setup)
        doc = yaml.safe_load(text)
        # CW2's utils/get_drones.py: every top-level key but "/**" is a drone
        listed = [k for k in doc if k != '/**']
        check(f'swarm config ({setup}): exactly the ticked drones', listed == ['drone0', 'drone1'], listed)
        check(f'...each with its URI', doc['drone1']['platform']['ros__parameters']['uri'] == 'radio://0/85/2M/E7E7E7E702',
              doc['drone1'])
        check('...none of the base config\'s own drones', 'crazy01' not in text and 'cf_brushless' not in text
              and 'Only the Brushless' not in text, text)
        if setup == 'optitrack':
            check('...OptiTrack: mocap_pose, and each rigid body named like its drone',
                  'plugin_name: "mocap_pose"' in text and doc['drone0']['state_estimator']['ros__parameters']['rigid_body_name'] == 'drone0',
                  text)
        else:
            check('...Flow deck: no rigid bodies, the raw odometry estimator', 'rigid_body_name' not in text
                  and 'raw_odometry' in text, text)
    ok = [{'name': 'drone0', 'uri': 'radio://0/85/2M/E7E7E7E701'}]
    bad = {
        'a bad namespace': ([{'name': '2drone', 'uri': ok[0]['uri']}], 0.5, 'flow'),
        'a bad URI': ([{'name': 'drone0', 'uri': 'radio://0/200/2M/E7E7E7E701'}], 0.5, 'flow'),
        'a drone twice': (ok + [{'name': 'drone1', 'uri': ok[0]['uri'].lower()}], 0.5, 'flow'),
        'too many drones': ([{'name': f'd{i}', 'uri': f'radio://0/85/2M/E7E7E7E7{i:02d}'} for i in range(9)], 0.5, 'flow'),
        'a height not offered': (ok, 0.3, 'flow'),
        'an unknown setup': (ok, 0.5, 'lighthouse'),
    }
    refused = {k: h.swarm_request_problem(*v) for k, v in bad.items()}
    check('swarm take-off requests: every malformed one refused, saying why', all(refused.values()), refused)
    check('...and a good one accepted', h.swarm_request_problem(ok, 0.5, 'optitrack') is None)


async def wait_for(helper, cond, seconds, what):
    end = time.time() + seconds
    while time.time() < end:
        helper.status()  # as the status pump does: it also feeds the simulated flight's recorders
        for rec in helper.recorders():
            rec.tick()
        if cond():
            return True
        await asyncio.sleep(0.1)
    check(f'(timed out: {what})', False, [(d['name'], d['state']) for d in helper.swarm_status()])
    return False


async def swarm_flight_checks(tmp):
    names = ['drone0', 'drone1', 'drone2', 'drone3']
    drones = [{'name': n, 'uri': f'radio://0/85/2M/E7E7E7E70{i + 1}'} for i, n in enumerate(names)]
    flights = tmp / 'swarm_flights'
    helper = h.Helper(tmp, simulate=True, flights_dir=flights)
    saved = []
    helper._flight_saved = lambda f: saved.append(f['drone'])
    states = lambda: {d['name']: d['state'] for d in helper.swarm_status()}  # noqa: E731
    err = await helper.swarm_takeoff(drones, 0.5, 'optitrack')
    check('simulated swarm take-off accepted', err is None, err)
    check('...a second one refused while it flies', bool(await helper.swarm_takeoff(drones, 0.5, 'optitrack')))
    await wait_for(helper, lambda: list(states().values()) == ['FLYING'] * 4, 15, 'all four flying')
    st = helper.status()
    check('all four climbed and hover; the helper says it is its own swarm flight',
          st['swarmFlight'] and st['swarmFlight']['names'] == names and st['radioFree'] is False
          and all(abs(d['pose']['z'] - 0.5) < 0.01 for d in st['swarm']), st['swarmFlight'])
    await helper.swarm_land('drone2')  # Land on one card: only that one
    await wait_for(helper, lambda: states()['drone2'] == 'DISARMED', 10, 'drone2 landed')
    check('Land on one drone: it lands and disarms, the other three keep hovering',
          [states()[n] for n in names] == ['FLYING', 'FLYING', 'DISARMED', 'FLYING'], states())
    await helper.swarm_land(None)  # LAND ALL
    await wait_for(helper, lambda: helper.phase == 'idle', 20, 'back to idle')
    check('LAND ALL: the rest land, Aerostack2 stops, the radio is free',
          helper.radio_free and helper.swarm_flight is None and helper.result and helper.result['flew'], helper.result)
    await wait_for(helper, lambda: len(saved) == 4, 8, 'four recordings')
    check('every drone\'s flight recorded for the Review tab', sorted(saved) == names, saved)

    helper2 = h.Helper(tmp, simulate=True, flights_dir=tmp / 'swarm_flights2')
    await helper2.swarm_takeoff(drones[:2], 0.5, 'flow')
    await wait_for(helper2, lambda: [d['state'] for d in helper2.swarm_status()] == ['FLYING', 'FLYING'], 15, 'two flying')
    await helper2.swarm_stop(None)  # STOP ALL
    await wait_for(helper2, lambda: helper2.phase == 'idle', 15, 'idle after STOP ALL')
    check('STOP ALL: both stopped at once, the flight ends, the radio is free',
          helper2.radio_free and any('KILL SWITCH' in line for line in helper2.lines), helper2.lines[-4:])


asyncio.run(main())
print(f'{"all passed" if not failures else f"{failures} FAILED"}')
sys.exit(1 if failures else 0)
