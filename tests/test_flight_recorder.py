#!/usr/bin/env python3
"""Unit tests for the Aerostack2 helper's flight recorder (dev/as2_helper.py FlightRecorder):
fed synthetic Aerostack2 messages, as its ROS subscriptions would feed it. No ROS needed.

usage: python3 tests/test_flight_recorder.py
"""
import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'dev'))
import as2_helper as h  # noqa: E402

failures = 0


def check(name, ok, detail=''):
    global failures
    print(f'{"PASS" if ok else "FAIL"} {name}{"" if ok else f": {detail}"}')
    failures += not ok


def fly(rec, t0=1000.0, climb_drift=0.0, kill=False, stop_reporting=False, airborne=True):
    """A synthetic Aerostack2 flight: 2 s on the floor, arm, climb to 0.5 m, hold 5 s, land, disarm."""
    t = t0
    state = 'DISARMED'
    for _ in range(50):  # 2 s idle at 25 Hz, before the arming
        rec.on_pose(t, 2.0, -1.0, 0.0, 0.0)
        t += 0.04
    rec.on_battery(t, 4.05)
    rec.on_info(t, True, 'LANDED')  # armed
    rec.note('target', '0.50', t)
    if not airborne:
        rec.on_info(t + 0.5, False, 'DISARMED')
        rec.on_info(t + 2.0, False, 'DISARMED')
        return t + 2
    rec.on_info(t + 0.2, True, 'TAKING_OFF')
    for i in range(1, 51):  # 2 s climb
        rec.on_ref(t + 0.2 + i * 0.04, 2.0, -1.0, 0.5)
        rec.on_pose(t + 0.2 + i * 0.04, 2.0 + climb_drift * i / 50, -1.0, 0.5 * i / 50, 0.0)
    t += 2.2
    rec.on_info(t, True, 'FLYING')
    for i in range(125):  # 5 s hold, OptiTrack jitter of 1 cm; Aerostack2 reports its state all along
        rec.on_pose(t + i * 0.04, 2.0 + climb_drift + 0.01 * ((i % 3) - 1), -1.0, 0.5, 0.0)
        rec.on_ref(t + i * 0.04, 2.0, -1.0, 0.5)
        if i % 10 == 0:
            rec.on_info(t + i * 0.04, True, 'FLYING')
    t += 5
    rec.on_battery(t, 3.85)
    if kill:
        rec.on_alert(t, True)
        rec.on_info(t + 0.1, False, 'EMERGENCY')
        rec.on_info(t + 1.2, False, 'EMERGENCY')
        return t + 1.2
    if stop_reporting:
        return t
    rec.on_info(t, True, 'LANDING')
    for i in range(1, 26):
        rec.on_pose(t + i * 0.04, 2.0 + climb_drift, -1.0, 0.5 - 0.5 * i / 25, 0.0)
    t += 1.0
    rec.on_info(t, True, 'LANDED')
    rec.on_info(t + 0.5, False, 'DISARMED')
    rec.on_info(t + 1.6, False, 'DISARMED')
    return t + 1.6


folder = Path(tempfile.mkdtemp(prefix='flightdeck_recorder_test_'))
saved = []
rec = h.FlightRecorder('crazy01', 'optitrack', saved.append, folder=folder, flown_by=lambda: 'Flight Deck take-off (test)')
fly(rec)
check('a flight is saved once, on disarming', len(saved) == 1, saved)
log = saved[0] if saved else {}
files = list(folder.glob('*.json'))
check('...as a file named by its id', len(files) == 1 and files[0].stem == log.get('id'), files)
check('...that the review reads (format, version, source)', log.get('format') == 'flightdeck-log' and log.get('version') == 1
      and log.get('source') == 'aerostack2' and log.get('setup') == 'optitrack', {k: log.get(k) for k in ('format', 'version', 'source')})
kinds = [e['kind'] for e in log.get('events', [])]
check('events in order', kinds == ['takeoff', 'flying', 'landing', 'landed', 'disarmed'], kinds)
p = log.get('pose', {})
check('the time before the arming kept (2 s on the floor here)', p.get('t', [1])[0] == 0 and p['z'][0] == 0
      and next(e['t'] for e in log['events'] if e['kind'] == 'takeoff') >= 2.1, p.get('t', [])[:2])
check('the path at 25 Hz', all(round(b - a, 3) >= 0.039 for a, b in zip(p['t'], p['t'][1:])), 'too dense')
check('setpoints recorded', len(log.get('ref', {}).get('t', [])) > 100)
check('target height from "Taking off to"', log.get('target') == {'z': 0.5}, log.get('target'))
check('battery start and end', log.get('battery', {}).get('v', [None])[0] == 4.05 and log['battery']['v'][-1] == 3.85, log.get('battery'))
check('who flew it', log.get('how') == 'Flight Deck take-off (test)', log.get('how'))
check('it is JSON as written', json.loads(files[0].read_text())['id'] == log['id'])

saved.clear()
fly(rec, t0=2000.0, airborne=False)
check('armed but never off the floor: nothing saved', saved == [], saved)

saved.clear()
fly(rec, t0=3000.0, kill=True)
check('the kill switch ends it as a STOP', len(saved) == 1 and [e['kind'] for e in saved[0]['events']][-1] in ('stop', 'disarmed')
      and any(e['kind'] == 'stop' for e in saved[0]['events']), saved[0]['events'] if saved else saved)

saved.clear()
end = fly(rec, t0=4000.0, stop_reporting=True)
rec.tick(end + 1.0)
check('still reporting: nothing yet', saved == [])
rec.tick(end + 3.5)
check('Aerostack2 silent for 3 s: saved with a note', len(saved) == 1 and saved[0]['events'][-1]['kind'] == 'note', saved[0]['events'][-1:] if saved else saved)

saved.clear()
rec2 = h.FlightRecorder('crazy01', 'optitrack', saved.append, folder=folder)
t = 5000.0
for i in range(30):
    rec2.on_pose(t + i * 0.04, 0.0, 0.0, 0.0, 0.0)
rec2.on_info(t + 1.2, True, 'TAKING_OFF')
rec2.note('drive', 'Keyboard driving on: 0.3 m/s, within 1.0 m of the take-off point and 0.3 to 1.0 m high.', t + 1.3)
rec2.note('keys', 'forward', t + 1.5)
rec2.note('keys', 'none', t + 2.0)
for i in range(30):
    rec2.on_pose(t + 1.3 + i * 0.04, 0.0, 0.0, 0.5, 0.0)
rec2.on_info(t + 2.5, True, 'LANDED')
rec2.on_info(t + 2.6, False, 'DISARMED')
rec2.on_info(t + 3.7, False, 'DISARMED')
log = saved[0] if saved else {}
check('keyboard driving: the fence and the keys are in the log', log.get('fence', {}).get('half') == 1.0
      and log['fence']['zmin'] == 0.3 and [e.get('text') for e in log['events'] if e['kind'] == 'keys'] == ['forward', 'none'], log.get('fence'))
check('no script and no Flight Deck flight: says so', log.get('how') in ('Aerostack2 (script not found)',) or log.get('how', '').startswith('script: '), log.get('how'))

saved.clear()
rec3 = h.FlightRecorder('drone0', 'sim', saved.append, folder=folder)
t = 6000.0
for i in range(30):
    rec3.on_pose(t + i * 0.04, 1.0, 0.0, 0.0, 0.0)
rec3.on_info(t + 1.2, True, 'TAKING_OFF')
for i in range(25):
    rec3.on_pose(t + 1.3 + i * 0.04, 1.0, 0.0, 0.02 * i, 0.0)
rec3.on_info(t + 2.5, True, 'FLYING')
rec3.on_info(t + 4.0, True, 'LANDING')
rec3.on_info(t + 6.0, True, 'LANDED')  # landed, never disarmed (its script was interrupted)
rec3.on_info(t + 8.0, True, 'LANDED')
check('landed but still armed: not over yet after 2 s', saved == [], saved)
rec3.on_info(t + 9.1, True, 'LANDED')
check('...saved 3 s after landing, armed or not', len(saved) == 1 and saved[0]['drone'] == 'drone0'
      and 'simulator' in saved[0]['path'], saved[0]['path'] if saved else saved)
for f in folder.glob('*_drone0.json'):
    f.unlink()

listed = h.list_flights(folder)
check('saved flights listed, newest first', len(listed) == 4 and listed[0]['started'] >= listed[-1]['started'], [f['id'] for f in listed])
check('a saved flight read back by its id', h.read_flight(listed[0]['id'], folder)['id'] == listed[0]['id'])
check('no paths as ids', h.read_flight('../../etc/passwd', folder) is None and h.read_flight('a/b', folder) is None)

print(f'{"all passed" if not failures else f"{failures} FAILED"}')
sys.exit(1 if failures else 0)
