#!/usr/bin/env python3
"""Tests for dev/as2_helper.py's real flight path, with no ROS, Aerostack2 or drone.

The helper runs for real: its own process, its signal handling, the mission script
started through bash --rcfile ... -i in its own session. It runs against a stand-in
project folder:
  brushless_env.bash     the rcfile: can say NOT CW2, or be slow to start
  start_terminals.bash,
  stop_tmuxinator.bash   print and exit
  mission_autofly.py     a stand-in with the real script's Ctrl+C rules (Python's own
                         KeyboardInterrupt, as there): the first Ctrl+C lands, a second
                         one during the landing is the kill switch
Aerostack2's side (platform state, kill switch) is a fake Ros class sharing a state
file with the stand-in script.

The helper is started with Ctrl+C ignored, the way a plain `cmd &` in a script starts
it, to prove that the mission script still gets a working Ctrl+C.

usage: python3 tests/test_as2_helper.py     (about 40 s)
"""
import asyncio
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
from pathlib import Path

import websockets

ROOT = Path(__file__).resolve().parent.parent
ORIGIN = 'http://127.0.0.1:8765'

MISSION = textwrap.dedent('''\
    import json, os, signal, sys, time
    LOG, STATE = os.environ['FAKE_LOG'], os.environ['FAKE_STATE']

    def ev(text):
        with open(LOG, 'a') as f:
            f.write(text + '\\n')

    def say(text):
        print(text, flush=True)

    def state(s, armed):
        with open(STATE, 'w') as f:
            json.dump({'state': s, 'armed': armed}, f)

    def now_state():
        try:
            with open(STATE) as f:
                return json.load(f)['state']
        except (OSError, ValueError):
            return 'LANDED'

    def wait_unless_killed(seconds):  # like wait_while(): Aerostack2's EMERGENCY ends it
        end = time.time() + seconds
        while time.time() < end and now_state() != 'EMERGENCY':
            time.sleep(0.02)

    ev(f'start own_session={os.getsid(0) == os.getpid()} '
       f'ctrl_c_works={signal.getsignal(signal.SIGINT) is signal.default_int_handler}')

    def keys():  # --drive: what the helper writes to stdin
        for line in sys.stdin:
            ev('stdin ' + line.strip())

    import threading
    threading.Thread(target=keys, daemon=True).start()
    started = killed = False
    if os.environ.get('FAKE_REFUSE'):
        say('Battery: 3.85 V')
        say('NOT FLYING: ' + os.environ['FAKE_REFUSE'])
        ev('end')
        sys.exit(0)
    try:
        say('OptiTrack: "crazy01" at 75 Hz (stand-in)')
        time.sleep(0.5)  # preflight
        started = True
        state('LANDED', True)
        ev('armed')
        say('Taking off to 0.50 m!')
        state('TAKING_OFF', True)
        wait_unless_killed(0.5)
        state('FLYING', True)
        say('Hovering at 0.50 m until Ctrl+C (at most 120 s)')
        if '--drive' in sys.argv:
            say('Keyboard driving on: 0.3 m/s (stand-in)')
        end = time.time() + 30
        while time.time() < end:  # the real hold loop does not look at the state either
            time.sleep(0.05)
    except KeyboardInterrupt:
        ev('ctrl-c')
        if not started:
            say('Ctrl+C before arming: nothing to stop')
        else:
            say('Ctrl+C: stopping the move and landing. Press Ctrl+C again to cut the motors.')
            try:
                if now_state() != 'EMERGENCY':
                    state('LANDING', True)
                    wait_unless_killed(1.0)
                if now_state() != 'EMERGENCY':
                    state('LANDED', True)
                say('On the ground')
            except KeyboardInterrupt:
                ev('second ctrl-c: kill switch')
                killed = True
                state('EMERGENCY', True)
                say('KILL SWITCH: motors cut')
    finally:
        if started:
            time.sleep(0.3)  # uav.manual(), uav.disarm(): a Ctrl+C here would skip the disarm
            state('EMERGENCY' if now_state() == 'EMERGENCY' else 'DISARMED', False)
            ev('disarmed')
            say('Disarmed')
    ev('end')
''')

ENV = textwrap.dedent('''\
    echo "brushless_env.bash (stand-in)"
    if [ -n "$FAKE_NOT_CW2" ]; then
      echo "WARNING: this as2_platform_crazyflie is NOT CW2's patched one: do not fly"
    fi
    sleep "${FAKE_RC_SLEEP:-0}"
''')

RUNNER = textwrap.dedent('''\
    import asyncio, json, os, sys
    sys.path.insert(0, sys.argv[1])
    import as2_helper
    STATE, LOG = os.environ['FAKE_STATE'], os.environ['FAKE_LOG']

    class FakeRos:
        """Aerostack2 as the helper sees it: the stand-in script's state file."""
        def __init__(self, *args):
            self.pose, self.battery = None, 3.95
            self.recorders = {}  # flight review: not exercised here (tests/test_flight_recorder.py)

        def _read(self):
            try:
                with open(STATE) as f:
                    return json.load(f)
            except (OSError, ValueError):
                return {'state': 'LANDED', 'armed': False}

        def as2(self):
            st = self._read()
            return {'connected': True, 'armed': st['armed'], 'state': st['state']}

        def optitrack(self):
            return None  # cannot tell: the stand-in mission script decides

        def close(self):
            pass

        def swarm(self):
            return []  # the swarm monitor: tests/test_swarm_helper.py, tests/sim_swarm

        def kill_switch(self, repeats=50):
            with open(LOG, 'a') as f:
                f.write('KILL_SWITCH alert\\n')
            st = self._read()
            with open(STATE, 'w') as f:
                json.dump({'state': 'EMERGENCY', 'armed': st['armed']}, f)

    as2_helper.Ros = FakeRos
    if os.environ.get('FAKE_ADDRS'):  # the laptop's network, as a file the test rewrites
        as2_helper.NET_CHECK_S = 0.2
        as2_helper.local_addresses = lambda: frozenset(
            a for a in open(os.environ['FAKE_ADDRS']).read().splitlines() if a)
    sys.argv = ['as2_helper.py'] + sys.argv[2:]
    asyncio.run(as2_helper.main())
''')


def addrs_file(rig):
    """The file standing in for this laptop's network addresses (FAKE_ADDRS)."""
    return rig.dir / 'addrs.txt'


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Rig:
    """A stand-in project folder and a real helper process on it."""

    def __init__(self, tmp, name, **env):
        self.dir = Path(tmp) / name
        self.dir.mkdir()
        (self.dir / 'mission_autofly.py').write_text(MISSION)
        (self.dir / 'brushless_env.bash').write_text(ENV)
        for script in ('start_terminals.bash', 'stop_tmuxinator.bash'):
            path = self.dir / script
            path.write_text(f'#!/bin/bash\necho "{script} $* (stand-in)"\necho "{script} $*" >> "$FAKE_LOG.as2"\n')
            path.chmod(0o755)
        (self.dir / 'runner.py').write_text(RUNNER)
        self.log = self.dir / 'events.log'
        self.state = self.dir / 'state.json'
        if 'FAKE_ADDRS' in env:  # the laptop's network starts as the home Wi-Fi
            env['FAKE_ADDRS'] = str(self.dir / 'addrs.txt')
            (self.dir / 'addrs.txt').write_text('wlo1 192.168.0.104/24\n')
        self.port = free_port()
        self.out = open(self.dir / 'helper.out', 'w')
        # XDG_RUNTIME_DIR: the helper's mission log (window 3) goes here, not to the real one
        full_env = dict(os.environ, FAKE_LOG=str(self.log), FAKE_STATE=str(self.state),
                        XDG_RUNTIME_DIR=str(self.dir), **env)
        self.proc = subprocess.Popen(
            [sys.executable, str(self.dir / 'runner.py'), str(ROOT / 'dev'), '--port', str(self.port),
             '--origin', ORIGIN, '--project', str(self.dir)],
            env=full_env, stdout=self.out, stderr=subprocess.STDOUT, start_new_session=True,
            # what `cmd &` in a non-interactive script does: Ctrl+C ignored
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
        self.ws = None
        self.status = {}
        self.statuses = 0  # status messages received
        self.lines = []

    async def connect(self):
        for _ in range(100):
            try:
                self.ws = await websockets.connect(f'ws://127.0.0.1:{self.port}', origin=ORIGIN)
                break
            except OSError:
                await asyncio.sleep(0.05)
        else:
            raise AssertionError('helper did not start')
        self.reader = asyncio.create_task(self._read())

    async def _read(self):
        try:
            async for raw in self.ws:
                msg = json.loads(raw)
                if msg['ev'] == 'status':
                    self.status = msg
                    self.statuses += 1
                elif msg['ev'] == 'line':
                    self.lines.append(msg['text'])
        except websockets.ConnectionClosed:
            pass

    async def send(self, **msg):
        await self.ws.send(json.dumps(msg))

    async def wait_for(self, what, test, timeout=15):
        end = time.time() + timeout
        while time.time() < end:
            if test():
                return
            await asyncio.sleep(0.02)
        raise AssertionError(f'timed out waiting for {what}; phase {self.status.get("phase")}, '
                             f'lines {self.lines[-6:]}, events {self.events()}')

    async def wait_line(self, text, timeout=15):
        await self.wait_for(f'line "{text}"', lambda: any(text in t for t in self.lines), timeout)

    def flight_over(self):
        """The helper has stopped Aerostack2 after a flight and gone idle (from its own log)."""
        out = (self.dir / 'helper.out').read_text()
        i = out.rfind('[as2_helper] stopping:')
        return i >= 0 and '[as2_helper] idle:' in out[i:]

    async def wait_idle_after_flight(self, timeout=20):
        await self.wait_for('the end of the flight', self.flight_over, timeout)
        n = self.statuses  # a status sent after that, not one from before the take-off
        await self.wait_for('radio free', lambda: self.statuses > n + 1 and self.status.get('phase') == 'idle'
                            and self.status.get('radioFree'), 3)

    async def wait_exit(self, timeout=20):
        end = time.time() + timeout
        while self.proc.poll() is None and time.time() < end:
            await asyncio.sleep(0.05)
        assert self.proc.returncode is not None, 'helper did not exit'
        return self.proc.returncode

    def mission_log(self):
        """What the third window shows: the helper's MISSION_LOG for this flight."""
        path = self.dir / 'flight_deck_mission.log'
        return path.read_text().split('\n')[:-1] if path.exists() else []

    def events(self):
        return self.log.read_text().split('\n')[:-1] if self.log.exists() else []

    async def close(self):
        if self.ws:
            await self.ws.close()
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.out.close()


async def fly_to_hover(rig):
    await rig.connect()
    await rig.send(op='takeoff', height=0.5)
    await rig.wait_line('Hovering at 0.50 m')


def check_landed_once(ev, kill_alert=False):
    assert ev[0] == 'start own_session=True ctrl_c_works=True', ev
    assert ev.count('ctrl-c') == 1, f'the script got {ev.count("ctrl-c")} Ctrl+C: {ev}'
    assert 'second ctrl-c: kill switch' not in ev, ev
    assert 'disarmed' in ev and ev[-1] == 'end', f'the script did not end cleanly: {ev}'
    assert ('KILL_SWITCH alert' in ev) == kill_alert, ev


async def double_land(rig):
    """Land pressed three times: one Ctrl+C reaches the script, it lands and disarms."""
    await fly_to_hover(rig)
    await rig.send(op='land')
    await rig.send(op='land')
    await asyncio.sleep(0.3)
    await rig.send(op='land')
    await rig.wait_idle_after_flight()
    check_landed_once(rig.events())
    log = rig.mission_log()
    assert log[0].startswith('Flight Deck runs: python3 mission_autofly.py -n crazy01 --hold --height 0.50'), log
    assert 'Hovering at 0.50 m until Ctrl+C (at most 120 s)' in log, log
    assert log[-1].startswith('=== Flight over: flew.'), log
    assert rig.status['result']['flew'] is True, rig.status


async def land_then_page_closes(rig):
    """Land, then the tab is closed mid-landing (the helper lands on a closed page too)."""
    await fly_to_hover(rig)
    await rig.send(op='land')
    await asyncio.sleep(0.2)
    await rig.ws.close()
    await asyncio.sleep(3)
    await rig.connect()
    await rig.wait_idle_after_flight()
    check_landed_once(rig.events())


async def stop_in_hover(rig):
    """STOP: the kill switch goes out, the script gets one Ctrl+C and ends."""
    await fly_to_hover(rig)
    await rig.send(op='stop')
    await rig.wait_idle_after_flight()
    ev = rig.events()
    check_landed_once(ev, kill_alert=True)
    assert ev.index('KILL_SWITCH alert') < ev.index('ctrl-c'), ev


async def terminal_ctrl_c(rig):
    """Ctrl+C in start.sh's terminal: SIGINT to the whole process group, then start.sh's
    SIGTERM. The drone lands (one Ctrl+C, no kill switch), Aerostack2 stops, the helper exits."""
    await fly_to_hover(rig)
    os.killpg(rig.proc.pid, signal.SIGINT)
    await asyncio.sleep(0.05)
    rig.proc.terminate()
    code = await rig.wait_exit()
    assert code == 0, code
    check_landed_once(rig.events())
    as2 = Path(f'{rig.log}.as2').read_text().split('\n')
    assert as2[0] == f'start_terminals.bash --optitrack --watch={rig.dir}/flight_deck_mission.log', as2
    assert as2[1] == 'stop_tmuxinator.bash crazy01', as2
    assert '[as2_helper] stopped' in (rig.dir / 'helper.out').read_text()


async def terminal_ctrl_c_twice(rig):
    """Ctrl+C twice in the terminal: like mission_autofly.py, the second cuts the motors."""
    await fly_to_hover(rig)
    os.killpg(rig.proc.pid, signal.SIGINT)
    await asyncio.sleep(0.4)
    os.killpg(rig.proc.pid, signal.SIGINT)
    code = await rig.wait_exit()
    assert code == 0, code
    ev = rig.events()
    assert 'KILL_SWITCH alert' in ev and ev.count('ctrl-c') == 1 and ev[-1] == 'end', ev


async def cancel_while_bash_starts(rig):
    """Cancel while bash still reads brushless_env.bash: the Ctrl+C is not lost, nothing arms."""
    await rig.connect()
    await rig.send(op='takeoff', height=0.5)
    await rig.wait_line('brushless_env.bash (stand-in)')
    await rig.send(op='land')
    await rig.wait_idle_after_flight()
    await asyncio.sleep(1.5)  # long enough for a script that missed the Ctrl+C to arm
    assert 'armed' not in rig.events(), rig.events()


async def not_cw2(rig):
    """brushless_env.bash says NOT CW2: the script never starts."""
    await rig.connect()
    await rig.send(op='takeoff', height=0.5)
    await rig.wait_idle_after_flight()
    await asyncio.sleep(1.5)
    assert rig.events() == [], rig.events()
    assert any('NOT FLYING' in t for t in rig.lines), rig.lines
    assert rig.status['result']['flew'] is False and "not CW2's patched one" in rig.status['result']['text'], rig.status
    assert rig.mission_log()[-1].startswith('=== Flight over: did not take off.'), rig.mission_log()


async def mission_refuses(rig):
    """mission_autofly.py's own "NOT FLYING: ..." (exit 0) is reported as did-not-take-off, with
    its reason, and window 3's log says so too."""
    await rig.connect()
    await rig.send(op='takeoff', height=0.5)
    await rig.wait_idle_after_flight()
    r = rig.status['result']
    assert r == {'flew': False, 'text': 'no OptiTrack data on /optitrack/rigid_bodies (stand-in)'}, r
    out = (rig.dir / 'helper.out').read_text()
    assert '[as2_helper] aborted: Did not take off: no OptiTrack data' in out and '] landed:' not in out, out[-600:]
    assert rig.mission_log()[-1].startswith('=== Flight over: did not take off. no OptiTrack data'), rig.mission_log()


async def network_change_restarts(rig):
    """Joining another network: the idle helper starts afresh (same pid) and takes the page back."""
    await rig.connect()
    await asyncio.sleep(0.6)
    addrs_file(rig).write_text('wlo1 192.168.50.242/24\n')
    await rig.wait_for('the restart', lambda: (rig.dir / 'helper.out').read_text().count('as2_helper on ws://') == 2, 10)
    out = (rig.dir / 'helper.out').read_text()
    assert 'network changed (wlo1 192.168.0.104/24 -> wlo1 192.168.50.242/24)' in out, out
    assert rig.proc.poll() is None, 'the helper exited instead of restarting'
    await rig.connect()  # the page's 4 s retry, sooner
    await rig.wait_for('a status from the new helper', lambda: rig.status.get('phase') == 'idle', 5)


async def no_restart_during_a_flight(rig):
    """A network change in the air waits: the restart comes after the landing, never during it."""
    await fly_to_hover(rig)
    addrs_file(rig).write_text('wlo1 192.168.50.242/24\n')
    await asyncio.sleep(1.5)
    assert 'network changed' not in (rig.dir / 'helper.out').read_text(), 'restarted during a flight'
    await rig.send(op='land')
    await rig.wait_for('the restart after the flight',
                       lambda: (rig.dir / 'helper.out').read_text().count('as2_helper on ws://') == 2, 20)
    check_landed_once(rig.events())
    out = (rig.dir / 'helper.out').read_text()
    assert out.index('[as2_helper] idle:') < out.index('network changed'), out[-800:]


async def keys_reach_the_script(rig):
    """The page's keys go to the script's stdin only while driving is on: never malformed or
    out-of-range ones, and nothing after Land."""
    await rig.connect()
    await rig.send(op='drive', fwd=1, left=0, up=0, turn=0)  # before take-off: dropped
    await rig.send(op='takeoff', height=0.5)
    await rig.wait_line('Keyboard driving on')
    await rig.wait_for('driving in the status', lambda: rig.status.get('drive') is True, 3)
    await rig.send(op='drive', fwd=1, left=0, up=0, turn=0)
    await rig.send(op='drive', fwd=0, left=-1, up=1, turn=1)
    await rig.send(op='drive', fwd=2, left=0, up=0, turn=0)  # out of range: dropped
    await rig.send(op='drive', fwd=1)  # incomplete: dropped
    await rig.send(op='drive', fwd='x', left=0, up=0, turn=0)  # not a number: dropped
    await rig.send(op='drive', fwd=0, left=0, up=0, turn=0)
    await rig.wait_for('the keys at the script', lambda: 'stdin drive 0 0 0 0' in rig.events(), 3)
    await rig.send(op='land')
    await rig.wait_for('driving off', lambda: rig.status.get('drive') is False, 3)
    await rig.send(op='drive', fwd=1, left=0, up=0, turn=0)  # after Land: dropped
    await rig.wait_idle_after_flight()
    keys = [e for e in rig.events() if e.startswith('stdin ')]
    assert keys == ['stdin drive 1 0 0 0', 'stdin drive 0 -1 1 1', 'stdin drive 0 0 0 0'], rig.events()
    check_landed_once(rig.events())
    out = (rig.dir / 'helper.out').read_text()
    assert '[as2_helper] keys: forward' in out and '[as2_helper] keys: right, up, turn left' in out, out[-600:]


async def ctrl_c_when_idle(rig):
    """No flight: Ctrl+C just ends the helper."""
    await rig.connect()
    await asyncio.sleep(0.3)
    os.killpg(rig.proc.pid, signal.SIGINT)
    assert await rig.wait_exit(5) == 0


TESTS = [
    (double_land, {}),
    (land_then_page_closes, {}),
    (stop_in_hover, {}),
    (terminal_ctrl_c, {}),
    (terminal_ctrl_c_twice, {}),
    (cancel_while_bash_starts, {'FAKE_RC_SLEEP': '1.0'}),
    (not_cw2, {'FAKE_NOT_CW2': '1', 'FAKE_RC_SLEEP': '1.0'}),
    (mission_refuses, {'FAKE_REFUSE': 'no OptiTrack data on /optitrack/rigid_bodies (stand-in)'}),
    (keys_reach_the_script, {}),
    (network_change_restarts, {'FAKE_ADDRS': ''}),
    (no_restart_during_a_flight, {'FAKE_ADDRS': ''}),
    (ctrl_c_when_idle, {}),
]


async def main():
    failed = 0
    with tempfile.TemporaryDirectory(prefix='as2_helper_test_') as tmp:
        for test, env in TESTS:
            rig = Rig(tmp, test.__name__, **env)
            t0 = time.time()
            try:
                await test(rig)
                print(f'PASS {test.__name__} ({time.time() - t0:.1f} s)')
            except AssertionError as e:
                failed += 1
                print(f'FAIL {test.__name__}: {e}')
                print('  helper output:', (rig.dir / 'helper.out').read_text()[-1500:].replace('\n', '\n    '))
            finally:
                await rig.close()
    print(f'{len(TESTS) - failed}/{len(TESTS)} passed')
    return failed


if __name__ == '__main__':
    sys.exit(1 if asyncio.run(main()) else 0)
