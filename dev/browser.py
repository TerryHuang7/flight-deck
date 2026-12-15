#!/usr/bin/env python3
"""Drive headless Firefox over WebDriver BiDi: run the test suite or script the page.

usage: python3 dev/browser.py steps.json      (or '-' to read the steps from stdin)
       python3 dev/browser.py --tests [URL]    run tests/ and print the results
                                               (default URL http://127.0.0.1:8765/tests/)
Needs: Firefox, the Python 'websockets' package, and the site served locally.

steps.json is a list of steps, run in order:
  {"size": [1440, 900]}                         viewport size (CSS px), optional "dpr"
  {"nav": "http://127.0.0.1:8765/"}             load a page and wait for 'load'
  {"wait": "<js expression>", "timeout": 30}    poll until the expression is truthy
  {"sleep": 2}
  {"eval": "<js expression>", "label": "x"}     print JSON of the (awaited) result
  {"shot": "/abs/path.png", "full": false}      screenshot (viewport, or whole document)
  {"newtab": "about:blank"}                     open and focus another tab (page under test hidden)
  {"activate": true}                            bring the page under test back to the front
  {"hover": "<css selector>"}                   move the mouse over an element

Console errors and warnings from the page are printed as they arrive.
Exit code 1 if any step fails.
"""
import asyncio
import base64
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

import websockets

# Snap Firefox can only use a profile inside its own directory.
PROFILE_BASE = os.environ.get('FLIGHTDECK_PROFILE_DIR') or (
    os.path.expanduser('~/snap/firefox/common/flightdeck_test')
    if os.path.isdir(os.path.expanduser('~/snap/firefox')) else tempfile.gettempdir())
PREFS = """
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("datareporting.policy.dataSubmissionEnabled", false);
user_pref("toolkit.telemetry.reportingpolicy.firstRun", false);
user_pref("browser.aboutwelcome.enabled", false);
user_pref("app.update.enabled", false);
"""


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Bidi:
    def __init__(self, ws):
        self.ws = ws
        self.next_id = 0
        self.pending = {}
        self.reader = asyncio.create_task(self._read())

    async def _read(self):
        try:
            async for raw in self.ws:
                msg = json.loads(raw)
                if msg.get('id') in self.pending:
                    self.pending.pop(msg['id']).set_result(msg)
                elif msg.get('method') == 'log.entryAdded':
                    e = msg['params']
                    if e.get('level') in ('error', 'warn') or e.get('type') == 'javascript':
                        print(f"  [console.{e.get('level')}] {e.get('text')}", flush=True)
        except websockets.ConnectionClosed:
            pass

    async def call(self, method, params=None, timeout=120):
        self.next_id += 1
        fut = asyncio.get_running_loop().create_future()
        self.pending[self.next_id] = fut
        await self.ws.send(json.dumps({'id': self.next_id, 'method': method, 'params': params or {}}))
        msg = await asyncio.wait_for(fut, timeout)
        if msg.get('type') == 'error':
            raise RuntimeError(f"{method}: {msg.get('error')}: {msg.get('message')}")
        return msg['result']

    async def js(self, ctx, expr, timeout=120):
        wrapped = f'(async () => {{ const v = await ({expr}); return JSON.stringify(v === undefined ? null : v); }})()'
        r = await self.call('script.evaluate', {
            'expression': wrapped, 'target': {'context': ctx},
            'awaitPromise': True, 'resultOwnership': 'none'}, timeout)
        if r['type'] == 'exception':
            d = r['exceptionDetails']
            raise RuntimeError(f"JS exception: {d.get('text')}")
        return json.loads(r['result']['value'])


async def run(steps):
    os.makedirs(PROFILE_BASE, exist_ok=True)
    profile = tempfile.mkdtemp(prefix='profile-', dir=PROFILE_BASE)
    with open(os.path.join(profile, 'user.js'), 'w') as f:
        f.write(PREFS)
    port = free_port()
    log = open(os.path.join(profile, 'firefox.log'), 'w')
    proc = subprocess.Popen(
        ['firefox', '--headless', '--no-remote', '--profile', profile,
         '--remote-debugging-port', str(port), 'about:blank'],
        stdout=log, stderr=log, start_new_session=True)
    failed = False
    try:
        ws = None
        for _ in range(150):
            try:
                ws = await websockets.connect(f'ws://127.0.0.1:{port}/session', max_size=64 * 1024 * 1024)
                break
            except OSError:
                await asyncio.sleep(0.2)
        if ws is None:
            raise RuntimeError('Firefox did not open its WebDriver BiDi port')
        b = Bidi(ws)
        await b.call('session.new', {'capabilities': {}})
        await b.call('session.subscribe', {'events': ['log.entryAdded']})
        tree = await b.call('browsingContext.getTree', {})
        ctx = tree['contexts'][0]['context']
        for step in steps:
            try:
                if 'size' in step:
                    w, h = step['size']
                    await b.call('browsingContext.setViewport', {
                        'context': ctx, 'viewport': {'width': w, 'height': h},
                        'devicePixelRatio': step.get('dpr', 1)})
                elif 'nav' in step:
                    await b.call('browsingContext.navigate', {'context': ctx, 'url': step['nav'], 'wait': 'complete'})
                elif 'wait' in step:
                    deadline = time.time() + step.get('timeout', 30)
                    while True:
                        if await b.js(ctx, step['wait']):
                            break
                        if time.time() > deadline:
                            raise RuntimeError(f"timed out waiting for: {step['wait']}")
                        await asyncio.sleep(step.get('poll', 0.25))
                elif 'sleep' in step:
                    await asyncio.sleep(step['sleep'])
                elif 'eval' in step:
                    v = await b.js(ctx, step['eval'], step.get('timeout', 120))
                    label = step.get('label', 'eval')
                    print(f'--- {label}:\n{v if isinstance(v, str) else json.dumps(v, indent=1)}', flush=True)
                elif 'newtab' in step:
                    # Open and focus another tab, so the page under test goes to the background.
                    r = await b.call('browsingContext.create', {'type': 'tab', 'background': False})
                    other = r['context']
                    await b.call('browsingContext.navigate', {'context': other, 'url': step['newtab'], 'wait': 'complete'})
                    await b.call('browsingContext.activate', {'context': other})
                elif 'hover' in step:
                    # Move the mouse to the middle of the first element matching the selector.
                    sel = json.dumps(step['hover'])
                    r = await b.js(ctx, f'(() => {{ const e = document.querySelector({sel}); if (!e) return null; const b = e.getBoundingClientRect(); return [Math.round(b.left + b.width / 2), Math.round(b.top + b.height / 2)]; }})()')
                    if r is None:
                        raise RuntimeError(f"no element for {step['hover']}")
                    await b.call('input.performActions', {'context': ctx, 'actions': [{'type': 'pointer', 'id': 'mouse', 'actions': [{'type': 'pointerMove', 'x': r[0], 'y': r[1], 'origin': 'viewport'}]}]})
                elif 'activate' in step:
                    await b.call('browsingContext.activate', {'context': ctx})
                elif 'shot' in step:
                    r = await b.call('browsingContext.captureScreenshot', {
                        'context': ctx, 'origin': 'document' if step.get('full') else 'viewport'})
                    with open(step['shot'], 'wb') as f:
                        f.write(base64.b64decode(r['data']))
                    print(f"--- screenshot {step['shot']}", flush=True)
            except Exception as e:  # report and stop at the first failing step
                print(f'STEP FAILED {json.dumps(step)[:200]}: {e}', flush=True)
                failed = True
                break
        try:
            await b.call('session.end', {}, timeout=5)
        except Exception:
            pass
        await ws.close()
    finally:
        try:
            os.killpg(proc.pid, 15)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, 9)
        log.close()
        shutil.rmtree(profile, ignore_errors=True)
    return 1 if failed else 0


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--tests':
        url = sys.argv[2] if len(sys.argv) > 2 else 'http://127.0.0.1:8765/tests/'
        steps = [{'nav': url}, {'wait': "document.title !== 'RUNNING'", 'timeout': 600},
                 {'eval': "document.getElementById('results').textContent", 'label': 'results'},
                 {'wait': "document.title.startsWith('PASS')", 'timeout': 1}]
    else:
        src = sys.argv[1] if len(sys.argv) > 1 else '-'
        steps = json.load(sys.stdin if src == '-' else open(src))
    sys.exit(asyncio.run(run(steps)))


if __name__ == '__main__':
    main()
