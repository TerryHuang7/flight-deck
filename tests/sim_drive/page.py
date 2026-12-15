#!/usr/bin/env python3
"""Play the page against the real helper: take off, drive with keys, land."""
import asyncio, json, math, sys, time
import websockets

def yaw_of(p):
    return math.degrees(math.atan2(2 * (p['qw'] * p['qz'] + p['qx'] * p['qy']), 1 - 2 * (p['qy'] ** 2 + p['qz'] ** 2)))

async def main(port):
    st, lines = {}, []
    async with websockets.connect(f'ws://127.0.0.1:{port}', origin='http://127.0.0.1:8765') as ws:
        async def reader():
            async for raw in ws:
                m = json.loads(raw)
                if m['ev'] == 'status': st.update(m)
                elif m['ev'] == 'line': lines.append(m['text']); print('   ', m['text'], flush=True)
        asyncio.create_task(reader())
        async def wait(what, test, timeout):
            end = time.time() + timeout
            while time.time() < end:
                if test(): return
                await asyncio.sleep(0.05)
            raise SystemExit(f'FAIL waiting for {what}: phase {st.get("phase")}')
        async def keys(fwd=0, left=0, up=0, turn=0, secs=0.0):
            end = time.time() + secs
            while time.time() < end:
                await ws.send(json.dumps({'op': 'drive', 'fwd': fwd, 'left': left, 'up': up, 'turn': turn}))
                await asyncio.sleep(0.1)
            await ws.send(json.dumps({'op': 'drive', 'fwd': 0, 'left': 0, 'up': 0, 'turn': 0}))
        await asyncio.sleep(1)
        await ws.send(json.dumps({'op': 'takeoff', 'height': 0.5}))
        await wait('driving on', lambda: st.get('drive') is True, 120)
        await asyncio.sleep(1)
        p0 = dict(st['pose']); y0 = yaw_of(p0)
        await keys(fwd=1, secs=2.0); await asyncio.sleep(1.0)
        p1 = dict(st['pose'])
        fwd = (p1['x'] - p0['x']) * math.cos(math.radians(y0)) + (p1['y'] - p0['y']) * math.sin(math.radians(y0))
        print(f'RESULT W 2 s: {fwd:.2f} m forward (expect about 0.6)', flush=True)
        await keys(turn=1, secs=2.0); await asyncio.sleep(1.0)
        p2 = dict(st['pose'])
        print(f'RESULT Q 2 s: turned {((yaw_of(p2) - y0 + 540) % 360) - 180:+.0f} deg (expect about +90)', flush=True)
        await ws.send(json.dumps({'op': 'land'}))
        await wait('the end of the flight', lambda: st.get('phase') == 'idle' and st.get('result'), 60)
        print(f'RESULT ended: {st["result"]}, drive now {st.get("drive")}, z {st["pose"]["z"] if st.get("pose") else "-"}', flush=True)

asyncio.run(main(int(sys.argv[1])))
