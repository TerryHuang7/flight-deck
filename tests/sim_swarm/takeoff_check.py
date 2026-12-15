#!/usr/bin/env python3
"""Play the page against the real helper's swarm take-off (--swarm-sim, ROS domain 42): Take off
four drones, Land one from its card, LAND ALL, and the helper gives the radio back."""
import asyncio
import json
import sys
import time

import websockets

NAMES = ['drone0', 'drone1', 'drone2', 'drone3']
FLOOR = 0.2  # CW2's world_swarm.yaml puts them 0.2 m up
results = []


def report(name, ok, detail):
    results.append(ok)
    print(f'{"PASS" if ok else "FAIL"} {name}: {detail}', flush=True)


async def main(port):
    st = {}
    flights, errors = [], []
    async with websockets.connect(f'ws://127.0.0.1:{port}', origin='http://127.0.0.1:8765', max_size=None) as ws:
        async def reader():
            async for raw in ws:
                m = json.loads(raw)
                if m['ev'] == 'status':
                    st.update(m)
                elif m['ev'] == 'flight':
                    flights.append(m['log']['drone'])
                elif m['ev'] == 'error':
                    errors.append(m['message'])
        asyncio.create_task(reader())
        sw = lambda: {d['name']: d for d in st.get('swarm', []) if d['name'] in NAMES}  # noqa: E731

        async def wait(what, test, timeout):
            end = time.time() + timeout
            while time.time() < end:
                if test():
                    return True
                await asyncio.sleep(0.2)
            print(f'   (timed out waiting for {what}: phase {st.get("phase")} {st.get("message")!r}; '
                  f'{[(n, d["state"]) for n, d in sw().items()]}; errors {errors})', flush=True)
            return False

        await wait('the helper', lambda: 'phase' in st, 10)
        drones = [{'name': n, 'uri': f'radio://0/85/2M/E7E7E7E70{i + 1}'} for i, n in enumerate(NAMES)]
        await ws.send(json.dumps({'op': 'swarm_takeoff', 'drones': drones, 'height': 0.5, 'setup': 'optitrack'}))
        up = await wait('four drones hovering', lambda: len(sw()) == 4 and all(
            d['state'] == 'FLYING' and abs(d['pose']['z'] - FLOOR - 0.5) < 0.1 for d in sw().values()), 150)
        report('Take off: the helper started Aerostack2 for the four, and they hover at 0.5 m', up,
               [(n, d['state'], round(d['pose']['z'] - FLOOR, 2)) for n, d in sw().items()])
        report('...as its own swarm flight, the radio taken', (st.get('swarmFlight') or {}).get('names') == NAMES
               and st.get('radioFree') is False, (st.get('swarmFlight'), st.get('radioFree')))
        await ws.send(json.dumps({'op': 'swarm_land', 'ns': 'drone2'}))
        one = await wait('drone2 down', lambda: sw()['drone2']['state'] in ('LANDED', 'DISARMED'), 30)
        others = [sw()[n]['state'] for n in ('drone0', 'drone1', 'drone3')]
        report('Land on one card: drone2 lands, the other three keep hovering', one and others == ['FLYING'] * 3, others)
        await ws.send(json.dumps({'op': 'swarm_land'}))
        down = await wait('all down', lambda: all(d['state'] in ('LANDED', 'DISARMED') and abs(d['pose']['z'] - FLOOR) < 0.05
                                                  for d in sw().values()), 60)
        report('LAND ALL: every drone on the floor', down, [(n, d['state'], round(d['pose']['z'] - FLOOR, 2)) for n, d in sw().items()])
        free = await wait('the radio back', lambda: st.get('phase') == 'idle' and st.get('radioFree') is True, 60)
        report('Aerostack2 stopped by the helper, the radio free again', free, (st.get('phase'), st.get('message')))
        report('...and the flight counted as flown', bool(st.get('result', {}).get('flew')), st.get('result'))
        await wait('four recordings', lambda: len(flights) >= 4, 15)
        report('every drone\'s flight recorded', sorted(flights) == NAMES, flights)
    print(f'{sum(results)}/{len(results)} passed', flush=True)
    return all(results)

sys.exit(0 if asyncio.run(main(int(sys.argv[1]))) else 1)
