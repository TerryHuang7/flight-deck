#!/usr/bin/env python3
"""Play the page against the real helper flying a simulated swarm: the monitor, STOP one, LAND ALL."""
import asyncio
import json
import math
import sys
import time

import websockets

results = []


def report(name, ok, detail):
    results.append(ok)
    print(f'{"PASS" if ok else "FAIL"} {name}: {detail}', flush=True)


async def main(port):
    st = {}
    flights = []
    async with websockets.connect(f'ws://127.0.0.1:{port}', origin='http://127.0.0.1:8765', max_size=None) as ws:
        async def reader():
            async for raw in ws:
                m = json.loads(raw)
                if m['ev'] == 'status':
                    st.update(m)
                elif m['ev'] == 'flight':
                    flights.append(m['log'])
        asyncio.create_task(reader())
        sw = lambda: {d['name']: d for d in st.get('swarm', [])}  # noqa: E731

        async def wait(what, test, timeout):
            end = time.time() + timeout
            while time.time() < end:
                if test():
                    return True
                await asyncio.sleep(0.1)
            print(f'   (timed out waiting for {what}: {[(d["name"], d["state"]) for d in st.get("swarm", [])]})', flush=True)
            return False

        await wait('three drones reporting', lambda: len([d for d in sw().values() if d['pose']]) >= 3, 60)
        floor = {n: d['pose']['z'] for n, d in sw().items()}  # this world's drones sit 0.2 m up
        up = await wait('three drones flying', lambda: sum(d['state'] == 'FLYING' for d in sw().values()) >= 3, 120)
        report('the helper found the swarm and sees it fly', up, [(n, d['state'], d['setup']) for n, d in sw().items()])
        report('each drone\'s estimator known (simulator: one shared frame)', all(d['setup'] == 'sim' for d in sw().values()),
               {n: d['setup'] for n, d in sw().items()})
        closest = 9.0
        t_end = time.time() + 12
        while time.time() < t_end:
            ds = [d for d in sw().values() if d['state'] == 'FLYING' and d['pose']]
            for i in range(len(ds)):
                for j in range(i + 1, len(ds)):
                    a, b = ds[i]['pose'], ds[j]['pose']
                    closest = min(closest, math.dist((a['x'], a['y'], a['z']), (b['x'], b['y'], b['z'])))
            await asyncio.sleep(0.1)
        report('the near pass shows in the poses (drone1-drone2 circle 0.2 m apart at closest)', closest < 0.5, f'{closest:.2f} m')
        await ws.send(json.dumps({'op': 'swarm_stop', 'ns': 'drone2'}))
        stopped = await wait('drone2 stopped', lambda: sw().get('drone2', {}).get('state') == 'EMERGENCY', 5)
        others = [sw()[n]['state'] for n in ('drone0', 'drone1')]
        report('STOP drone2: only drone2 stopped', stopped and others == ['FLYING', 'FLYING'], others)
        await asyncio.sleep(3)
        await ws.send(json.dumps({'op': 'swarm_land'}))
        down = await wait('drone0 and drone1 landed and disarmed',
                          lambda: all(sw()[n]['state'] in ('LANDED', 'DISARMED') and not sw()[n]['armed']
                                      and sw()[n]['pose']['z'] < floor[n] + 0.05 for n in ('drone0', 'drone1')), 60)
        report('LAND ALL while the script re-sends waypoints: both landed and disarmed', down,
               [(n, sw()[n]['state'], sw()[n]['armed'], f"{sw()[n]['pose']['z'] - floor[n]:+.2f} m") for n in ('drone0', 'drone1')])
        await wait('three recorded flights', lambda: len(flights) >= 3, 15)
        report('every drone\'s flight recorded', sorted(f['drone'] for f in flights) == ['drone0', 'drone1', 'drone2'],
               [(f['drone'], [e['kind'] for e in f['events'] if e['kind'] in ('takeoff', 'stop', 'landing', 'landed')]) for f in flights])
    print(f'{sum(results)}/{len(results)} passed', flush=True)
    return all(results)


sys.exit(0 if asyncio.run(main(int(sys.argv[1]))) else 1)
