// Hardware smoke test through dev/usb_bridge.py: runs the page's real session
// code against a real Crazyradio + Crazyflie and publishes a JSON report in
// window.__hw (document.title becomes DONE or ERROR). Read-only except where a
// test step says otherwise.
//
// URL: dev/hardware.html?bridge=ws://127.0.0.1:8766&uri=radio://0/30/2M/E7E7E7E7E7

import { BridgeUsbDevice } from './bridge-device.js';

const q = new URLSearchParams(location.search);
const out = { steps: [], timings: {} };
const log = (s) => {
  out.steps.push(s);
  document.getElementById('log').textContent = out.steps.join('\n');
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function main() {
  const { DiagnosticSession } = await import('../js/session.js');
  const device = await BridgeUsbDevice.connect(q.get('bridge') ?? 'ws://127.0.0.1:8766');
  log(`dongle: ${device.productName} v${device.deviceVersionMajor}.${device.deviceVersionMinor}${device.deviceVersionSubminor}`);
  const session = new DiagnosticSession({ device, uri: q.get('uri') ?? 'radio://0/30/2M/E7E7E7E7E7' });
  const t0 = performance.now();
  let tStage = t0;
  session.addEventListener('status', (e) => {
    const now = performance.now();
    log(`[${Math.round(now - t0)} ms] ${e.detail}`);
    out.timings[e.detail] = Math.round(now - tStage);
    tStage = now;
  });
  let lastToc = '';
  session.addEventListener('toc', (e) => {
    const { which, n, total, cached } = e.detail;
    if (n === total) {
      const s = `${which} TOC ${total} items${cached ? ' (cache)' : ''} at ${Math.round(performance.now() - t0)} ms`;
      if (s !== lastToc) log(s);
      lastToc = s;
    }
  });
  const counts = {};
  session.addEventListener('telemetry', (e) => {
    for (const k of Object.keys(e.detail)) counts[k] = (counts[k] ?? 0) + 1;
  });
  session.addEventListener('linkerror', (e) => log(`LINK ERROR: ${e.detail}`));

  await session.connect();
  out.connectMs = Math.round(performance.now() - t0);
  out.info = session.cf.info;
  out.safelink = session.link.safelink;
  out.tocs = {
    log: { count: session.cf.logToc.count, crc: session.cf.logToc.crc, maxBlocks: session.cf.logToc.maxBlocks, maxOps: session.cf.logToc.maxOps },
    param: { count: session.cf.paramToc.count, crc: session.cf.paramToc.crc },
  };
  out.missingVars = session.missingVars;
  out.decks = session.decks;
  out.selftest = session.selftest;

  for (const k of Object.keys(counts)) counts[k] = 0;
  const w0 = performance.now();
  await sleep(3000);
  const secs = (performance.now() - w0) / 1000;
  out.rates = Object.fromEntries(Object.entries(counts).map(([k, n]) => [k, +(n / secs).toFixed(1)]));
  out.latest = Object.fromEntries(session.telemetry.latest);
  out.link = { ...session.link.stats };

  out.estimator = session.stabilizer ?? null;
  out.cpuId = session.cpuId ?? null;
  out.console = session.console?.slice(0, 40) ?? null;
  if (session.tune) {
    out.tuneSample = Object.fromEntries([...session.tune].slice(0, 6).map(([n, t]) => [n, t]));
    out.tuneWithDefaults = [...session.tune.values()].filter((t) => Number.isFinite(t.def)).length;
    out.tuneCount = session.tune.size;
  }

  if (q.get('write') && session.writeParam) {
    // Write path on the real drone, with no lasting effect: same value, then
    // +0.5, then the original again, each confirmed by the drone's echo and a read.
    const name = 'pid_rate.yaw_kd';
    const orig = await session.cf.readParam(name);
    const w = { name, orig };
    w.same = await session.writeParam(name, orig);
    w.bumped = await session.writeParam(name, orig + 0.5);
    w.readBumped = await session.cf.readParam(name);
    w.restored = await session.writeParam(name, orig);
    w.readRestored = await session.cf.readParam(name);
    w.restoredOk = w.readRestored === orig;
    // Locked parameters must be refused before anything is sent.
    try {
      await session.writeParam('motorPowerSet.m1', 0);
      w.lockedRefused = false;
    } catch (e) {
      w.lockedRefused = `${e.name}: ${e.message}`;
    }
    out.write = w;
    log(`write test on ${name}: ${JSON.stringify(w)}`);
  }

  const results = await session.runAutoChecks();
  out.checks = results.map((r) => ({ id: r.id, status: r.status, summary: r.summary, details: r.details }));

  if (q.get('dump')) {
    const dump = (toc) => [...toc.byName.values()].map((e) => [e.fullName, e.ctype, e.readOnly ? 'RO' : 'RW', e.id]);
    out.logTocItems = dump(session.cf.logToc);
    out.paramTocItems = dump(session.cf.paramToc);
  }
  await session.disconnect();
  log('disconnected');
}

main().then(() => {
  window.__hw = out;
  document.title = 'DONE';
}).catch((e) => {
  out.error = `${e.name}: ${e.message}`;
  log(`ERROR ${out.error}`);
  window.__hw = out;
  document.title = 'ERROR';
});
