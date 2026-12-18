// Browser test suite: protocol primitives, safety policy, tuning model, and full
// sessions against the simulator.
// Run headless: see docs/GUIDE.md (Tests). Result lines are written into #results; the
// document title becomes "PASS n/n" or "FAIL k/n".

import {
  makeHeader, parseHeader, parseRadioUri, halfToFloat, floatToHalf, parseTocItem, encodePacket, Port,
  hoverSetpoint, decodeHoverSetpoint, crc32,
} from '../js/crtp.js';
import { Crazyradio } from '../js/crazyradio.js';
import { DiagnosticSession } from '../js/session.js';
import { SimFirmware, FakeCrazyradioDevice, SCENARIOS, mulberry32, roomDevice } from '../js/sim.js';
import { SharedRadio } from '../js/radioshare.js';
import { Crazyflie } from '../js/crazyflie.js';
import { FleetSession, memberStatus, IDENTIFY } from '../js/fleet.js';
import { as2Config, setSelected, rename, nextName, nameProblem, selectedOf, fromPrefs } from '../js/fleetstore.js';
import { SimAs2Link, swarmRequestProblem } from '../js/simhelper.js';
import { Status, THRESHOLDS, checklistResult, reportText } from '../js/diagnostics.js';
import { SETUPS } from '../js/setups.js';
import { scan, scanPlan, DEFAULT_ADDRESS } from '../js/scanner.js';
import { clearTocCache } from '../js/toc-cache.js';
import { SafetyError, paramWriteRule, assertPacketAllowed } from '../js/safety.js';
import { bounds, parseTune, exportTune, tunedNames, TUNE_FORMAT } from '../js/tuning.js';
import { FLIGHT, DRIVE, driveVelocity, FlightState, FlightError } from '../js/flight.js';
import { parseDeckOw, pinsDriven, pinConflicts, parseDeckMemory } from '../js/decks.js';
import { FlowDeckTest, LedRingTest, checkAiDeck, LEDRING_TEST_EFFECT } from '../js/decktests.js';
import { owImage } from '../js/sim.js';
import { checkDecks, checkSetup, flowDeckState, evalRangerTest } from '../js/diagnostics.js';
import { Drone3D } from '../js/ui/drone3d.js';
import { analyseFlight, checkLog, speeds, swarmGroups, LOG_FORMAT } from '../js/review.js';
import { ReviewView } from '../js/ui/review-view.js';
import { PageFlightRecorder } from '../js/flightlog.js';
import { SWARM, SwarmColors, separation, swarmMode, dronePose } from '../js/swarm.js';

const results = [];
const tests = [];
const test = (name, fn) => tests.push({ name, fn });

function assert(cond, msg) {
  if (!cond) throw new Error(msg);
}
function eq(a, b, msg) {
  if (a !== b) throw new Error(`${msg}: expected ${JSON.stringify(b)}, got ${JSON.stringify(a)}`);
}
async function rejects(promiseOrFn, cls, msg) {
  try {
    await (typeof promiseOrFn === 'function' ? promiseOrFn() : promiseOrFn);
  } catch (e) {
    if (cls && !(e instanceof cls)) throw new Error(`${msg}: threw ${e.name}: ${e.message}, expected ${cls.name}`);
    return e;
  }
  throw new Error(`${msg}: did not throw`);
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const $q = (sel) => document.querySelector(sel);
async function waitFor(cond, ms, msg) {
  const t0 = performance.now();
  while (!cond()) {
    if (performance.now() - t0 > ms) throw new Error(`timed out after ${ms} ms: ${typeof msg === 'function' ? msg() : msg}`);
    await sleep(20);
  }
}

function makeSession(scenario, devOpts = {}, sessOpts = {}) {
  const rand = mulberry32(devOpts.seed ?? 1);
  const fw = new SimFirmware(scenario, { rand });
  const dev = new FakeCrazyradioDevice(fw, { rand, ...devOpts });
  const s = new DiagnosticSession({
    device: dev, uri: sessOpts.uri ?? 'radio://0/80/2M/E7E7E7E7E7', expectedDecks: sessOpts.expectedDecks ?? [],
    setup: sessOpts.setup ?? null,
  });
  return { s, fw, dev };
}

const byId = (list, id) => list.find((r) => r.id === id);
/** Packets on `port` (and `channel` if given) that reached the simulated drone. */
const received = (dev, port, channel) => dev.received.filter((p) => {
  const h = parseHeader(p[0]);
  return h.port === port && (channel === undefined || h.channel === channel);
});

// ---------------------------------------------------------------- primitives

test('header encode/decode matches cflib layout', () => {
  eq(makeHeader(Port.SUPERVISOR, 1), 0x9d, 'supervisor ch1 header');
  eq(makeHeader(Port.PARAM, 0), 0x2c, 'param ch0 header');
  const h = parseHeader(0x5e);
  eq(h.port, 5, 'port');
  eq(h.channel, 2, 'channel');
});

test('radio URI parsing (cflib defaults)', () => {
  const u = parseRadioUri('radio://0/80/250K');
  eq(u.channel, 80, 'channel');
  eq(u.datarate, '250K', 'rate');
  eq(u.addressHex, 'E7E7E7E7E7', 'default address');
  const v = parseRadioUri('radio://0/12/2M/E7E7E7E701');
  eq(v.address[4], 0x01, 'address last byte');
  let threw = false;
  try {
    parseRadioUri('radio://0/200/2M');
  } catch {
    threw = true;
  }
  assert(threw, 'channel 200 must be rejected');
});

test('FP16 decoding and encoding round trip', () => {
  eq(halfToFloat(0x3c00), 1, '1.0');
  eq(halfToFloat(0xc000), -2, '-2.0');
  eq(halfToFloat(0x0000), 0, '0');
  for (const v of [0, 1, -2, 0.5, 1000, 65504, -(2 ** -14), 2 ** -20]) eq(halfToFloat(floatToHalf(v)), v, `round trip ${v}`);
  eq(halfToFloat(floatToHalf(0.1)), 0.0999755859375, 'nearest half to 0.1');
});

test('TOC item parsing', () => {
  const payload = Uint8Array.from([0x34, 0x12, 0x07, ...[...'pm\0vbat\0'].map((c) => c.charCodeAt(0))]);
  const it = parseTocItem(payload);
  eq(it.id, 0x1234, 'id');
  eq(it.meta, 7, 'type');
  eq(it.group, 'pm', 'group');
  eq(it.name, 'vbat', 'name');
});

test('payload over 30 bytes is rejected', () => {
  let threw = false;
  try {
    encodePacket(Port.LOGGING, 1, new Array(31).fill(0));
  } catch {
    threw = true;
  }
  assert(threw, 'must throw');
});

test('Crazyradio status byte parsing', async () => {
  const fw = new SimFirmware(SCENARIOS.brushless);
  const dev = new FakeCrazyradioDevice(fw, { channel: 2 }); // dongle default channel 2 after open()
  const r = new Crazyradio(dev);
  await r.open();
  eq(r.versionString, '0.52', 'version string like cflib');
  const ack = await r.sendPacket(Uint8Array.of(0xff));
  assert(ack.ack, 'ack expected on matching channel');
  await r.setChannel(50);
  const nack = await r.sendPacket(Uint8Array.of(0xff));
  assert(!nack.ack, 'no ack on wrong channel');
  eq(nack.retry, 3, 'retry count from status nibble');
});

// ---------------------------------------------------------------- safety policy

test('packet interlock: reads, logs, versions, param writes, and only the four flight packets', async () => {
  const refusedAlways = [
    [Port.COMMANDER, 0, [0, 0, 0, 0]],
    [Port.COMMANDER_GENERIC, 0, [7]], // position setpoint
    [Port.COMMANDER_GENERIC, 0, [1, ...new Array(16).fill(0)]], // world velocity setpoint
    [Port.COMMANDER_GENERIC, 1, [0, 0, 0]], // meta: notify setpoints stop
    [Port.SETPOINT_HL, 0, [7]], // high-level take-off
    [Port.LOCALIZATION, 1, [4]], // emergency-stop watchdog: would lock the drone on any later silence
    [Port.LOCALIZATION, 1, [8, ...new Array(28).fill(0)]], // external pose
    [Port.LOCALIZATION, 2, [0]],
    [Port.MEM, 2, [0]], // memory write: the EEPROM holds the radio settings
    [Port.MEM, 1, [3, 0, 0, 0, 0, 25]], // read larger than one packet's worth
    [Port.SUPERVISOR, 0, [1]],
    [Port.PLATFORM, 0, [0, 1]], // continuous-wave radio test
    [Port.PLATFORM, 0, [2]], // crash recovery
    [Port.PLATFORM, 2, [0]],
    [Port.PARAM, 3, [0]], // set by name
    [Port.PARAM, 3, [3, 0, 0]], // persistent store
    [Port.PARAM, 3, [5, 0, 0]], // persistent clear
  ];
  const refusedEvenInFlight = [
    [...hoverSetpoint(0.5, { vx: 0.3 })],
    [...hoverSetpoint(0.5, { yawrate: 20 })],
    [...hoverSetpoint(1.2)],
    [...hoverSetpoint(-0.1)],
    [...hoverSetpoint(NaN)],
  ].map((p) => [Port.COMMANDER_GENERIC, 0, p]);
  // Keyboard driving: slow setpoints, and only while it hovers.
  const moves = [{ vx: 0.3 }, { vy: -0.3 }, { vx: 0.2121, vy: 0.2121 }, { yawrate: 45 }, { yawrate: -45 }].map((m) => [...hoverSetpoint(0.5, m)]);
  for (const p of moves) {
    assertPacketAllowed(Port.COMMANDER_GENERIC, 0, p, { flight: true, drive: true });
    await rejects(() => assertPacketAllowed(Port.COMMANDER_GENERIC, 0, p, { drive: true }), SafetyError, 'moving without a flight');
  }
  for (const p of [hoverSetpoint(0.5, { vx: 0.4 }), hoverSetpoint(0.5, { vx: 0.3, vy: 0.3 }), hoverSetpoint(0.5, { yawrate: 60 }),
    hoverSetpoint(0.1, { vx: 0.1 }), hoverSetpoint(1.1, { vx: 0.1 }), hoverSetpoint(0.5, { vx: NaN }), hoverSetpoint(0.5, { yawrate: NaN })]) {
    await rejects(() => assertPacketAllowed(Port.COMMANDER_GENERIC, 0, [...p], { flight: true, drive: true }), SafetyError, `refused while driving: ${[...p]}`);
  }
  const onlyInFlight = [[Port.PLATFORM, 0, [1, 1]], [Port.COMMANDER_GENERIC, 0, [...hoverSetpoint(0.5)]],
    [Port.COMMANDER_GENERIC, 0, [...hoverSetpoint(1.0)]]];
  for (const [port, ch, payload] of [...refusedAlways, ...refusedEvenInFlight]) {
    for (const flight of [false, true]) {
      await rejects(() => assertPacketAllowed(port, ch, payload, { flight }), SafetyError, `port ${port} ch ${ch} cmd ${payload[0]} flight ${flight}`);
    }
  }
  for (const [port, ch, payload] of onlyInFlight) {
    await rejects(() => assertPacketAllowed(port, ch, payload), SafetyError, `port ${port} ch ${ch} without a flight`);
    assertPacketAllowed(port, ch, payload, { flight: true });
  }
  for (const [port, ch, payload] of [[Port.PARAM, 0, [3]], [Port.PARAM, 1, [0, 0]], [Port.PARAM, 3, [6, 0, 0]],
    [Port.PARAM, 3, [8, 0, 0]], [Port.LOGGING, 1, [5]], [Port.PLATFORM, 1, [0]],
    [Port.LOCALIZATION, 1, [3]], [Port.PLATFORM, 0, [1, 0]], [Port.COMMANDER_GENERIC, 0, [0]],
    [Port.MEM, 0, [1]], [Port.MEM, 0, [2, 3]], [Port.MEM, 1, [3, 0, 0, 0, 0, 24]]]) {
    assertPacketAllowed(port, ch, payload); // emergency stop, disarm and the stop setpoint: always
  }
  // Byte-exact with cflib: struct.pack('<Bffff', 5, 0, 0, 0, 0.5)
  eq([...hoverSetpoint(0.5)].map((b) => b.toString(16).padStart(2, '0')).join(''), '050000000000000000000000000000003f', 'hover bytes');
  eq(decodeHoverSetpoint(hoverSetpoint(0.7)).z, Math.fround(0.7), 'hover round trip');
});

test('param write policy: locked, read-only, tunable and instructor-only', () => {
  const el = (fullName, readOnly = false) => ({ fullName, readOnly });
  for (const n of ['motorPowerSet.enable', 'motorPowerSet.m1', 'health.startPropTest', 'health.propTestPWMRatio',
    'powerDist.idleThrust', 'supervisor.tmblChckEn', 'stabilizer.stop', 'pm.lowVoltage', 'system.taskDump']) {
    const r = paramWriteRule(el(n), { instructor: true });
    assert(!r.ok && r.locked, `${n} must stay locked even in instructor mode`);
  }
  assert(!paramWriteRule(el('system.selftestPassed', true), { instructor: true }).ok, 'read-only refused');
  assert(paramWriteRule(el('pid_rate.roll_kp')).ok, 'rate gain tunable');
  assert(paramWriteRule(el('velCtlPid.vxKp')).ok, 'velocity gain tunable');
  assert(!paramWriteRule(el('stabilizer.controller')).ok, 'other params need instructor mode');
  assert(paramWriteRule(el('stabilizer.controller'), { instructor: true }).ok, 'instructor may write stabilizer.controller');
  assert(paramWriteRule(el('ring.effect')).ok && paramWriteRule(el('kalman.resetEstimation')).ok, 'the deck tests\' harmless settings are open');
  assert(!paramWriteRule(el('stabilizer.controller')).ok, 'controller choice is instructor-only');
});

// ---------------------------------------------------------------- tuning model

test('tuning bounds follow the firmware default', () => {
  const ref = (n) => ({ 'pid_rate.roll_kp': 200, 'pid_rate.roll_kd': 0, 'posCtlPid.thrustBase': 30000 }[n]);
  const kp = bounds('pid_rate.roll_kp', ref);
  eq(kp.min, 0, 'kp min');
  eq(kp.max, 600, 'kp max = 3x default');
  const kd = bounds('pid_rate.roll_kd', ref);
  eq(kd.max, 200, 'zero-default D term capped at the axis P default');
  const tb = bounds('posCtlPid.thrustBase', ref);
  eq(tb.min, 22500, 'thrust base -25%');
  eq(tb.max, 37500, 'thrust base +25%');
  eq(bounds('pid_attitude.attFiltEn', ref).toggle, true, 'filter enable is a toggle');
  eq(bounds('nope.nope', ref), null, 'unknown name');
});

test('tune files: export, import and rejection of foreign keys', () => {
  const text = exportTune([['pid_rate.roll_kp', 210], ['velCtlPid.vxKp', 22]], { deviceType: 'X' });
  const back = parseTune(text);
  eq(back.problems.length, 0, 'clean round trip');
  eq(back.params.length, 2, 'two params');
  const bad = parseTune(JSON.stringify({ format: TUNE_FORMAT, params: { 'motorPowerSet.m1': 30000, 'pid_rate.roll_kp': 'x', 'pid_rate.roll_ki': 410 } }));
  eq(bad.params.length, 1, 'only the valid tuning entry survives');
  eq(bad.params[0][0], 'pid_rate.roll_ki', 'valid entry');
  eq(bad.problems.length, 2, 'two problems reported');
  eq(parseTune('{').params.length, 0, 'invalid JSON');
  eq(parseTune('{"format":"other","params":{}}').problems.length, 1, 'wrong format');
  assert(tunedNames().every((n) => paramWriteRule({ fullName: n, readOnly: false }).ok), 'every tuned name is writable by policy');
});

// ---------------------------------------------------------------- sessions

test('brushless: clean link, full diagnosis passes', async () => {
  clearTocCache();
  const { s, fw } = makeSession(SCENARIOS.brushless, {}, { expectedDecks: ['bcFlow2', 'bcMultiranger'] });
  await s.connect();
  assert(s.link.safelink, 'safelink negotiated');
  eq(s.cf.info.deviceType, 'Crazyflie 2.1 Brushless', 'device type');
  eq(s.cf.logToc.count, fw.logToc.length, 'log TOC size');
  eq(s.cf.paramToc.count, fw.paramToc.length, 'param TOC size');
  for (const el of fw.logToc) {
    const got = s.cf.logToc.byName.get(`${el.group}.${el.name}`);
    assert(got && got.id === el.id && got.ctype === el.ctype, `log TOC entry ${el.group}.${el.name}`);
  }
  eq(s.missingVars.length, 0, `all log vars present (missing: ${s.missingVars})`);
  eq(s.stabilizer.estimator, 2, 'estimator read');
  assert(/^[0-9A-F]{8}-[0-9A-F]{8}-[0-9A-F]{8}$/.test(s.cpuId), `cpu id ${s.cpuId}`);
  const res = await s.runAutoChecks();
  for (const id of ['link', 'firmware', 'battery', 'supervisor', 'decks', 'imu', 'tuning']) {
    eq(byId(res, id).status, Status.PASS, `check ${id} (${byId(res, id).summary})`);
  }
  eq(byId(res, 'motors').status, Status.NA, 'motors never tested');
  assert(byId(res, 'supervisor').details.some(([, v]) => v.includes('explicit arm request')), 'brushless arming note');
  assert(s.console.some((l) => l.includes('is up and running')), 'console text arrived');
  await s.disconnect();
});

test('TOC cache hit on second connect', async () => {
  const { s } = makeSession(SCENARIOS.brushless);
  const cachedFlags = [];
  s.addEventListener('toc', (e) => cachedFlags.push(e.detail.cached));
  await s.connect();
  assert(cachedFlags.length >= 2 && cachedFlags.every(Boolean), 'both TOCs served from cache');
  await s.disconnect();
});

test('lossy link (15% uplink loss, 15% ACK loss) still yields exact TOC', async () => {
  clearTocCache();
  const { s, fw, dev } = makeSession(SCENARIOS.brushless, { lossRate: 0.15, ackLossRate: 0.15, seed: 7 });
  await s.connect();
  eq(s.cf.logToc.count, fw.logToc.length, 'log TOC size');
  for (const el of fw.paramToc) {
    const got = s.cf.paramToc.byName.get(`${el.group}.${el.name}`);
    assert(got && got.id === el.id, `param TOC entry ${el.group}.${el.name}`);
  }
  assert(dev.duplicatesDropped > 0, 'safelink dropped duplicates caused by ACK loss');
  eq(s.decks.find((d) => d.name === 'bcFlow2').value, 1, 'deck param read over lossy link');
  await sleep(600);
  assert(s.telemetry.has('pm.vbat') && s.telemetry.has('acc.z'), 'telemetry flowing');
  await s.disconnect();
});

test('no safelink (old firmware path) still connects and logs', async () => {
  clearTocCache();
  const { s } = makeSession(SCENARIOS.brushed, { supportSafelink: false, lossRate: 0.05, seed: 3 });
  await s.connect();
  assert(!s.link.safelink, 'safelink off');
  await sleep(500);
  assert(s.telemetry.has('pm.vbat'), 'telemetry flowing');
  const res = await s.runAutoChecks();
  eq(byId(res, 'battery').status, Status.PASS, 'battery');
  assert(byId(res, 'supervisor').details.some(([, v]) => v.includes('auto-arm')), 'brushed auto-arm note');
  await s.disconnect();
});

test('faulty drone: failures are detected and explained', async () => {
  clearTocCache();
  const { s } = makeSession(SCENARIOS.faulty, {}, { expectedDecks: ['bcFlow2', 'bcMultiranger'] });
  await s.connect();
  const res = await s.runAutoChecks();
  eq(byId(res, 'battery').status, Status.FAIL, 'battery 3.52 V');
  eq(byId(res, 'supervisor').status, Status.FAIL, 'tumbled + deck fault');
  assert(byId(res, 'supervisor').summary.includes('deck fault'), 'deck fault named');
  eq(byId(res, 'decks').status, Status.FAIL, 'expected flow deck missing');
  eq(byId(res, 'firmware').status, Status.FAIL, 'self-test failed');
  assert(byId(res, 'firmware').details.some(([k]) => k === 'Console'), 'console problem surfaced');
  eq(byId(res, 'imu').status, Status.FAIL, 'gyro bias 14 deg/s');
  assert(!byId(res, 'baro'), 'no barometer check any more');
  assert(byId(res, 'decks').summary.includes('memory unreadable'), `damaged deck memory named (${byId(res, 'decks').summary})`);
  eq(byId(res, 'tuning').status, Status.WARN, 'changed gain flagged');
  assert(byId(res, 'tuning').details.some(([k, v]) => k === 'pid_rate.roll_kp' && v.includes('default 200')), 'changed gain named with default');
  await s.disconnect();
});

test('wrong channel gives an actionable error', async () => {
  const { s } = makeSession(SCENARIOS.brushless, { channel: 80 }, { uri: 'radio://0/81/2M' });
  let msg = '';
  try {
    await s.connect();
  } catch (e) {
    msg = e.message;
  }
  assert(msg.includes('No answer from a Crazyflie'), `error message: ${msg}`);
  await s.disconnect();
});

test('tuning: defaults read, write confirmed by the drone, lossy link', async () => {
  clearTocCache();
  const { s, fw } = makeSession(SCENARIOS.brushless, { lossRate: 0.1, ackLossRate: 0.1, seed: 11 });
  await s.connect();
  const t = s.tune.get('pid_rate.roll_kp');
  eq(t.def, 200, 'default from firmware');
  eq(t.value, 200, 'current value');
  eq(s.tune.get('posCtlPid.thrustBase').def, 30000, 'u16 default');
  const v = await s.writeParam('pid_rate.roll_kp', 215.5);
  eq(v, 215.5, 'confirmed value');
  eq(fw.paramToc.find((e) => e.group === 'pid_rate' && e.name === 'roll_kp').value, 215.5, 'value in the drone');
  eq(s.tune.get('pid_rate.roll_kp').value, 215.5, 'session tune map updated');
  eq(await s.cf.readParam('pid_rate.roll_kp'), 215.5, 'read back');
  await s.writeParam('posCtlPid.thrustBase', 31000);
  eq(fw.paramToc.find((e) => e.name === 'thrustBase').value, 31000, 'u16 write');
  const res = await s.runAutoChecks();
  eq(byId(res, 'tuning').status, Status.WARN, 'changed gains reported');
  await s.writeParam('pid_rate.roll_kp', 200);
  await s.writeParam('posCtlPid.thrustBase', 30000);
  await s.disconnect();
});

test('tuning: locked and out-of-range writes never reach the drone', async () => {
  const { s, fw, dev } = makeSession(SCENARIOS.brushless);
  await s.connect();
  const before = received(dev, Port.PARAM, 2).length;
  await rejects(s.writeParam('motorPowerSet.m1', 30000), SafetyError, 'motorPowerSet.m1');
  await rejects(s.writeParam('motorPowerSet.enable', 1), SafetyError, 'motorPowerSet.enable');
  await rejects(s.writeParam('health.startPropTest', 1), SafetyError, 'health.startPropTest');
  await rejects(s.writeParam('stabilizer.stop', 1), SafetyError, 'stabilizer.stop');
  await rejects(s.writeParam('stabilizer.controller', 1), SafetyError, 'stabilizer.controller without instructor mode');
  await rejects(s.writeParam('system.selftestPassed', 1), SafetyError, 'read-only');
  await rejects(s.writeParam('posCtlPid.thrustBase', 70000), SafetyError, 'u16 overflow');
  await rejects(s.writeParam('pid_attitude.attFiltEn', 1.5), SafetyError, 'non-integer int8');
  eq(received(dev, Port.PARAM, 2).length, before, 'no write packet reached the drone');
  eq(fw.writes.length, 0, 'drone unchanged');
  // Raw sends are checked too, below the session API.
  const m1 = s.cf.paramElement('motorPowerSet.m1');
  await rejects(() => s.cf.send(Port.PARAM, 2, [m1.id & 0xff, m1.id >> 8, 0x30, 0x75]), SafetyError, 'raw write of a locked param');
  await rejects(() => s.cf.send(Port.COMMANDER, 0, new Array(14).fill(0)), SafetyError, 'raw setpoint');
  await rejects(() => s.cf.send(Port.PLATFORM, 0, [1, 1]), SafetyError, 'raw arming request');
  await sleep(100);
  for (const port of [Port.COMMANDER, Port.COMMANDER_GENERIC, Port.SETPOINT_HL, Port.LOCALIZATION]) {
    eq(received(dev, port).length, 0, `nothing on port ${port}`);
  }
  eq(received(dev, Port.MEM, 2).length, 0, 'no memory write (reading the decks\' memories is fine)');
  eq(received(dev, Port.PLATFORM, 0).length, 0, 'no platform command');
  s.setInstructorMode(true);
  eq(await s.writeParam('stabilizer.controller', 1), 1, 'instructor mode writes stabilizer.controller');
  await rejects(s.writeParam('motorPowerSet.m1', 30000), SafetyError, 'still locked in instructor mode');
  await s.disconnect();
});

test('tuning: no writes while the drone reports flying', async () => {
  const { s } = makeSession({ ...SCENARIOS.brushless, supervisorInfo: 0x001b });
  await s.connect();
  await sleep(300);
  await rejects(s.writeParam('pid_rate.roll_kp', 210), Error, 'write while flying');
  await s.disconnect();
});

test('defaults on CRTP protocol < 11 use the v1 reply', async () => {
  clearTocCache();
  const { s } = makeSession({ ...SCENARIOS.brushed, protocol: 8 });
  await s.connect();
  eq(s.tune.get('pid_rate.roll_kp').def, 250, 'v1 default float');
  eq(s.tune.get('pid_attitude.attFiltEn').def, 0, 'v1 default int8');
  await s.disconnect();
});

test('firmware without default values: connect stays fast, gains check is N/A', async () => {
  clearTocCache();
  const { s } = makeSession({ ...SCENARIOS.brushed, noDefaults: true });
  const t0 = performance.now();
  await s.connect();
  const ms = performance.now() - t0;
  assert(ms < 6000, `connect took ${Math.round(ms)} ms`);
  eq(s.tune.get('pid_rate.roll_kp').def, null, 'no default');
  eq(s.reference('pid_rate.roll_kp'), 250, 'bounds fall back to the value at connect');
  const res = await s.runAutoChecks();
  eq(byId(res, 'tuning').status, Status.NA, 'gains check not applicable');
  await s.disconnect();
});

test('setups: Flow deck setup needs a Flow deck and the Kalman filter', async () => {
  const flow = makeSession(SCENARIOS.brushless, {}, { setup: SETUPS.flow, expectedDecks: SETUPS.flow.expectedDecks });
  await flow.s.connect();
  let res = await flow.s.runAutoChecks();
  eq(byId(res, 'setup').status, Status.PASS, `flow setup with a Flow deck (${byId(res, 'setup').summary})`);
  await flow.s.disconnect();
  const mocapDrone = { ...SCENARIOS.brushlessMocap };
  const noFlow = makeSession(mocapDrone, {}, { setup: SETUPS.flow, expectedDecks: SETUPS.flow.expectedDecks });
  await noFlow.s.connect();
  res = await noFlow.s.runAutoChecks();
  eq(byId(res, 'setup').status, Status.FAIL, 'flow setup without a Flow deck');
  eq(byId(res, 'decks').status, Status.FAIL, 'Flow deck expected by the setup');
  await noFlow.s.disconnect();
  const wrongEst = makeSession({ ...SCENARIOS.brushless, estimator: 1 }, {}, { setup: SETUPS.flow });
  await wrongEst.s.connect();
  res = await wrongEst.s.runAutoChecks();
  eq(byId(res, 'setup').status, Status.WARN, 'Flow deck with the complementary estimator');
  await wrongEst.s.disconnect();
});

test('setups: OptiTrack setup checks level and needs no deck', async () => {
  const ok = makeSession(SCENARIOS.brushlessMocap, {}, { setup: SETUPS.optitrack, expectedDecks: SETUPS.optitrack.expectedDecks });
  await ok.s.connect();
  let res = await ok.s.runAutoChecks();
  eq(byId(res, 'setup').status, Status.PASS, `level drone (${byId(res, 'setup').summary})`);
  eq(byId(res, 'decks').status, Status.PASS, 'no deck required');
  assert(byId(res, 'setup').details.some(([k, v]) => k === 'Rigid body' && v.includes('crazy01')), 'rigid body named');
  await ok.s.disconnect();
  const tilted = makeSession({ ...SCENARIOS.brushlessMocap, sway: false, roll: 9 }, {}, { setup: SETUPS.optitrack });
  await tilted.s.connect();
  res = await tilted.s.runAutoChecks();
  eq(byId(res, 'setup').status, Status.WARN, 'tilted 9 deg');
  await tilted.s.disconnect();
});

test('setups: checklist status and report', () => {
  const s = SETUPS.optitrack;
  eq(checklistResult(s, []).status, Status.PENDING, 'nothing ticked');
  eq(checklistResult(s, s.checklist.map(() => true)).status, Status.PASS, 'all ticked');
  const partial = checklistResult(s, [true, true]);
  eq(partial.summary, `2 of ${s.checklist.length} confirmed`, 'partial count');
  const text = reportText([partial], { date: 'd', device: 'D', firmware: 'F', uri: 'u', setup: s.title });
  assert(text.includes(`Setup: ${s.title}`), 'setup in report');
  assert(text.includes('✓: Markers fitted'), 'ticked item in report');
});

test('telemetry restarts after the drone drops its log blocks (radio activity timeout)', async () => {
  const { s, fw } = makeSession(SCENARIOS.brushless);
  await s.connect();
  await sleep(300);
  assert(!s.telemetryStale(500), 'telemetry flowing');
  fw.blocks.clear(); // what firmware log.c does after 1 s without a radio packet
  await sleep(800);
  assert(s.telemetryStale(500), 'stale once the drone stopped');
  eq(await s.restartTelemetry(), true, 'restart ran');
  await sleep(300);
  assert(!s.telemetryStale(500), 'telemetry flowing again');
  eq(s.missingVars.length, 0, 'same variables after restart');
  await s.disconnect();
});

test('idle radio link keeps polling continuously (no timer pauses that a browser can hold back)', async () => {
  const { s } = makeSession(SCENARIOS.brushless);
  await s.connect();
  await s.cf.stopAllLogging(); // idle link: nothing to receive
  await sleep(100);
  const l0 = s.link.stats.loops;
  await sleep(400);
  const perSecond = (s.link.stats.loops - l0) / 0.4;
  // With cflib's 10 ms idle pause this would be about 90/s.
  assert(perSecond > 500, `idle polling rate ${Math.round(perSecond)}/s`);
  assert(performance.now() - s.link.stats.lastTransferAt < 100, 'transfers are recent');
  await s.disconnect();
});

test('scan plan: default address first, course address conventions, extra address', () => {
  const plan = scanPlan();
  eq(plan[0].address, DEFAULT_ADDRESS, 'default address first');
  eq(plan[0].rate, '2M', '2M first');
  eq(plan[0].channels.length, 126, 'all channels 0-125');
  assert(plan.some((p) => p.address === 'E7E7E7E756' && p.channels.length === 1 && p.channels[0] === 56), 'channel 56 -> ...E756');
  assert(plan.some((p) => p.address === 'E7E7E7E701' && p.channels.length === 126), 'numbered ...E701 on all channels');
  assert(plan.some((p) => p.address === DEFAULT_ADDRESS && p.rate === '250K'), '250K tried too');
  const extra = scanPlan({ address: 'E7E7E7E7A3' });
  eq(extra[0].address, 'E7E7E7E7A3', 'typed address scanned first');
});

test('scan finds every drone in range and sends nothing but null packets', async () => {
  const E7 = [0xe7, 0xe7, 0xe7, 0xe7];
  const fw = new SimFirmware(SCENARIOS.brushless);
  const dev = new FakeCrazyradioDevice(fw, {
    channel: 30, datarate: 2, address: [...E7, 0xe7],
    otherDrones: [
      { channel: 85, datarate: 2, address: [...E7, 0x02] },
      { channel: 56, datarate: 2, address: [...E7, 0x56] },
      { channel: 100, datarate: 1, address: [...E7, 0xe7] },
    ],
    unsupportedRates: [0],
  });
  const seen = [];
  const res = await scan(dev, scanPlan(), { onFound: (h) => seen.push(h.uri) });
  const uris = res.found.map((h) => h.uri).sort();
  eq(JSON.stringify(uris), JSON.stringify([
    'radio://0/100/1M/E7E7E7E7E7', 'radio://0/30/2M/E7E7E7E7E7', 'radio://0/56/2M/E7E7E7E756', 'radio://0/85/2M/E7E7E7E702',
  ]), 'all four drones');
  eq(seen.length, 4, 'reported as found');
  eq(JSON.stringify(res.skippedRates), '["250K"]', 'refused rate skipped');
  eq(dev.received.length, 0, 'no non-null packet reached a drone');
  eq(fw.writes.length, 0, 'drone unchanged');
  assert(!dev.opened, 'dongle closed after the scan');
});

test('scan stops when cancelled', async () => {
  const fw = new SimFirmware(SCENARIOS.brushless);
  const dev = new FakeCrazyradioDevice(fw, { channel: 125 });
  let n = 0;
  const res = await scan(dev, scanPlan(), { onProgress: () => { n += 1; }, isCancelled: () => n > 2 });
  assert(res.probes < 200, `stopped early after ${res.probes} probes`);
  eq(res.found.length, 0, 'drone on channel 125 not reached');
});

test('Multi-ranger hand test passes with the simulated student, times out when nothing moves', async () => {
  const { s } = makeSession(SCENARIOS.brushless);
  await s.connect();
  const t0 = performance.now();
  let ranger;
  for (let i = 0; i < 300; i++) {
    await sleep(100);
    ranger = s.evalGuided('ranger', t0);
    if (ranger.status !== Status.RUNNING) break;
  }
  eq(ranger.status, Status.PASS, `ranger (${ranger.summary})`);
  await s.disconnect();
  const still = makeSession({ ...SCENARIOS.brushless, actor: false });
  await still.s.connect();
  const t1 = performance.now();
  await sleep(600);
  // Evaluated as if the test's time were up, instead of waiting for it.
  eq(evalRangerTest(still.s.context(), t1, t1 + THRESHOLDS.rangerTimeoutMs + 1).status, Status.FAIL, 'nothing near the sensors: FAIL');
  await still.s.disconnect();
});

// ---------------------------------------------------------------- decks

test('deck memory: the firmware document\'s LED-ring example, checked the way the firmware checks it', () => {
  // deck_memory_format.md (crazyflie-firmware 2026.08) prints the LED ring's memory as
  //   eb 00 00 00 00 bc 01 44 | 00 0e 01 09 62 63 4c 65 64 52 69 6e 67 02 01 62 55
  // Its key/value checksum (0x55) is right. Its header checksum is not: the firmware
  // checks CRC32[0] of the 7 header bytes (deck_core.h DECK_INFO_HEADER_SIZE 7, crc32.c
  // standard CRC-32), which is 0xB1 for these bytes, so it would reject this header.
  const hex = (t) => t.split(' ').map((h) => parseInt(h, 16));
  const doc = Uint8Array.from([...hex('eb 00 00 00 00 bc 01 44 00 0e 01 09 62 63 4c 65 64 52 69 6e 67 02 01 62 55'), ...new Array(20).fill(0)]);
  eq(crc32(doc.subarray(8, 24)) & 0xff, 0x55, 'the document\'s key/value checksum validates');
  eq(crc32(doc.subarray(0, 7)) & 0xff, 0xb1, 'CRC32[0] of the document\'s header bytes');
  const asPrinted = parseDeckOw(doc);
  assert(!asPrinted.ok && asPrinted.problem === 'header checksum wrong', 'rejected as printed, as the firmware would');
  const fixed = Uint8Array.from(doc);
  fixed[7] = 0xb1;
  const d = parseDeckOw(fixed);
  assert(d.ok, `parses with the header checksum corrected (${d.problem})`);
  eq(d.vid, 0xbc, 'VID');
  eq(d.pid, 0x01, 'PID');
  eq(d.name, 'bcLedRing', 'board name');
  eq(d.revision, 'b', 'revision');
  eq(d.usedPins, 0, 'no pins listed');
  eq([...owImage('bcLedRing', 'b', 0).subarray(0, 25)].join(), [...fixed.subarray(0, 25)].join(), 'the simulator writes the same bytes');
  const bad = owImage('bcLedRing', 'b', 0, true);
  assert(!parseDeckOw(bad).ok && /checksum/.test(parseDeckOw(bad).problem), 'a flipped bit fails the header checksum');
});

test('deck pins: low/high drive bits decoded; two outputs on one pin conflict, an I2C line does not', () => {
  const uartRx2 = (1 << 9) | (1 << 25); // RX2 driven low and high
  const sdaPull = 1 << 2; // SDA pulled low only
  eq(pinsDriven(uartRx2).map((p) => `${p.pin} ${p.low}/${p.high}`).join(), 'RX2 (PA3) true/true', 'RX2 push-pull');
  eq(pinsDriven(sdaPull).map((p) => `${p.pin} ${p.low}/${p.high}`).join(), 'SDA (PB7) true/false', 'SDA pull-down');
  const deck = (name, usedPins) => ({ ok: true, name, usedPins });
  eq(pinConflicts([deck('a', sdaPull), deck('b', sdaPull)]).length, 0, 'shared I2C is fine');
  const c = pinConflicts([deck('bcAI', uartRx2), deck('bcTestDeck', uartRx2)]);
  eq(c.length, 1, 'two decks driving RX2');
  eq(c[0].pin, 'RX2 (PA3)', 'the pin named');
});

test('decks on the board: read from each deck\'s memory, drivers matched, AI deck processors running', async () => {
  clearTocCache();
  const { s, dev } = makeSession(SCENARIOS.brushed);
  await s.connect();
  const names = s.deckInventory.decks.map((d) => `${d.name}:${d.ok}:${d.revision}`).join(' ');
  eq(names, 'bcFlow2:true:B bcLedRing:true:b bcAI:true:A', 'decks in enumeration order');
  const ctx = s.context();
  const decks = checkDecks(ctx);
  eq(decks.status, Status.PASS, `deck check (${decks.summary})`);
  assert(decks.details.some(([k, v]) => k === 'AI deck' && /driver running/.test(v) && /RX1, RX2/.test(v)), 'AI deck row: driver and pins');
  const ai = checkAiDeck(ctx);
  eq(ai.status, Status.PASS, `AI deck (${ai.summary})`);
  assert(ai.details.some(([k, v]) => k === 'GAP8 (camera, AI)' && v === 'firmware running'), 'GAP8 running');
  eq(received(dev, Port.MEM, 2).length, 0, 'no memory write ever sent');
  await s.disconnect();
});

test('decks: damaged memory, no driver, pin conflict and an AI deck in its bootloader are each caught', async () => {
  const cases = [
    [{ ...SCENARIOS.brushed, owCorrupt: ['bcLedRing'] }, (r) => r.status === Status.FAIL && /LED-ring deck: memory unreadable/.test(r.summary)],
    [{ ...SCENARIOS.brushed, noDriver: ['bcAI'] }, (r) => r.status === Status.WARN && /AI deck: no driver/.test(r.summary)],
    [{ ...SCENARIOS.brushed, deckConflict: true }, (r) => r.status === Status.FAIL && /pin conflict at power-up/.test(r.summary) && /driver not started/.test(r.summary)],
    [{ ...SCENARIOS.brushed, extraDecks: ['bcTestDeck'] }, (r) => r.status === Status.FAIL && /both drive RX2/.test(r.summary)],
  ];
  for (const [scenario, ok] of cases) {
    clearTocCache();
    const { s } = makeSession(scenario);
    await s.connect();
    await waitFor(() => s.console.some((l) => l.startsWith('SUPERVISOR')), 2000, 'boot console');
    const r = checkDecks(s.context());
    assert(ok(r), `${JSON.stringify(Object.keys(scenario).filter((k) => !(k in SCENARIOS.brushed)))}: got ${r.status} "${r.summary}"`);
    await s.disconnect();
  }
  clearTocCache();
  const { s } = makeSession({ ...SCENARIOS.brushed, aiBootloader: 'gap8' });
  await s.connect();
  const ai = checkAiDeck(s.context());
  assert(ai.status === Status.FAIL && /GAP8/.test(ai.summary), `AI deck GAP8 in bootloader: ${ai.summary}`);
  await s.disconnect();
});

test('Flow deck: missing, no contact, broken camera, broken laser and a blocked start are told apart', async () => {
  const B = SCENARIOS.brushless;
  const cases = [
    // [scenario, code, setup summary, what the deck card must say, blocks take-off]
    [B, 'ok', /both sensors started/, /on the board/],
    [{ ...B, owSilent: ['bcFlow2'] }, 'absent', /No Flow deck detected: no signal/, /missing: Flow deck v2/],
    [{ ...B, owCorrupt: ['bcFlow2'] }, 'unreadable', /ID chip is unreadable/, /Flow deck v2: memory unreadable/],
    [{ ...B, flowFault: 'camera' }, 'camera', /floor camera is not working \(the height sensor is\)/, /floor camera is not working/],
    [{ ...B, flowFault: 'laser' }, 'laser', /height sensor is not working \(the floor camera is\)/, /height sensor is not working/],
    [{ ...B, flowFault: 'both' }, 'dead', /neither of its sensors answers/, /neither of its sensors/],
    [{ ...B, owCorrupt: ['bcMultiranger'] }, 'blocked', /started no decks because the Multi-ranger deck has an unreadable ID chip/, /Multi-ranger deck: memory unreadable/],
    [{ ...B, noDriver: ['bcFlow2'] }, 'nodriver', /no driver for it/, /no driver in this firmware/],
  ];
  for (const [scenario, code, setupText, deckText] of cases) {
    clearTocCache();
    const { s, dev } = await flightSession({ ...scenario, sway: false }, 'flow');
    const ctx = s.context();
    const state = flowDeckState(s);
    eq(state.code, code, `state (${state.summary})`);
    const setup = checkSetup(ctx);
    eq(setup.status, code === 'ok' ? Status.PASS : Status.FAIL, `${code}: setup check (${setup.summary})`);
    assert(setupText.test(setup.summary), `${code}: setup says "${setup.summary}"`);
    assert(['Deck ID chip', 'Height sensor (laser)', 'Floor camera'].every((k) => setup.details.some(([d]) => d === k)), `${code}: a row per part`);
    eq(setup.details.some(([d]) => d === 'What to do'), code !== 'ok', `${code}: says what to do`);
    const decks = checkDecks(ctx);
    assert(deckText.test(decks.summary), `${code}: deck check says "${decks.summary}"`);
    const why = s.flight.blockers();
    eq(why.some((b) => b.startsWith(state.summary)), code !== 'ok', `${code}: take-off ${why.join(' | ') || 'allowed'}`);
    if (code !== 'ok') {
      await rejects(s.flight.takeOff(0.5), FlightError, `${code}: take-off refused`);
      eq(received(dev, Port.PLATFORM, 0).length, 0, `${code}: nothing armed`);
    }
    await s.disconnect();
  }
  clearTocCache();
});

test('Flow deck: a failed radio read is not reported as a missing deck, and a Flow deck v1 counts', () => {
  const chip = (name) => ({ ok: true, name, revision: 'B', usedPins: 0 });
  const src = (decks, inv) => ({ decks, deckInventory: { decks: inv }, console: [], setup: SETUPS.flow, expectedDecks: ['bcFlow2'], stabilizer: { estimator: 2 } });
  const unread = src([{ name: 'bcFlow2', value: 0, error: true }, { name: 'bcZRanger2', value: 1 }], [chip('bcFlow2')]);
  eq(flowDeckState(unread).code, 'unread', 'flag not read');
  eq(checkSetup(unread).status, Status.WARN, 'not read: a warning, not a failure');
  eq(checkDecks(unread).status, Status.WARN, 'deck card too');
  const noInv = { ...src([{ name: 'bcFlow2', value: 0 }], []), deckInventory: { error: 'timeout', decks: null } };
  eq(flowDeckState(noInv).code, 'unsure', 'ID chips not read: cannot tell missing from broken');
  const v1 = src([{ name: 'bcFlow', value: 1 }, { name: 'bcZRanger', value: 1 }, { name: 'bcFlow2', value: 0 }], [chip('bcFlow')]);
  eq(flowDeckState(v1).code, 'ok', 'v1 works');
  eq(checkDecks(v1).status, Status.PASS, `v1 is not "missing v2" (${checkDecks(v1).summary})`);
  const far = { ...src([{ name: 'bcFlow2', value: 1 }, { name: 'bcZRanger2', value: 1 }], [chip('bcFlow2')]), telemetry: { get: (n) => (n === 'range.zrange' ? 8190 : 10) } };
  eq(checkSetup(far).status, Status.WARN, 'an impossible height is flagged');
});

/** The simulated student does what the Flow deck test asks, then Measure is pressed. */

// ------------------------------------------------------------------ flight review

/**
 * A synthetic Aerostack2 flight: 2 s on the floor, a 2 s climb to 0.5 m that drifts `drift`
 * metres sideways (to the drone's right when yaw is 0: -y), 5 s holding with 1 cm jitter
 * against a setpoint at the take-off point, then a 2 s landing.
 */
function syntheticFlight({ drift = 0.06, stopAt = null } = {}) {
  const pose = { t: [], x: [], y: [], z: [], yaw: [] };
  const ref = { t: [], x: [], y: [], z: [] };
  const add = (t, x, y, z) => { pose.t.push(+t.toFixed(3)); pose.x.push(x); pose.y.push(y); pose.z.push(z); pose.yaw.push(0); };
  let t = 0;
  for (; t < 2.2; t += 0.04) add(t, 2, -1, 0);
  const tk = t;
  for (let i = 1; i <= 50; i++, t += 0.04) {
    add(t, 2, -1 - (drift * i) / 50, (0.5 * i) / 50);
    ref.t.push(+t.toFixed(3)); ref.x.push(2); ref.y.push(-1); ref.z.push(0.5);
  }
  const fly = t;
  for (let i = 0; i < 125; i++, t += 0.04) {
    add(t, 2 + 0.01 * ((i % 3) - 1), -1 - drift, 0.5);
    ref.t.push(+t.toFixed(3)); ref.x.push(2); ref.y.push(-1); ref.z.push(0.5);
    if (stopAt !== null && t >= stopAt) break;
  }
  const r3 = (v) => +v.toFixed(3); // as both recorders round
  const events = [{ t: 2.2, kind: 'armed' }, { t: r3(tk), kind: 'takeoff' }, { t: r3(fly), kind: 'flying' }];
  if (stopAt !== null) {
    events.push({ t: r3(t), kind: 'stop' });
    for (let i = 1; i <= 5; i++, t += 0.04) add(t, 2, -1 - drift, Math.max(0, 0.5 - 0.1 * i));
  } else {
    const ld = t;
    for (let i = 1; i <= 50; i++, t += 0.04) add(t, 2, -1 - drift, 0.5 - (0.5 * i) / 50);
    events.push({ t: r3(ld), kind: 'landing' }, { t: r3(t), kind: 'landed' }, { t: r3(t + 0.5), kind: 'disarmed' });
  }
  return {
    format: LOG_FORMAT, version: 1, id: 'test_crazy01', drone: 'crazy01', setup: 'optitrack', source: 'aerostack2',
    started: '2026-12-04T16:42:10', how: 'test', path: 'OptiTrack, through Aerostack2', target: { z: 0.5 },
    pose, ref, events, battery: { t: [0, t], v: [4.05, 3.85] },
  };
}

// ------------------------------------------------------------------ swarm monitor

const swarmDrone = (name, x, y, z, { state = 'FLYING', setup = 'optitrack', active = true, poseAge = 0.05 } = {}) => ({
  name, setup, active, state, armed: state !== 'DISARMED', poseAge, battery: 3.9,
  pose: { x, y, z, qx: 0, qy: 0, qz: 0, qw: 1 },
});

test('swarm: the closest pair, in the air only, with its warning level', () => {
  const s1 = separation([swarmDrone('drone0', 0, 0, 1), swarmDrone('drone1', 0.4, 0, 1), swarmDrone('drone2', 2, 0, 1)]);
  eq(`${s1.closest.a}-${s1.closest.b}`, 'drone0-drone1', 'closest pair');
  assert(Math.abs(s1.closest.d - 0.4) < 1e-9 && s1.closest.level === 'warn', `0.4 m is a warning (${JSON.stringify(s1.closest)})`);
  eq(separation([swarmDrone('a', 0, 0, 1), swarmDrone('b', 0, 0.2, 1)]).closest.level, 'danger', `under ${SWARM.dangerM} m: danger`);
  eq(separation([swarmDrone('a', 0, 0, 1), swarmDrone('b', 0, 0.8, 1)]).closest.level, 'ok', '0.8 m: fine');
  eq(separation([swarmDrone('a', 0, 0, 0, { state: 'DISARMED' }), swarmDrone('b', 0.1, 0, 0, { state: 'DISARMED' })]).closest, null,
    'parked side by side on the floor: no warning');
  eq(separation([swarmDrone('a', 0, 0, 1), swarmDrone('b', 0.1, 0, 1, { poseAge: 2 })]).closest, null, 'a stale pose is not used');
  eq(separation([swarmDrone('a', 0, 0, 1), swarmDrone('b', 0.1, 0, 1, { active: false })]).closest, null, 'a silent drone is not used');
  const d = dronePose({ pose: { x: 1, y: 2, z: 3, qx: 0, qy: 0, qz: Math.sin(Math.PI / 4), qw: Math.cos(Math.PI / 4) } });
  assert(Math.abs(d.yaw - 90) < 1e-9 && d.pos.join() === '1,2,3', `pose and yaw (${JSON.stringify(d)})`);
});

test('swarm: distances only count in a shared frame (OptiTrack or the simulator)', () => {
  const t = separation([swarmDrone('a', 0, 0, 1, { setup: 'sim' }), swarmDrone('b', 1, 0, 1)]);
  assert(t.trusted && t.reason === null, 'simulator and OptiTrack: trusted');
  const u = separation([swarmDrone('drone0', 0, 0, 1, { setup: 'flow' }), swarmDrone('drone1', 1, 0, 1, { setup: 'flow' })]);
  assert(!u.trusted && /drone0, drone1 fly on their own estimate/.test(u.reason) && /needs OptiTrack/.test(u.reason), u.reason);
  assert(!separation([swarmDrone('a', 0, 0, 1, { setup: null }), swarmDrone('b', 1, 0, 1)]).trusted, 'unknown estimator: not trusted');
});

test('swarm: when the monitor shows, and colours that never move or turn red', () => {
  eq(swarmMode(null), false, 'no helper');
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('crazy01', 0, 0, 0, { state: 'DISARMED' })] }), false, 'one drone on the floor');
  eq(swarmMode({ phase: 'preflight', swarm: [swarmDrone('crazy01', 0, 0, 1)] }), false, "Flight Deck's own flight: the single-drone view");
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('crazy01', 0, 0, 1)] }), true, 'one drone flown by a script');
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('d0', 0, 0, 0, { state: 'DISARMED' }), swarmDrone('d1', 1, 0, 0, { state: 'DISARMED' })] }), true, 'two drones');
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('d0', 0, 0, 1), swarmDrone('d1', 1, 0, 1, { active: false })] }), true,
    'one went silent in the air: still shown (lost)');
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('d0', 0, 0, 0, { state: 'DISARMED' }), swarmDrone('d1', 1, 0, 0, { state: 'DISARMED', active: false })] }),
    false, 'the other silent on the floor (its Aerostack2 stopped): one drone on the floor');
  eq(swarmMode({ phase: 'idle', swarm: [swarmDrone('d0', 0, 0, 1, { active: false }), swarmDrone('d1', 1, 0, 1, { active: false })] }), true,
    'both silent in the air: still shown');
  const c = new SwarmColors();
  eq(c.color('drone3'), c.color('drone3'), 'stable');
  eq(c.slot('drone0'), 0, 'drone0: the first slot');
  eq(c.slot('drone3'), 3, 'by the number, not by arrival');
  assert(c.color('drone0', 'light') !== c.color('drone0', 'dark'), 'its own step per theme');
  const all = Array.from({ length: 20 }, (_, i) => c.color(`drone${i}`));
  assert(!all.some((h) => ['#eb6263', '#ec4647'].includes(h)), 'never the red slot: STOP\'s colour');
});

test('swarm: Flight Deck\'s own swarm take-off shows the swarm view, even for one drone', () => {
  const one = [{ name: 'drone0', active: true, state: 'TAKING_OFF' }];
  eq(swarmMode({ phase: 'preflight', swarm: one }), false, 'one drone of a single take-off: the single view');
  eq(swarmMode({ phase: 'preflight', swarm: one, swarmFlight: { names: ['drone0'] } }), true, 'one drone of a swarm take-off: the swarm view');
  eq(swarmMode({ phase: 'starting', swarm: [], swarmFlight: { names: ['drone0', 'drone1'] } }), false, 'nothing reported yet: nothing to show');
});

test('flight review: the numbers of a synthetic Aerostack2 flight', () => {
  const a = analyseFlight(syntheticFlight());
  const near = (v, want, tol, what) => assert(Math.abs(v - want) <= tol, `${what}: ${v} (want ${want} +- ${tol})`);
  // until touchdown, 3 cm above the floor: 1.88 s into the 2 s landing
  near(a.airborneS, 2 + 5 + 1.88, 0.05, 'in the air: climb, hold, landing to touchdown');
  near(a.maxHeight, 0.5, 0.001, 'max height');
  near(a.climb.distance, 0.06, 0.005, 'sideways while climbing');
  eq(a.climb.direction, 'right', 'drift direction in the drone\'s frame (-y at yaw 0)');
  assert(a.hold && a.hold.seconds >= 3.8 && a.hold.radius <= 0.011, `held within 1 cm (${JSON.stringify(a.hold)})`);
  near(a.setpoint.mean, 0.06, 0.006, 'setpoint error: the 6 cm the climb drifted');
  near(a.touchdown, 0.25, 0.03, 'touchdown speed: 0.5 m in 2 s');
  // the climb drifts as it rises: one diagonal of hypot(0.5, 0.06), then 0.5 down; the hold's
  // 1 cm jitter falls between the 0.1 s steps
  near(a.distance, Math.hypot(0.5, 0.06) + 0.47, 0.02, 'distance: the diagonal climb, and the landing to touchdown (3 cm up)');
  eq(a.battery.end, 3.85, 'battery at the end');
  const texts = a.findings.map((f) => `${f.level}: ${f.text}`);
  assert(texts.some((t) => t.startsWith('ok: Climbed straight: 6 cm')), texts.join(' | '));
  assert(texts.some((t) => t.startsWith('ok: Held within 1 cm')), texts.join(' | '));
  assert(texts.some((t) => t.startsWith('ok: Soft landing: 0.25')), texts.join(' | '));
  assert(a.findings.length <= 5, 'at most 5 findings');
});

test('flight review: a drifting climb and a STOP are what it says first', async () => {
  const drift = analyseFlight(syntheticFlight({ drift: 0.94 }));
  eq(drift.findings[0].level, 'warn', 'the drift is the top finding');
  assert(/^Drifted 94 cm \(mostly right\) while climbing/.test(drift.findings[0].text), drift.findings[0].text);
  const stop = analyseFlight(syntheticFlight({ stopAt: 6 }));
  eq(stop.ending, 'stop', 'ended by STOP');
  eq(stop.findings[0].level, 'stop', 'STOP first');
  assert(/^STOP at 0:06, 50 cm up/.test(stop.findings[0].text), stop.findings[0].text);
  assert(Number.isNaN(stop.touchdown), 'no touchdown speed after a STOP');
  await rejects(() => checkLog({ format: 'other' }), Error, 'not a flight log');
  const sp = speeds(syntheticFlight());
  assert(sp.slice(60, 100).every((v) => Math.abs(v - 0.25) < 0.02), 'climb speed 0.25 m/s from positions');
  // a log sparser than the 0.2 s window (10 Hz, 0.101 s apart): speed from the neighbours
  const sparse = { pose: { t: [], x: [], y: [], z: [] } };
  for (let i = 0; i < 30; i++) { sparse.pose.t.push(i * 0.101); sparse.pose.x.push(i * 0.0303); sparse.pose.y.push(0); sparse.pose.z.push(0.5); }
  assert(speeds(sparse).every((v) => Math.abs(v - 0.3) < 0.001), `10 Hz: 0.3 m/s everywhere (${speeds(sparse).slice(0, 3)})`);
});

test('flight recorder: the demo route becomes a flight log with its numbers', async () => {
  const { s, fw } = await flightSession();
  const logs = [];
  const rec = new PageFlightRecorder(() => ({ drone: 'demo drone', setup: 'flow', source: 'demo', how: 'Demo flight' }), (l) => logs.push(l));
  const feed = (e) => rec.feed(e.detail, performance.now(), {
    flightState: s.flight.state, flightTarget: s.flight.target, demoPhase: fw.demoFlightPhase, demoKind: fw.demoFlightKind,
  });
  s.addEventListener('telemetry', feed);
  await sleep(600); // some floor before the flight
  assert(fw.startDemoFlight({ timeScale: 6 }), 'started');
  await waitFor(() => logs.length, 12000, () => `flight log (phase ${fw.demoFlightPhase}, recording ${rec.recording})`);
  s.removeEventListener('telemetry', feed);
  const log = logs[0];
  checkLog(log);
  eq(log.source, 'demo', 'source');
  const kinds = log.events.map((e) => e.kind).filter((k) => ['takeoff', 'flying', 'landing', 'landed'].includes(k));
  eq(kinds.join(' '), 'takeoff flying landing landed', 'events from the demo phases');
  const legs = log.events.filter((e) => e.kind === 'move').map((e) => e.text).join(', ');
  eq(legs, 'Forward 0.5 m, Up 0.2 m, Circle, Down 0.2 m, Back 0.5 m', 'the route\'s legs, in order');
  assert(log.pose.t[0] === 0 && log.events.find((e) => e.kind === 'takeoff').t > 0.3, 'floor time before the take-off kept');
  const a = analyseFlight(log);
  assert(Math.abs(a.maxHeight - 0.9) < 0.05, `top of the route 0.9 m (${a.maxHeight.toFixed(3)})`);
  // 0.7 up, 0.5 forward, 0.2 up, a 0.5 m circle (3.14 m), 0.2 down, 0.5 back, 0.7 down: 5.94 m
  assert(Math.abs(a.distance - 5.94) < 0.35, `distance flown about 5.9 m (${a.distance.toFixed(2)})`);
  assert(a.motors && a.motors.average.every((m) => m > 0), 'motor load recorded');
  eq(a.hold, null, 'never asked to hold 3 s (the route keeps moving): no "held within" at all');
  assert(log.events.some((e) => e.kind === 'move' && e.text === 'Circle'), 'the route\'s legs recorded as moves');
  assert(a.findings.some((f) => f.level === 'info' && /own estimate/.test(f.text)), 'says the path is the drone\'s estimate');
  await s.disconnect();
});

async function runFlowTest(scenario) {
  clearTocCache();
  const { s, fw } = makeSession({ ...scenario, actor: false });
  await s.connect();
  await waitFor(() => s.telemetry.has('motion.squal') && s.telemetry.has('stateEstimate.x'), 3000, 'flow telemetry');
  const t = new FlowDeckTest(s, null, 'bcFlow2');
  t.onStep = (step) => {
    if (step < 1 || step > 3) return; // 0 cancelled, 4 done
    const [x, y] = fw._hand();
    fw.moveHand(step === 1 ? [x, y, 0.35] : step === 2 ? [x + 0.5, y, 0.35] : [x, y + 0.3, 0.35], 0.4);
  };
  await t.start();
  for (let step = 1; step <= 3; step++) {
    await sleep(600); // the hand gets there
    await t.measure();
  }
  const r = t.result();
  await s.disconnect();
  return { r, fw };
}

test('Flow deck test (flow_test.py ported): passes on a working deck', async () => {
  const { r, fw } = await runFlowTest(SCENARIOS.brushless);
  eq(r.status, Status.PASS, `flow test: ${r.summary} ${r.details.map(([a, b]) => `${a} ${b}`).join(' | ')}`);
  assert(fw.writes.some(([n, v]) => n === 'kalman.resetEstimation' && v === 1), 'estimate reset first, as the script does');
  assert(r.details.some(([k]) => k === 'Camera'), 'camera medians shown');
});

test('Flow deck test: a camera that sees nothing fails, and says why', async () => {
  const { r } = await runFlowTest({ ...SCENARIOS.brushless, flowBroken: true });
  eq(r.status, Status.FAIL, 'broken flow camera');
  assert(r.details.some(([ok, text]) => ok === '✗' && /camera sees the floor/.test(text)), 'no texture seen');
  assert(r.details.some(([ok, text]) => ok === '✗' && /forward 50 cm measured as 0 cm/.test(text)), `forward not measured: ${r.details.map(([, b]) => b).join(' | ')}`);
});

test('LED ring test runs the firmware LED test, then puts the old effect back', async () => {
  clearTocCache();
  const { s, fw } = makeSession(SCENARIOS.brushed);
  await s.connect();
  const t = new LedRingTest(s, null);
  await t.start();
  eq(t.phase, 'ask', 'asks what you saw');
  const writes = fw.writes.filter(([n]) => n === 'ring.effect').map(([, v]) => v);
  eq(writes.join(), `${LEDRING_TEST_EFFECT},6`, 'test effect, then the default (6) back');
  t.answer(false);
  eq(t.result().status, Status.FAIL, 'some dark: FAIL');
  await s.disconnect();
});

// ---------------------------------------------------------------- flight

/** What the radio loop did, for failure messages: a paused page shows as a long gap. */
const linkDiag = (s) => `link error ${s.error ?? 'none'}, max gap between transfers ${Math.round(s.link.stats.maxGapMs)} ms, last transfer ${Math.round(performance.now() - s.link.stats.lastTransferAt)} ms ago, last telemetry ${Math.round(performance.now() - s.delay.lastAt)} ms ago`;

/**
 * A connected session on the simulated drone, nobody touching it. With ready, also
 * waits until Take off's checks pass (they need fresh telemetry, which a paused
 * test page can delay).
 */
async function flightSession(scenario = SCENARIOS.brushless, setupId = 'flow', { ready = setupId === 'flow' && scenario === SCENARIOS.brushless } = {}) {
  const r = makeSession(scenario, {}, { setup: SETUPS[setupId], expectedDecks: SETUPS[setupId].expectedDecks });
  r.fw.actorActive = () => false;
  await r.s.connect();
  await waitFor(() => ['supervisor.info', 'stateEstimate.z', 'stabilizer.roll', 'pm.vbat'].every((n) => r.s.telemetry.has(n)), 3000, 'telemetry');
  if (ready) await waitFor(() => !r.s.flight.blockers().length, 3000, () => `ready: ${r.s.flight.blockers().join(' | ')}; ${linkDiag(r.s)}`);
  return r;
}
const hoverPackets = (dev) => received(dev, Port.COMMANDER_GENERIC, 0)
  .map((p) => decodeHoverSetpoint(p.subarray(1))).filter(Boolean);

test('flight: take off, hover in place and land on the simulated Brushless', async () => {
  const { s, fw, dev } = await flightSession();
  eq(s.flight.blockers().join(' | '), '', 'ready to take off');
  await s.flight.takeOff(0.5);
  eq(received(dev, Port.PLATFORM, 0).filter((p) => p[1] === 1 && p[2] === 1).length, 1, 'one arm request');
  assert(fw.sup.armed && fw.sup.motors === 7000, 'armed, props idling at the Brushless idle thrust');
  await waitFor(() => s.flight.state === FlightState.HOVERING, 6000, () => `hovering (state ${s.flight.state}: ${s.flight.message}); ${linkDiag(s)}`);
  await waitFor(() => Math.abs(s.telemetry.get('stateEstimate.z') - 0.5) < 0.06, 3000, 'height estimate near 0.5 m');
  assert((s.telemetry.get('supervisor.info') >> 4) & 1, 'drone reports flying');
  await rejects(s.writeParam('pid_rate.roll_kp', 210), Error, 'no parameter writes in flight');
  const hovers = hoverPackets(dev);
  assert(hovers.length >= 40, `streamed setpoints (${hovers.length})`);
  assert(hovers.every((h) => h.vx === 0 && h.vy === 0 && h.yawrate === 0 && h.z >= 0 && h.z <= 0.5 + 1e-6), 'hover in place only');
  s.flight.land();
  await waitFor(() => s.flight.state === FlightState.IDLE, 6000, 'landed');
  await waitFor(() => !((s.telemetry.get('supervisor.info') >> 1) & 1), 3000, () => `disarmed; ${linkDiag(s)}`);
  assert(fw.sup.z < 0.05 && fw.sup.motors === 0, 'on the floor, motors off');
  const flightPackets = dev.received.map((p) => parseHeader(p[0])).filter((h) => [6, 7, 13].includes(h.port) && !(h.port === 13 && h.channel === 1));
  eq(flightPackets.filter((h) => h.port === 6).length, 0, 'no emergency stop in a normal flight');
  assert(received(dev, Port.COMMANDER_GENERIC, 0).some((p) => p.length === 2 && p[1] === 0), 'stop setpoint at touchdown');
  assert(received(dev, Port.PLATFORM, 0).some((p) => p[1] === 1 && p[2] === 0), 'disarm at the end');
  await rejects(() => s.cf.sendSetpoint(hoverSetpoint(0.5)), SafetyError, 'flight closed: hover refused');
  await s.disconnect();
});

test('flight: a brushed drone (arms itself) lands without locking, and takes off again', async () => {
  const { s, fw, dev } = await flightSession({ ...SCENARIOS.brushed, sway: false });
  await waitFor(() => !s.flight.blockers().length, 3000, () => `ready: ${s.flight.blockers().join(' | ')}`);
  for (const round of ['first', 'second']) {
    await s.flight.takeOff(0.5);
    await waitFor(() => s.flight.state === FlightState.HOVERING, 8000, () => `${round} flight hovering (${s.flight.state}); ${linkDiag(s)}`);
    s.flight.land();
    await waitFor(() => s.flight.state === FlightState.SETTLING, 8000, () => `${round} touchdown (${s.flight.state})`);
    const hovers = hoverPackets(dev).length;
    await waitFor(() => s.flight.state === FlightState.IDLE, 7000, `${round} landing seen by the firmware`);
    eq(hoverPackets(dev).length, hovers, 'only stop setpoints after touchdown');
    eq(fw.sup.motors, 0, 'motors off');
    // Nothing is sent now: longer than the firmware's 2 s watchdog and its 3 s landing timeout.
    await sleep(3500);
    assert(!s.flight.locked && fw.sup.state !== 'locked', `${round} flight: not locked (${fw.sup.state})`);
    eq(s.flight.blockers().join(' | '), '', `ready again after the ${round} flight`);
  }
  eq(received(dev, Port.LOCALIZATION, 1).length, 0, 'no emergency stop');
  await s.disconnect();
});

test('demo flight: a brushed drone is not locked after the route', async () => {
  const { s, fw } = await flightSession({ ...SCENARIOS.brushed, sway: false });
  fw.startDemoFlight({ timeScale: 4 });
  await waitFor(() => fw.sup.demo === null, 20000, 'route finished');
  await sleep(3500);
  assert(!s.flight.locked && fw.sup.state !== 'locked', `not locked (${fw.sup.state})`);
  await s.disconnect();
});

test('Crazyradio: a reply delivered just after the timeout (the page froze) is kept; a dead dongle is still noticed', async () => {
  const reply = { status: 'ok', data: new DataView(Uint8Array.of(0x01).buffer) };
  const dev = (ms) => ({
    transferOut: async (_ep, d) => ({ status: 'ok', bytesWritten: d.byteLength }),
    transferIn: () => new Promise((r) => { if (ms) setTimeout(() => r(reply), ms); }),
  });
  const r = await new Crazyradio(dev(1080)).sendPacket(Uint8Array.of(0xff));
  assert(r.ack, 'late reply accepted');
  const t0 = performance.now();
  await rejects(new Crazyradio(dev(0)).sendPacket(Uint8Array.of(0xff)), Error, 'no reply at all');
  assert(performance.now() - t0 < 3500, 'noticed');
});

test('keyboard driving: directions follow the nose, diagonals are no faster, the fence slows to a stop', () => {
  const near = (a, b, msg) => assert(Math.abs(a - b) < 1e-9, `${msg}: ${a}, expected ${b}`);
  const home = { x: 2, y: -1 };
  for (const yaw of [0, 90, -135]) {
    const v = driveVelocity({ fwd: 1, left: 0 }, home, yaw, home);
    near(v.vx, 0.3, `forward at yaw ${yaw}`);
    near(v.vy, 0, `no sideways at yaw ${yaw}`);
  }
  const d = driveVelocity({ fwd: 1, left: 1 }, home, 0, home);
  near(Math.hypot(d.vx, d.vy), 0.3, 'diagonal');
  near(driveVelocity({ fwd: 1, left: 0 }, { x: 2.9, y: -1 }, 0, home).vx, 0.1, 'slows 10 cm before the fence');
  near(driveVelocity({ fwd: 1, left: 0 }, { x: 3.2, y: -1 }, 0, home).vx, 0, 'no further out');
  near(driveVelocity({ fwd: -1, left: 0 }, { x: 3.2, y: -1 }, 0, home).vx, -0.3, 'back in');
  // Nose along +y at the +y fence: forward is blocked, left (towards -x) is not.
  near(driveVelocity({ fwd: 1, left: 0 }, { x: 2, y: 0 }, 90, home).vx, 0, 'the fence turns with the world, not the drone');
  near(driveVelocity({ fwd: 0, left: 1 }, { x: 2, y: 0 }, 90, home).vy, 0.3, 'sideways still free');
});

for (const kind of ['brushed', 'brushless']) {
  test(`keyboard driving: a ${kind} drone with a Flow deck follows the keys, stays in the fence and lands`, async () => {
    const { s, fw, dev } = await flightSession({ ...SCENARIOS[kind], yaw: 0, sway: false });
    await waitFor(() => !s.flight.blockers().length, 3000, () => `ready: ${s.flight.blockers().join(' | ')}`);
    const f = s.flight;
    f.drive({ fwd: 1, left: 0, up: 0, turn: 0 });
    await f.takeOff(0.5);
    f.drive({ fwd: 1, left: 0, up: 0, turn: 0 }); // before it hovers: ignored
    await waitFor(() => f.state === FlightState.HOVERING, 8000, () => `hovering (${f.state})`);
    assert(hoverPackets(dev).every((h) => h.vx === 0 && h.vy === 0 && h.yawrate === 0), 'keys ignored during the climb');
    const hold = async (keys, ms) => {
      const t0 = performance.now();
      while (performance.now() - t0 < ms) {
        f.drive({ fwd: 0, left: 0, up: 0, turn: 0, ...keys });
        await sleep(50);
      }
    };
    await hold({ fwd: 1 }, 1200);
    assert(fw.sup.x > 0.15 && Math.abs(fw.sup.y) < 0.05, `W flies forward (${fw.sup.x.toFixed(2)}, ${fw.sup.y.toFixed(2)})`);
    await hold({ left: 1 }, 1200);
    assert(fw.sup.y > 0.15, `A flies left (${fw.sup.y.toFixed(2)})`);
    // No more key states (a frozen page, a lost keyup): it stops by itself.
    await sleep(DRIVE.staleMs + 300);
    const last = hoverPackets(dev).at(-1);
    assert(last.vx === 0 && last.vy === 0, 'stale keys count as released');
    await hold({ turn: 1 }, 1000);
    assert(fw.sup.yaw > 20, `Q turns left, counter-clockwise (${fw.sup.yaw.toFixed(0)} deg)`);
    await hold({ up: 1 }, 800);
    assert(f.target > 0.55 && f.target <= 0.75, `R climbs (${f.target.toFixed(2)} m)`);
    await hold({ up: -1 }, 2800);
    assert(f.target >= 0.3 && f.target < 0.45, `F stops at 0.3 m (${f.target.toFixed(2)} m)`);
    await hold({ fwd: 1 }, 5500);
    assert(Math.abs(fw.sup.x) < 1.1 && Math.abs(fw.sup.y) < 1.1, `inside the fence (${fw.sup.x.toFixed(2)}, ${fw.sup.y.toFixed(2)})`);
    f.land();
    const n = hoverPackets(dev).length;
    f.drive({ fwd: 1, left: 0, up: 0, turn: 0 });
    await waitFor(() => f.state === FlightState.IDLE, 12000, () => `landed (${f.state})`);
    assert(hoverPackets(dev).slice(n + 1).every((h) => h.vx === 0 && h.vy === 0), 'keys ignored while landing');
    assert(!f.locked, 'not locked');
    await s.disconnect();
  });
}

test('flight: STOP in the climb cuts the motors, locks the drone, and nothing follows it', async () => {
  const { s, fw, dev } = await flightSession();
  await s.flight.takeOff(1.0);
  await waitFor(() => s.flight.state === FlightState.CLIMBING && fw.sup.z > 0.2, 5000, 'climbing past 0.2 m');
  s.flight.stop('STOP');
  await waitFor(() => (s.telemetry.get('supervisor.info') >> 6) & 1, 3000, () => `drone reports locked; ${linkDiag(s)}`);
  assert(s.flight.locked, 'flight sees the lock');
  await sleep(600);
  assert(fw.sup.state === 'locked' && fw.sup.motors === 0 && fw.sup.z === 0, 'motors off, dropped to the floor');
  const i = dev.received.findIndex((p) => parseHeader(p[0]).port === Port.LOCALIZATION);
  assert(i >= 0 && dev.received[i][1] === 3, 'emergency stop sent');
  assert(!dev.received.slice(i).some((p) => parseHeader(p[0]).port === Port.COMMANDER_GENERIC && p.length > 2), 'no hover setpoint after the stop');
  assert(s.flight.blockers().some((b) => /locked/.test(b)), 'take-off refused until restarted');
  await s.disconnect();
});

test('flight: take-off refused without its conditions, and nothing is armed', async () => {
  const cases = [
    [SCENARIOS.brushless, 'optitrack', /Flow deck setup/],
    [SCENARIOS.brushlessMocap, 'flow', /No Flow deck/],
    [{ ...SCENARIOS.brushless, vbat: 3.62 }, 'flow', /Battery 3\.6/],
    [{ ...SCENARIOS.brushless, pmState: 1 }, 'flow', /USB power/],
    [{ ...SCENARIOS.brushless, roll: 12 }, 'flow', /Not level/],
    [SCENARIOS.faulty, 'flow', /No Flow deck/],
  ];
  for (const [scenario, setupId, why] of cases) {
    const { s, dev } = await flightSession({ ...scenario, sway: false }, setupId);
    const blockers = s.flight.blockers();
    assert(blockers.some((b) => why.test(b)), `${setupId} ${why}: got ${blockers.join(' | ')}`);
    await rejects(s.flight.takeOff(0.5), FlightError, `take-off refused (${why})`);
    eq(received(dev, Port.PLATFORM, 0).length, 0, 'no arm request sent');
    await rejects(() => s.cf.requestArming(true), SafetyError, 'arming refused outside a flight');
    await s.disconnect();
  }
});

test('flight: Land before the climb cancels and disarms; STOP on the ground locks', async () => {
  const { s, fw, dev } = await flightSession();
  await s.flight.takeOff(0.5);
  eq(s.flight.state, FlightState.SPINUP, 'spinning up');
  s.flight.land();
  eq(s.flight.state, FlightState.IDLE, 'cancelled');
  await waitFor(() => !fw.sup.armed, 3000, () => `disarmed; ${linkDiag(s)}`);
  await sleep(1200);
  eq(fw.sup.z, 0, 'never left the floor');
  s.flight.stop('STOP');
  await waitFor(() => fw.sup.state === 'locked', 3000, () => `locked on the ground too (sim ${fw.sup.state}, estop ${fw.sup.estop}, `
    + `e-stops received ${received(dev, Port.LOCALIZATION, 1).length}, queue ${s.link.outQueue.length}, flight ${s.flight.state}, `
    + `link error ${s.error}; ${linkDiag(s)})`);
  await s.disconnect();
});

test('flight: if the page goes silent, the firmware levels out at 0.5 s and cuts at 2 s (simulated)', async () => {
  const { s, fw } = await flightSession();
  await s.flight.takeOff(0.5);
  await waitFor(() => s.flight.state === FlightState.HOVERING, 6000, 'hovering');
  // The page dies: the radio loop stops without a word to the drone.
  s.link.onTick = null;
  await s.link.stop();
  await sleep(800);
  fw._stepFlight();
  eq(fw.sup.state, 'levelOut', 'levelled out after 0.5 s');
  assert(fw.sup.z > 0.4, 'still holding height while level');
  await sleep(1400);
  fw._stepFlight();
  eq(fw.sup.state, 'locked', 'motors cut and locked after 2 s');
  fw._stepFlight();
  await sleep(500);
  fw._stepFlight();
  eq(fw.sup.z, 0, 'on the floor');
});

test('flight: disconnecting in flight sends the emergency stop first', async () => {
  const { s, fw, dev } = await flightSession();
  await s.flight.takeOff(0.5);
  await waitFor(() => s.flight.state === FlightState.CLIMBING, 3000, 'climbing');
  await s.disconnect();
  assert(received(dev, Port.LOCALIZATION, 1).some((p) => p[1] === 3), 'emergency stop sent on disconnect');
  fw._stepFlight();
  eq(fw.sup.state, 'locked', 'drone locked, not left flying');
});

test('demo flight: flies mission_autofly.py\'s route and lands disarmed, not locked', async () => {
  const { s, fw } = await flightSession();
  assert(fw.startDemoFlight({ timeScale: 6 }), 'started');
  const { yaw0, x0, y0 } = fw.sup.demo;
  const phases = new Set();
  let maxZ = 0;
  let maxForward = -Infinity;
  let minLeft = Infinity;
  await waitFor(() => {
    const ph = fw.demoFlightPhase;
    if (ph) phases.add(ph);
    // Back into the take-off frame: forward, left.
    const dx = fw.sup.x - x0;
    const dy = fw.sup.y - y0;
    maxForward = Math.max(maxForward, dx * Math.cos(yaw0) + dy * Math.sin(yaw0));
    minLeft = Math.min(minLeft, -dx * Math.sin(yaw0) + dy * Math.cos(yaw0));
    maxZ = Math.max(maxZ, fw.sup.z);
    return ph === null;
  }, 9000, () => `route finished (phase ${fw.demoFlightPhase}; ${linkDiag(s)})`);
  for (const ph of ['Taking off', 'Forward 0.5 m', 'Up 0.2 m', 'Circle', 'Down 0.2 m', 'Back 0.5 m', 'Landing']) {
    assert(phases.has(ph), `flew "${ph}" (saw ${[...phases].join(', ')})`);
  }
  assert(Math.abs(maxZ - 0.9) < 0.03, `top of the route at 0.9 m (${maxZ.toFixed(3)})`);
  assert(Math.abs(maxForward - 1.0) < 0.05 && Math.abs(minLeft + 1.0) < 0.05,
    `circle of radius 0.5 m to the right: 1 m forward and 1 m right at most (${maxForward.toFixed(3)}, ${minLeft.toFixed(3)})`);
  await waitFor(() => fw.sup.state === 'passed', 2000, () => `disarmed and ready again (sim ${fw.sup.state})`);
  eq(fw.sup.z, 0, 'on the floor');
  await sleep(2500);
  fw._stepFlight();
  eq(fw.sup.state, 'passed', 'still ready 2.5 s after landing (the watchdog did not lock it)');
  await s.disconnect();
});

test('demo flight: STOP in the circle cuts the motors and locks the drone', async () => {
  const { s, fw } = await flightSession();
  assert(fw.startDemoFlight({ timeScale: 6 }), 'started');
  await waitFor(() => fw.demoFlightPhase === 'Circle', 6000, () => `circle (phase ${fw.demoFlightPhase})`);
  s.flight.stop('STOP');
  await waitFor(() => fw.sup.state === 'locked', 3000, () => `locked (sim ${fw.sup.state}; ${linkDiag(s)})`);
  eq(fw.demoFlightPhase, null, 'route abandoned');
  await waitFor(() => fw.sup.z === 0, 2000, () => `fell to the floor (z ${fw.sup.z})`);
  eq(fw.sup.motors, 0, 'motors off');
  await s.disconnect();
});

test('demo OptiTrack take-off: no Flow deck needed, hovers until Land, ends disarmed', async () => {
  clearTocCache();
  const { s, fw } = makeSession(SCENARIOS.brushlessMocap);
  await s.connect();
  assert(!fw.startDemoFlight({ hover: 0.5 }), 'without mocap the simulated drone has no position: refused');
  assert(fw.startDemoFlight({ hover: 0.5, mocap: true, timeScale: 4 }), 'with OptiTrack it may fly');
  eq(fw.demoFlightKind, 'hover', 'the hover route');
  await waitFor(() => fw.demoFlightPhase === 'Hovering' && Math.abs(fw.sup.z - 0.5) < 0.01, 4000, () => `hovering (${fw.demoFlightPhase}, z ${fw.sup.z})`);
  await waitFor(() => Math.abs(s.telemetry.get('stateEstimate.z') - 0.5) < 0.03, 2000, 'the estimate follows (fed by OptiTrack)');
  await sleep(1500);
  eq(fw.demoFlightPhase, 'Hovering', 'still hovering: it waits for Land');
  fw.landDemoFlight();
  await waitFor(() => fw.demoFlightPhase === null && fw.sup.state === 'passed', 4000, () => `landed (${fw.demoFlightPhase}, ${fw.sup.state})`);
  eq(fw.sup.z, 0, 'on the floor');
  await s.disconnect();
});

test('flight path view: recording, framing, drawing, bounded memory', () => {
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'position: fixed; left: -2000px; top: 0; width: 400px; height: 300px';
  document.body.append(canvas);
  const d = new Drone3D(canvas);
  try {
    d.setMode('path');
    for (let i = 0; i < 100; i++) d.setPosition(0, 0, 0.002 * (i % 2));
    eq(d.trace.length, 1, 'estimate jitter under 5 mm on the floor adds no points');
    for (let i = 1; i <= 100; i++) d.setPosition(i / 100, 0, 0.5);
    assert(d.trace.length > 90 && d.trace.length <= 101, `about one point per cm along a 1 m line (${d.trace.length})`);
    const want = d._desired();
    assert(want.dist >= 1.0 * 100 * 2.4 - 1e-6, `frames at least 1 m (dist ${want.dist})`);
    assert(Math.abs(want.target[0] - 50) < 1e-6 && Math.abs(want.target[2] - 25) < 1e-6, `centred on the path (${want.target})`);
    d.draw();
    for (let i = 0; i < 7000; i++) d.setPosition(1 + i * 0.006, 0, 0.5);
    assert(d.trace.length <= 6000, `memory bounded (${d.trace.length} points)`);
    eq(d.trace[d.trace.length - 1][0], 1 + 6999 * 0.006, 'newest point kept');
    d.draw();
    d.clearTrace();
    eq(d.trace.length, 1, 'Clear path starts again from where the drone is');
    d.setMode('attitude');
    d.draw();
  } finally {
    d.destroy();
    canvas.remove();
  }
});

// ---------------------------------------------------------------- Multi mode: one dongle, several drones

const SMALL = { fillerLog: 20, fillerParam: 20 }; // small tables: quick connects
const CW2 = ['radio://0/85/2M/E7E7E7E701', 'radio://0/85/2M/E7E7E7E702', 'radio://0/85/2M/E7E7E7E703'];
const flightPacketsIn = (ep) => ep.received.map((pk) => parseHeader(pk[0])).filter((h) => h.port === Port.COMMANDER
  || h.port === Port.COMMANDER_GENERIC || h.port === Port.SETPOINT_HL || (h.port === Port.PLATFORM && h.channel === 0));

test('scan: every drone in the demo room is found, and none of them is touched', async () => {
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const res = await scan(dev, scanPlan());
  eq(JSON.stringify(res.found.map((h) => h.uri).sort()), JSON.stringify([
    'radio://0/30/2M/E7E7E7E7E7', 'radio://0/56/2M/E7E7E7E756', 'radio://0/80/2M/E7E7E7E7E7',
    'radio://0/85/2M/E7E7E7E701', 'radio://0/85/2M/E7E7E7E702', 'radio://0/85/2M/E7E7E7E703', 'radio://0/85/2M/E7E7E7E704',
  ]), 'all seven drones');
  for (const ep of dev.endpoints) {
    eq(ep.received.length, 0, `nothing but null packets reached ${ep.uri}`);
    eq(ep.fw.writes.length, 0, `${ep.uri} unchanged`);
  }
});

test('shared radio: one dongle, three drones, each answering as itself with its own safelink', async () => {
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const radio = new Crazyradio(dev);
  await radio.open();
  const shared = new SharedRadio(radio);
  await shared.start();
  const uris = [CW2[0], CW2[1], 'radio://0/30/2M/E7E7E7E7E7'];
  const drones = uris.map((uri) => {
    const t = parseRadioUri(uri);
    let cf = null;
    const link = shared.addLink({ channel: t.channel, datarate: 2, address: t.address },
      { onPacket: (bytes) => cf.handleIncoming(bytes), onError: () => {} });
    cf = new Crazyflie(link);
    return { uri, cf, link };
  });
  try {
    await Promise.all(drones.map((d) => d.link.connect()));
    assert(drones.every((d) => d.link.safelink), 'safelink negotiated with each drone');
    await Promise.all(drones.map((d) => d.cf.fetchPlatformInfo()));
    eq(drones.map((d) => d.cf.info.deviceType).join(' | '), 'Crazyflie 2.1 Brushless | Crazyflie 2.1 Brushless | Crazyflie 2.1',
      'each one answered for itself');
    for (const d of drones) assert(dev.endpoint(d.uri).received.length > 0, `${d.uri} got its own requests`);
    eq(dev.endpoints[0].received.length, 0, 'the drone nobody connected to got nothing');
    eq(dev.duplicatesDropped, 0, 'no packet handled twice');
  } finally {
    await shared.stop();
    await radio.close();
  }
});

test('fleet: every drone live with its own battery; one that is not there fails alone', async () => {
  clearTocCache();
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const f = new FleetSession({ device: dev, members: [
    { name: 'drone0', uri: CW2[0] }, { name: 'drone1', uri: CW2[1] },
    { name: 'ghost', uri: 'radio://0/85/2M/E7E7E7E709' }, { name: 'drone2', uri: CW2[2] },
  ] });
  try {
    await f.connect({ onRadio: () => { f.shared.trace = []; } }); // every turn of the radio, for the check below
    eq(f.members.map((m) => m.state).join(','), 'live,live,failed,live', 'connected, except the one not in the room');
    assert(/No answer/.test(f.member('ghost').error), `says why: ${f.member('ghost').error}`);
    await waitFor(() => f.live.every((m) => Number.isFinite(m.values['pm.vbat']) && Number.isFinite(m.values['stabilizer.roll'])),
      3000, 'battery and attitude from all three');
    const v = Object.fromEntries(f.live.map((m) => [m.name, m.values['pm.vbat']]));
    assert(Math.abs(v.drone0 - 4.03) < 0.05 && Math.abs(v.drone1 - 3.86) < 0.05 && Math.abs(v.drone2 - 3.74) < 0.05,
      `each its own battery: ${JSON.stringify(v)}`);
    eq(memberStatus(f.member('drone0')).text, 'Ready', 'drone0');
    eq(memberStatus(f.member('drone2')).text, 'Battery half', 'drone2 at 3.74 V');
    eq(memberStatus(f.member('ghost')).text, 'Not found', 'ghost');
    eq(f.member('drone0').decks.join(', '), 'Flow deck v2, Multi-ranger deck', 'its decks');
    // The firmware drops log blocks after 1 s without a packet: every drone must get the radio
    // often. Checked by turns, not by the clock (a busy browser pauses every mode alike): strictly
    // in turn, each live drone waits at most for the others' turns.
    const from = performance.now();
    const first = f.shared.trace.length;
    await sleep(1500);
    const turns = f.shared.trace.slice(first);
    assert(turns.length > 100, `the radio kept turning (${turns.length} turns in 1.5 s)`);
    for (const m of f.live) {
      const a = m.target.address[4];
      let run = 0;
      let worst = 0;
      for (const x of turns) {
        run = x.addr === a ? 0 : run + 1;
        worst = Math.max(worst, run);
      }
      assert(worst <= f.live.length - 1, `${m.name} waits at most ${f.live.length - 1} turns for its next one (${worst})`);
    }
    await waitFor(() => f.live.every((m) => m.at > from + 1000), 3000, 'every drone still streaming');
  } finally {
    await f.disconnect();
  }
  assert(!dev.opened, 'dongle closed after');
});

test('fleet: Identify blinks one drone\'s LEDs, then puts them back; nothing ever arms or moves', async () => {
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const f = new FleetSession({ device: dev, members: [{ name: 'drone0', uri: CW2[0] }, { name: 'drone1', uri: CW2[1] }] });
  try {
    await f.connect();
    const [e0, e1] = [dev.endpoint(CW2[0]), dev.endpoint(CW2[1])];
    const blink = f.identify('drone0');
    eq(memberStatus(f.member('drone0')).text, 'Blinking', 'its row says so');
    await blink.catch((e) => {
      const m = f.member('drone0');
      throw new Error(`${e.message} [fleet: ${f.error ?? 'radio ok'}; drone0 ${m.state} ${m.error ?? ''}; link closed ${m.link.closed}, `
        + `${m.link.stats.loops} exchanges, longest gap ${Math.round(m.link.stats.maxGapMs)} ms; turns ${f.shared.stats.turns}]`);
    });
    const written = e0.fw.writes.filter(([n]) => n === IDENTIFY.param).map(([, x]) => x);
    // a write resent after a slow reply arrives twice: count changes, not packets
    const leds = written.filter((x, i) => i === 0 || x !== written[i - 1]);
    assert(leds.length >= 10, `blinked for ${IDENTIFY.seconds} s (${leds.length} changes)`);
    eq(leds.slice(0, 4).join(','), '191,128,191,128', 'all six LEDs on, all off (bit 7: override)');
    eq(leds[leds.length - 1], 0, 'then the value it had: the LED sequencer again');
    eq(e0.fw.paramToc.find((p) => p.group === 'led' && p.name === 'bitmask').value, 0, 'and the drone holds it');
    eq(e1.fw.writes.length, 0, 'the other drone untouched');
    eq(f.member('drone0').identifying, false, 'done');
    await rejects(() => f.member('drone1').cf.requestArming(true), SafetyError, 'arming refused by the interlock');
    for (const ep of [e0, e1]) eq(flightPacketsIn(ep).length, 0, `no arming, setpoint or stop reached ${ep.uri}`);
  } finally {
    await f.disconnect();
  }
});

test('fleet: STOP reaches only the drone it names', async () => {
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const f = new FleetSession({ device: dev, members: [{ name: 'drone0', uri: CW2[0] }, { name: 'drone1', uri: CW2[1] }] });
  try {
    await f.connect();
    eq(f.stop(['drone1']).join(), 'drone1', 'sent to drone1');
    const stops = (ep) => ep.received.filter((pk) => parseHeader(pk[0]).port === Port.LOCALIZATION && pk[1] === 3).length;
    await waitFor(() => stops(dev.endpoint(CW2[1])) > 0, 1000, 'drone1 got the emergency stop');
    await sleep(100);
    eq(stops(dev.endpoint(CW2[0])), 0, 'drone0 did not');
  } finally {
    await f.disconnect();
  }
});

test('fleet: a drone switched off is marked lost, and the others keep streaming', async () => {
  const dev = roomDevice(SCENARIOS.brushless, { latencyMs: 0, firmware: SMALL });
  const f = new FleetSession({ device: dev, members: [{ name: 'drone0', uri: CW2[0] }, { name: 'drone1', uri: CW2[1] }] });
  try {
    await f.connect();
    dev.endpoint(CW2[0]).silent = true;
    await waitFor(() => f.member('drone0').state === 'lost', 8000, () => `drone0 is ${f.member('drone0').state}`);
    assert(/stopped answering/.test(f.member('drone0').error), `says why: ${f.member('drone0').error}`);
    const t = f.member('drone1').at;
    await sleep(400);
    assert(f.member('drone1').at > t, 'drone1 still streaming');
    eq(memberStatus(f.member('drone0')).text, 'Lost', 'its row');
  } finally {
    await f.disconnect();
  }
});

test('fleet list: names are Aerostack2 namespaces, and the config CW2 launches from', () => {
  const [a, b] = ['radio://0/85/2M/E7E7E7E701', 'radio://0/85/2M/E7E7E7E702'];
  let fl = [];
  fl = setSelected(fl, b, true);
  fl = setSelected(fl, a, true);
  eq(fl.map((e) => e.name).join(), 'drone0,drone1', 'the next free droneN, in the order ticked');
  fl = setSelected(fl, b.toLowerCase(), false);
  eq(selectedOf(fl).map((d) => d.name).join(), 'drone1', 'unticked, whatever the case of the URI');
  eq(nextName(fl), 'drone2', 'names stay with their drones');
  assert(nameProblem(fl, a, '2fast'), 'a ROS name cannot start with a digit');
  assert(nameProblem(fl, a, 'drone-1'), 'nor have a dash');
  assert(/already the name/.test(nameProblem(fl, a, 'drone0')), 'nor be another drone\'s');
  eq(nameProblem(fl, a, 'cf_left'), null, 'this one is fine');
  fl = rename(fl, a, 'cf_left');
  let threw = false;
  try {
    rename(fl, a, 'bad name');
  } catch {
    threw = true;
  }
  assert(threw, 'an invalid rename throws');
  fl = setSelected(fl, b, true);
  eq(as2Config(selectedOf(fl)), [
    '# Flight Deck: 2 drones for challenge_multi_drone',
    '# Replace the drone blocks at the end of config_real/config/config.yaml with these, then:',
    '#   ./launch_as2.bash -c -n drone0,cf_left',
    '',
    'drone0:', '  platform:', '    ros__parameters:', `      uri: ${b}`,
    '',
    'cf_left:', '  platform:', '    ros__parameters:', `      uri: ${a}`,
    '',
  ].join('\n'), 'the per-drone blocks of config_real/config/config.yaml');
  assert(as2Config(selectedOf(fl), { setup: 'optitrack' }).includes('#     rigid_body_name: "?"'), 'OptiTrack: the rigid body to fill in');
  eq(fromPrefs([{ uri: a, name: 'drone0', selected: true }, { uri: b, name: '1bad' }, null, { uri: a, name: 'x' }, 'junk']).length, 1,
    'malformed or duplicate saved entries are dropped');
});

test('safety: the onboard LEDs may be blinked, system settings stay locked', () => {
  eq(paramWriteRule({ fullName: 'led.bitmask', readOnly: false }, {}).ok, true, 'led.bitmask open (Identify)');
  eq(paramWriteRule({ fullName: 'system.highlight', readOnly: false }, { instructor: true }).ok, false, 'system.* locked even for instructors');
});

test('3D view, Multi mode: every drone side by side with its own attitude, picked with a click', async () => {
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'width: 800px; height: 420px; position: absolute; left: -9999px';
  document.body.append(canvas);
  const picked = [];
  const d = new Drone3D(canvas, { onPick: (key) => picked.push(key) });
  try {
    const fleet = (rolls, extra = {}) => ['a', 'b', 'c', 'd'].map((k, i) => ({
      key: k, name: `drone${i}`, color: '#338ced', state: 'live', roll: rolls[i], pitch: 0, yaw: 30 * i, ...extra[k],
    }));
    d.setLineup(fleet([0, 0, 0, 0]), { focus: 'b' });
    await sleep(50);
    Object.assign(d.cam, d._desired()); // where the camera ends up (in the page it eases there in about a second)
    d.draw();
    eq(d._lineupHits.length, 4, 'four drones drawn');
    const xs = d._lineupHits.map((h) => h.x);
    assert(xs.every((x, i) => i === 0 || x > xs[i - 1]), `left to right in order (${xs.map(Math.round)})`);
    assert(xs[0] > 0 && xs[3] < canvas.width, `all four inside the view (${xs.map(Math.round)} of ${canvas.width})`);
    assert(d._desired().dist > 30, 'the camera stands back to frame them');
    eq(Object.values(d.lineup.get('c').att).map((v) => Math.round(v)).join(), '0,0,60', 'each keeps its own attitude (yaw)');
    eq(Math.round(d.lineup.get('c').headingOffset), 60, 'its first heading is its forward');
    d.setLineup(fleet([20, 0, 0, 0]), { focus: 'b' });
    await sleep(250);
    assert(d.lineup.get('a').att.roll > 15 && Math.abs(d.lineup.get('b').att.roll) < 0.01, 'a drone turns alone');
    // a click (no drag) on the third drone follows it
    const h = d._lineupHits[2];
    const r = canvas.getBoundingClientRect();
    const at = { clientX: r.left + (h.x * r.width) / canvas.width, clientY: r.top + (h.y * r.height) / canvas.height, button: 0, pointerId: 1 };
    canvas.dispatchEvent(new PointerEvent('pointerdown', at));
    canvas.dispatchEvent(new PointerEvent('pointerup', at));
    eq(picked.join(), 'c', 'clicked: the third drone');
    d.setLineup(fleet([0, 0, 0, 0], { d: { state: 'lost' } }).concat([{ key: 'e', name: 'drone4', color: '#e76624', state: 'live' }]));
    d.draw();
    eq(d._lineupHits.length, 5, 'a fifth drone: a second row');
    eq(d.lineup.get('d').dim, true, 'a lost drone is drawn faint');
    d.setLineup(null);
    eq(d.lineup, null, 'back to one drone');
    d.draw();
  } finally {
    d.destroy();
    canvas.remove();
  }
});

// ---------------------------------------------------------------- the demo's Aerostack2 helper (in the page)

const DEMO_SWARM = ['drone0', 'drone1', 'drone2', 'drone3'].map((name, i) => ({
  name, uri: `radio://0/85/2M/E7E7E7E70${i + 1}`, battery: [4.03, 3.86, 3.74, 3.95][i] }));

function watchSim(sim) {
  const seen = { phases: [], lines: [], flights: [], errors: [], connected: [] };
  sim.addEventListener('status', (e) => {
    const st = e.detail;
    if (seen.phases[seen.phases.length - 1] !== st.phase) seen.phases.push(st.phase);
    if (seen.connected[seen.connected.length - 1] !== st.swarm.length) seen.connected.push(st.swarm.length);
  });
  sim.addEventListener('line', (e) => seen.lines.push(e.detail));
  sim.addEventListener('flight', (e) => seen.flights.push(e.detail));
  sim.addEventListener('error', (e) => seen.errors.push(e.detail));
  return seen;
}
const simState = (sim) => Object.fromEntries(sim.status.swarm.map((d) => [d.name, d.state]));

test('demo helper: a swarm flight as the real one flies it, and a log per drone for Review', async () => {
  const sim = new SimAs2Link({ timeScale: 5, tickMs: 20 });
  const seen = watchSim(sim);
  sim.swarmTakeoff(DEMO_SWARM, 0.5, 'optitrack');
  eq(sim.status.radioFree === false && sim.flying, true, 'the radio taken at once');
  await waitFor(() => seen.lines.some((l) => l.startsWith('Hovering:')), 8000, () => JSON.stringify(simState(sim)));
  eq(Object.values(simState(sim)).join(), 'FLYING,FLYING,FLYING,FLYING', 'all four hover');
  eq(seen.phases.join(' > '), 'starting > connecting > preflight', 'the helper\'s phases so far');
  eq(seen.connected.join(','), '0,1,2,3,4', 'the drones connect one by one');
  assert(sim.status.swarm.every((d) => Math.abs(d.pose.z - 0.5) < 0.05), 'all at 0.5 m');
  eq(sim.status.swarmFlight.names.join(), 'drone0,drone1,drone2,drone3', 'its own swarm flight');
  for (const want of ['Batteries: drone0 4.03 V', 'Positions: closest pair 1.00 m apart', 'Taking off to 0.50 m', 'Hovering:']) {
    assert(seen.lines.some((l) => l.includes(want)), `says "${want}" (${seen.lines.join(' | ')})`);
  }
  await sleep(1300); // about 6.5 s of hover (timeScale 5): long enough for Review to measure a hold
  sim.swarmLand('drone2');
  await waitFor(() => simState(sim).drone2 === 'DISARMED', 5000, 'drone2 down');
  eq(['drone0', 'drone1', 'drone3'].map((n) => simState(sim)[n]).join(), 'FLYING,FLYING,FLYING', 'Land on one card: the others hover');
  sim.swarmLand();
  await waitFor(() => sim.phase === 'idle', 8000, () => sim.phase);
  eq(seen.phases.join(' > '), 'starting > connecting > preflight > landed > stopping > idle', 'then landed, stopping, idle');
  assert(sim.radioFree && sim.status.swarm.length === 0 && !sim.swarmFlight, 'the radio back, Aerostack2 stopped');
  eq(sim.result.flew, true, 'flown');
  await waitFor(() => seen.flights.length === 4, 2000, 'four logs');
  for (const log of seen.flights) {
    checkLog(log);
    const a = analyseFlight(log);
    assert(a.airborneS > 2 && Math.abs(a.maxHeight - 0.5) < 0.06, `${log.drone}: ${a.airborneS.toFixed(1)} s up, ${a.maxHeight?.toFixed(2)} m`);
    assert(a.maxSpeed < 0.26, `${log.drone}: never faster than swarm_hold.py's 0.2 m/s climb and descent (${a.maxSpeed.toFixed(2)} m/s)`);
    assert(log.ref?.t.length > 5 && a.setpoint && a.setpoint.mean < 0.05 && a.hold && a.hold.radius < 0.08,
      `${log.drone}: Aerostack2's setpoint kept, so Review measures the hover (off it ${a.setpoint?.mean}, held ${a.hold?.radius})`);
    eq(log.events.map((e) => e.kind).filter((k) => ['takeoff', 'flying', 'landing', 'landed'].includes(k)).join(' '),
      'takeoff flying landing landed', `${log.drone}: the real recorder's events`);
  }
  clearInterval(sim._timer);
});

test('demo helper: STOP ALL, a cancel before take-off, bad requests, Flow-deck frames', async () => {
  const sim = new SimAs2Link({ timeScale: 5, tickMs: 20 });
  const seen = watchSim(sim);
  sim.swarmTakeoff(DEMO_SWARM.slice(0, 2), 0.5, 'flow');
  await waitFor(() => Object.values(simState(sim)).filter((s) => s === 'FLYING').length === 2, 8000, 'two flying');
  assert(sim.status.swarm.every((d) => d.setup === 'flow' && Math.abs(d.pose.x) < 0.05 && Math.abs(d.pose.y) < 0.05),
    'Flow deck: each measures from where it started (both near 0, 0)');
  eq(separation(sim.status.swarm).trusted, false, 'so the monitor does not trust their distance');
  sim.swarmStop();
  await waitFor(() => sim.phase === 'idle', 8000, () => sim.phase);
  assert(seen.lines.includes('KILL SWITCH: motors cut (Flight Deck STOP ALL)')
    && seen.lines.includes('Every drone was stopped (kill switch): power-cycle them'), seen.lines.slice(-4).join(' | '));
  const sim2 = new SimAs2Link({ timeScale: 5, tickMs: 20 });
  const seen2 = watchSim(sim2);
  sim2.swarmTakeoff(DEMO_SWARM, 0.5, 'optitrack');
  sim2.land(); // Cancel while Aerostack2 starts
  await waitFor(() => sim2.phase === 'idle', 5000, () => sim2.phase);
  eq(sim2.result.flew, false, 'cancelled: not flown');
  assert(seen2.lines.includes('NOT FLYING: Cancelled before take-off') && !seen2.flights.length, seen2.lines.join(' | '));
  sim2.swarmTakeoff([{ name: '2bad', uri: DEMO_SWARM[0].uri }], 0.5, 'flow');
  sim2.swarmTakeoff(DEMO_SWARM, 0.3, 'flow');
  await sleep(50);
  eq(seen2.errors.length, 2, 'bad requests refused, as the real helper refuses them');
  eq(swarmRequestProblem(DEMO_SWARM, 0.7, 'optitrack'), null, 'a good one accepted');
  for (const s of [sim, sim2]) clearInterval(s._timer);
});

test('3D view, swarm: every drone drawn as the model at its position, propellers turning in the air, picked with a click', async () => {
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'width: 800px; height: 420px; position: absolute; left: -9999px';
  document.body.append(canvas);
  const picked = [];
  const d = new Drone3D(canvas, { onPick: (key, kind) => picked.push(`${kind}:${key}`) });
  try {
    d.setMode('path');
    const drone = (name, x, z, state, roll = 0) => ({ name, color: '#338ced', pos: [x, 0, z], yaw: 0, roll, pitch: 0, state, stale: false });
    d.setFleet([drone('drone0', -1, 0.5, 'FLYING', 10), drone('drone1', 0, 0.5, 'FLYING'), drone('drone2', 1, 0, 'DISARMED')], { focus: 'drone1' });
    await sleep(300);
    Object.assign(d.cam, d._desired());
    d.draw();
    eq(d._lineupHits.filter((h) => h.kind === 'swarm').length, 3, 'three drones drawn');
    assert([...d.fleet.values()].every((f) => typeof f.toWorld === 'function'), 'each as the model');
    assert(d.fleet.get('drone0').att.roll > 8, `each with its own attitude (drone0 roll ${d.fleet.get('drone0').att.roll.toFixed(1)})`);
    const a0 = d.fleet.get('drone0').props[0];
    const b0 = d.fleet.get('drone2').props[0];
    await sleep(200);
    assert(d.fleet.get('drone0').props[0] !== a0 && d.fleet.get('drone2').props[0] === b0, 'propellers turn in the air, not on the floor');
    const xs = d._lineupHits.map((h) => h.x);
    assert(xs.every((x) => x > 0 && x < canvas.width), `all inside the view (${xs.map(Math.round)})`);
    const h = d._lineupHits.find((x) => x.key === 'drone2');
    const r = canvas.getBoundingClientRect();
    const at = { clientX: r.left + (h.x * r.width) / canvas.width, clientY: r.top + (h.y * r.height) / canvas.height, button: 0, pointerId: 1 };
    canvas.dispatchEvent(new PointerEvent('pointerdown', at));
    canvas.dispatchEvent(new PointerEvent('pointerup', at));
    eq(picked.join(), 'swarm:drone2', 'a click follows that drone');
    d.setFleet(null);
    d.draw();
  } finally {
    d.destroy();
    canvas.remove();
  }
});

test('flight review: logs flown together are one swarm; the same drone twice, another setup or later, are not', () => {
  const at = (s) => `2026-12-12T16:02:${String(s).padStart(2, '0')}`;
  const f = (id, drone, s, seconds = 12, setup = 'optitrack') => ({ id, drone, started: at(s), seconds, setup });
  const groups = swarmGroups([
    f('a', 'drone10', 0), f('b', 'drone2', 1), f('c', 'drone1', 0), // one take-off, numbers in name order
    f('d', 'drone1', 13, 5), // drone1 again, right after: its next flight, not the same swarm
    f('e', 'drone3', 1, 12, 'flow'), // at the same time, but measured in another frame
    f('g', 'drone5', 40), f('h', 'drone6', 41), // a later swarm
    f('i', 'drone7', 58), // alone
  ]);
  eq(JSON.stringify(groups), JSON.stringify([['c', 'b', 'a'], ['g', 'h']]), 'groups, each by drone name');
  eq(swarmGroups([f('x', 'drone0', 0)]).length, 0, 'one flight is no swarm');
});

/** The Review tab's elements, as index.html has them, for a ReviewView under test. */
function reviewFixture() {
  const box = document.createElement('section');
  box.id = 'tab-review';
  box.style.cssText = 'position: absolute; left: -9999px; width: 900px';
  box.innerHTML = `<h2 id="rv-title"></h2><p id="rv-sub"></p><select id="rv-pick"></select>
    <button id="rv-download"></button><input type="file" id="rv-open">
    <div id="rv-metric"></div><div id="rv-view"></div><div id="rv-drones" hidden></div>
    <div style="position: relative; height: 420px"><canvas id="rv-map" style="position: absolute; inset: 0; width: 100%; height: 100%"></canvas><div id="rv-tip" hidden></div></div>
    <span id="rv-legend-label"></span><span id="rv-legend-lo"></span><span id="rv-legend-bar"></span><span id="rv-legend-hi"></span>
    <canvas id="rv-height" style="width: 800px; height: 120px"></canvas><dl id="rv-tiles"></dl><ul id="rv-findings"></ul>`;
  document.body.append(box);
  return box;
}

/** One drone's log of a swarm flight: syntheticFlight() moved to (x, y), under its own name. */
function swarmLog(drone, x, y, { started = '2026-12-12T16:02:10', setup = 'optitrack', battery = 3.85 } = {}) {
  const log = syntheticFlight();
  const dx = x - 2;
  const dy = y + 1;
  log.pose.x = log.pose.x.map((v) => +(v + dx).toFixed(3));
  log.pose.y = log.pose.y.map((v) => +(v + dy).toFixed(3));
  log.ref.x = log.ref.x.map((v) => +(v + dx).toFixed(3));
  log.ref.y = log.ref.y.map((v) => +(v + dy).toFixed(3));
  return { ...log, id: `${started}_${drone}`, drone, started, setup, battery: { t: [0, 10], v: [4.05, battery] } };
}

test('flight review: a swarm is one entry, every drone drawn, one chosen by its chip or a click on its path', async () => {
  const box = reviewFixture();
  const wanted = [];
  try {
    const rv = new ReviewView((id) => wanted.push(id));
    rv.add(swarmLog('drone1', 1, 0, { battery: 3.81 }), { select: true });
    rv.add(swarmLog('drone0', -1, 0, { battery: 3.9 }), { select: true });
    rv.add(swarmLog('drone2', 0, 1, { battery: 3.72 }), { select: true });
    rv.add(swarmLog('drone9', 0, 0, { started: '2026-12-12T17:00:00' }));
    const opts = [...$q('#rv-pick').options].map((o) => o.textContent);
    eq(opts.length, 2, `a swarm and a later flight (${opts.join(' | ')})`);
    assert(opts[1].includes('swarm of 3: drone0, drone1, drone2'), opts[1]);
    eq(rv.current, '2026-12-12T16:02:10_drone1', 'the first one recorded stays chosen as the others arrive');
    const chips = () => [...document.querySelectorAll('#rv-drones .chip-btn')].map((b) => `${b.textContent}${b.getAttribute('aria-pressed') === 'true' ? '*' : ''}`).join(' ');
    eq(chips(), 'drone0 drone1* drone2 Others*', 'one chip per drone, by name, and Others');
    assert($q('#rv-title').textContent.startsWith('Swarm flight at') && $q('#rv-title').textContent.endsWith('3 drones'), $q('#rv-title').textContent);
    rv.draw();
    eq(rv._othersProj.map((o) => o.name).join(), 'drone0,drone2', 'the other two drawn');
    [...document.querySelectorAll('#rv-drones .rv-drone')][0].click();
    eq(rv.current, '2026-12-12T16:02:10_drone0', 'a chip chooses its drone');
    assert($q('#rv-tiles').textContent.includes('3.90'), `its numbers (${$q('#rv-tiles').textContent})`);
    // a click on drone2's faint path (pointer down and up in one place: not a turn)
    rv.draw();
    const o = rv._othersProj.find((x) => x.name === 'drone2');
    const [px, py] = o.pts[Math.floor(o.pts.length / 2)];
    const c = $q('#rv-map');
    const r = c.getBoundingClientRect();
    const at = { clientX: r.left + px, clientY: r.top + py, button: 0, buttons: 1, pointerId: 1, bubbles: true };
    c.dispatchEvent(new PointerEvent('pointerdown', at));
    c.dispatchEvent(new PointerEvent('pointerup', { ...at, buttons: 0 }));
    eq(rv.current, '2026-12-12T16:02:10_drone2', 'a click on its path chooses it');
    eq(chips(), 'drone0 drone1 drone2* Others*', 'its chip pressed');
    $q('#rv-drones .rv-others').click();
    rv.draw();
    eq(rv._othersProj.length, 0, 'Others off: only the chosen drone');
    rv.show('2026-12-12T17:00:00_drone9');
    assert($q('#rv-drones').hidden && $q('#rv-title').textContent.endsWith('drone9'), 'a flight alone: no chips');
    // Flow deck: each drone measures from its own start, so they are drawn side by side
    const flow = new ReviewView(() => {});
    for (const n of ['drone0', 'drone1']) flow.add(swarmLog(n, 0, 0, { setup: 'flow', started: '2026-12-12T18:00:00' }), { select: true });
    const offs = [...flow._offsets().values()].map((v) => v.join());
    assert(offs.length === 2 && offs[0] !== offs[1], `side by side (${offs.join(' / ')})`);
    eq(wanted.length, 0, 'every log was at hand: none asked for');
  } finally {
    box.remove();
  }
});

test('3D view: Take off all glides each drone from the lineup to its place, and back after the landing', async () => {
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'width: 800px; height: 420px; position: absolute; left: -9999px';
  document.body.append(canvas);
  const d = new Drone3D(canvas);
  try {
    const names = ['drone0', 'drone1', 'drone2', 'drone3'];
    d.setLineup(names.map((name, i) => ({ key: `k${i}`, name, color: '#338ced', state: 'live', roll: 0, pitch: 0, yaw: 0 })));
    await sleep(50);
    const lineup = new Map([...d.lineup.values()].map((l) => [l.name, l]));
    // the hand-over: the swarm view starts where the lineup was drawn, before Aerostack2 reports anyone
    d.setMode('path');
    const swarm = (pos = {}, extra = {}) => names.map((name) => ({ name, color: '#338ced', pos: pos[name] ?? null, yaw: 0, state: pos[name] ? 'DISARMED' : 'WAITING', stale: false, waiting: !pos[name], ...extra }));
    d.setFleet(swarm());
    d.setLineup(null);
    for (const name of names) {
      const f = d.fleet.get(name);
      const l = lineup.get(name);
      eq(f.pos.map((v) => v.toFixed(3)).join(), [l.at[0] / 100, l.at[1] / 100, 0].map((v) => v.toFixed(3)).join(), `${name} starts where the lineup drew it`);
      eq(f.posTarget.map((v) => v.toFixed(3)).join(), [l.slot[0] * 0.03, l.slot[1] * 0.03, 0].map((v) => v.toFixed(3)).join(), `${name} waits at its lineup place, at the swarm view's scale`);
      assert(f.connecting && f.waiting, `${name}: waiting for Aerostack2`);
    }
    Object.assign(d.cam, d._desired());
    d.draw();
    eq(d._lineupHits.length, 4, 'all four drawn while they wait');
    // drone1 reported: it glides there (not a jump)
    d.setFleet(swarm({ drone1: [1, 0, 0] }));
    const f1 = d.fleet.get('drone1');
    assert(f1.morphUntil > performance.now() && f1.posTarget.join() === '1,0,0' && f1.pos[0] < 0.5, `drone1 glides to its place (at ${f1.pos.map((v) => v.toFixed(2))})`);
    await sleep(400);
    assert(f1.pos[0] > 0.2 && f1.pos[0] < 0.99, `drone1 on its way (${f1.pos[0].toFixed(2)})`);
    // Flow deck: drawn from its own spot, side by side, not all at the origin
    d.setFleet(swarm(Object.fromEntries(names.map((n) => [n, [0, 0, 0.5]])), { ownFrame: true }));
    const ys = names.map((n) => d.fleet.get(n).posTarget[1]);
    assert(new Set(ys.map((y) => y.toFixed(2))).size === 4, `own-frame drones side by side (${ys.map((y) => y.toFixed(2))})`);
    eq(d.fleet.get('drone0').posTarget[2], 0.5, 'at its own height');
    // after the landing: back to the lineup, each from where it landed
    const landed = d.fleet.get('drone3').pos.slice();
    d.setFleet(null);
    d.setMode('attitude');
    d.setLineup(names.map((name, i) => ({ key: `k${i}`, name, color: '#338ced', state: 'live', roll: 0, pitch: 0, yaw: 0 })));
    const back = [...d.lineup.values()].find((l) => l.name === 'drone3');
    eq(back.at.map((v) => v.toFixed(1)).join(), [landed[0] * 100, landed[1] * 100, 0].map((v) => v.toFixed(1)).join(), 'drone3 starts home from where it landed');
    await sleep(2500);
    assert(Math.hypot(back.at[0] - back.slot[0], back.at[1] - back.slot[1]) < 1, `and arrives in its place (${back.at.map((v) => v.toFixed(1))} vs ${back.slot})`);
  } finally {
    d.destroy();
    canvas.remove();
  }
});

// ---------------------------------------------------------------- runner

(async () => {
  let failed = 0;
  const only = new URLSearchParams(location.search).get('only');
  const selected = only ? tests.filter((t) => t.name.includes(only)) : tests;
  for (const t of selected) {
    const start = performance.now();
    try {
      await t.fn();
      results.push(`PASS  ${t.name}  (${Math.round(performance.now() - start)} ms)`);
    } catch (e) {
      failed += 1;
      results.push(`FAIL  ${t.name}\n      ${e.message ?? e}\n      ${e.stack ?? ''}`);
    }
    document.getElementById('results').textContent = results.join('\n');
  }
  document.title = failed ? `FAIL ${failed}/${selected.length}` : `PASS ${selected.length}/${selected.length}`;
  document.getElementById('results').textContent = `${document.title}\n${results.join('\n')}`;
})();
