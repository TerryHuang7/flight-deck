// Diagnostic checks: pure functions from telemetry to pass/warn/fail verdicts.
//
// Kept free of DOM and radio code so the same logic can be unit-tested against
// the simulator and reviewed on its own. Every threshold sits in THRESHOLDS
// with the physical reasoning next to it. Course staff should calibrate them
// against a known-good drone and edit them here, in one place.

import { pinsDriven, pinConflicts } from './decks.js';

export const Status = Object.freeze({
  PASS: 'pass',
  WARN: 'warn',
  FAIL: 'fail',
  NA: 'na',
  PENDING: 'pending',
  RUNNING: 'running',
});

export const THRESHOLDS = Object.freeze({
  // Single-cell LiPo, measured at rest. Full charge is 4.2 V and nominal 3.7 V.
  // Under hover load the cell sags by several tenths of a volt, so a pack that
  // rests below about 3.6 V will hit the firmware's low-voltage cut-off within a
  // minute or two of flight. These are pre-flight limits, not a measure of health.
  batteryPassV: 3.8,
  batteryFailV: 3.6,

  // A still accelerometer measures only gravity: |a| = 1 g. A large deviation
  // means a miscalibrated or damaged IMU, or a drone that is not at rest.
  accMagTolG: 0.08,
  // A still gyro should read about 0 deg/s once its bias is removed. The firmware
  // estimates the bias at boot while the drone is still, so a drone moved
  // during power-up shows a constant offset here.
  gyroWarnDps: 3,
  gyroFailDps: 10,
  // Attitude on a level table. Beyond this, either the table is not level or the
  // estimator started while the drone was tilted.
  levelWarnDeg: 5,
  imuWindowMs: 2500,

  // Flow deck guided test. The ToF sensor must follow a deliberate lift of a
  // few tens of cm, and the optical-flow sensor must report motion when the
  // drone is moved over a textured surface. The flow threshold is
  // PROVISIONAL: calibrate it on a known-good deck.
  flowHeightSpanMm: 150,
  flowActivity: 30,
  flowTimeoutMs: 20000,

  // Multi-ranger guided test: a hand held about 5 cm in front of each sensor
  // must register as a near reading.
  rangerNearMm: 100,
  rangerTimeoutMs: 30000,

  // Radio link quality (see RadioLink._record). Below about 70 % log data and
  // commands arrive late or not at all.
  linkWarn: 0.85,
  linkFail: 0.6,
});

// Log variables streamed while connected, grouped by period. Missing ones
// (firmware without that deck or sensor) are skipped by Crazyflie.startLogging
// and reported as N/A. About 130 radio packets/s in total, well inside the link's
// capacity. Names are from the firmware's LOG_ADD declarations.
export const LOG_PLAN = Object.freeze([
  // 50 Hz attitude and position keep the 3D view and the flight path smooth
  // (6 floats = 24 bytes, inside the 26-byte limit of one log block).
  { periodMs: 20, vars: ['stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw', 'stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'] },
  { periodMs: 50, vars: ['acc.x', 'acc.y', 'acc.z', 'gyro.x', 'gyro.y', 'gyro.z'] },
  {
    periodMs: 100,
    vars: ['range.zrange', 'motion.deltaX', 'motion.deltaY', 'motor.m1', 'motor.m2', 'motor.m3', 'motor.m4'],
  },
  // The Flow deck's camera, as flow_test.py reads it: surface quality (texture seen),
  // exposure and brightest pixel (flowdeck_v1v2.c; same in 2024.10.2 and 2026.08).
  { periodMs: 100, vars: ['motion.squal', 'motion.shutter', 'motion.maxRaw'] },
  {
    periodMs: 100,
    vars: ['pm.vbat', 'pm.state', 'pm.batteryLevel', 'supervisor.info', 'radio.rssi',
      'range.front', 'range.back', 'range.left', 'range.right', 'range.up'],
  },
]);

// stabilizer.estimator / .controller values (firmware estimator.h, controller.h).
// Estimator ids depend on build options; 2 is Kalman in every standard build.
export const ESTIMATORS = Object.freeze(['auto-select', 'complementary', 'Kalman (EKF)', 'UKF / out-of-tree']);
export const CONTROLLERS = Object.freeze(['auto-select', 'PID', 'Mellinger', 'INDI', 'Brescianini', 'Lee']);

/** Console lines worth surfacing in the report (case-insensitive). */
export const CONSOLE_PROBLEM = /\b(fail(ed|ure)?|error|assert|fault|timeout|not found)\b/i;

// supervisor.info bit definitions, from crazyflie-firmware src/modules/src/supervisor.c
export const SUPERVISOR_BITS = Object.freeze([
  'can be armed', 'is armed', 'auto arm', 'can fly', 'is flying', 'is tumbled',
  'is locked', 'is crashed', 'HL control active', 'HL trajectory finished',
  'HL control disabled', 'deck fault',
]);

// pm.state values: PMStates in crazyflie-firmware hal/interface/pm.h (checked on 2024.10.2).
const PM_STATES = ['on battery', 'charging', 'charged', 'low power', 'shutting down'];

// Deck driver names as registered in the firmware's `deck` parameter group.
const DECK_NAMES = Object.freeze({
  bcFlow: 'Flow deck (v1)',
  bcFlow2: 'Flow deck v2',
  bcMultiranger: 'Multi-ranger deck',
  bcZRanger: 'Z-ranger deck (v1)',
  bcZRanger2: 'Z-ranger deck v2',
  bcLighthouse4: 'Lighthouse positioning deck',
  bcLoco: 'Loco positioning deck',
  bcDWM1000: 'Loco positioning deck',
  bcLedRing: 'LED-ring deck',
  bcAI: 'AI deck',
  bcUSD: 'Micro SD card deck',
  bcBuzzer: 'Buzzer deck',
  bcActiveM: 'Active marker deck',
  bcGTGPS: 'GPS deck',
  bcOA: 'Obstacle avoidance deck',
  bcBigQuad: 'BigQuad deck',
  bcFlapperDeck: 'Flapper deck',
  bcColorLedBot: 'Color LED deck (bottom)',
  bcColorLedTop: 'Color LED deck (top)',
  bcCam: 'Camera deck',
});

export const RANGER_DIRS = ['front', 'back', 'left', 'right', 'up'];

// --------------------------------------------------------------------------
// Telemetry store: latest value plus a short history for every log variable.

export class Telemetry {
  constructor(historyMs = 30000) {
    this.historyMs = historyMs;
    this.latest = new Map();
    this.series = new Map();
  }

  push(values, now = performance.now()) {
    for (const [name, v] of Object.entries(values)) {
      this.latest.set(name, v);
      let s = this.series.get(name);
      if (!s) {
        s = [];
        this.series.set(name, s);
      }
      s.push([now, v]);
      while (s.length && now - s[0][0] > this.historyMs) s.shift();
    }
  }

  has(name) {
    return this.latest.has(name);
  }

  get(name) {
    return this.latest.get(name);
  }

  since(name, t0) {
    return (this.series.get(name) ?? []).filter(([t]) => t >= t0).map(([, v]) => v);
  }
}

// --------------------------------------------------------------------------
// Helpers

const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length;

function result(id, title, status, summary, details = [], why = '') {
  return { id, title, status, summary, details, why };
}

function worst(...statuses) {
  const order = [Status.FAIL, Status.WARN, Status.PASS, Status.NA];
  for (const s of order) if (statuses.includes(s)) return s;
  return Status.NA;
}

export function decodeSupervisor(bits) {
  return SUPERVISOR_BITS.map((label, i) => ({ label, set: ((bits >> i) & 1) === 1 }));
}

/**
 * Names of the decks whose driver started, from [{name, value}] of the `deck` parameters.
 * The Flow deck's height sensor sets the Z-ranger's flag too: that is not another deck.
 */
export function startedDecks(flags) {
  const names = (flags ?? []).filter((d) => d.value).map((d) => d.name);
  return names.some((n) => FLOW_DECKS.includes(n)) ? names.filter((n) => !Object.values(FLOW_LASER).includes(n)) : names;
}

export function deckLabel(paramName) {
  return DECK_NAMES[paramName] ?? paramName;
}

// --------------------------------------------------------------------------
// Automatic checks. `ctx` = { info, radio, link, telemetry, decks, selftest, t0 }

export function checkLink(ctx) {
  const q = ctx.link.linkQuality;
  const status = q >= THRESHOLDS.linkWarn ? Status.PASS : q >= THRESHOLDS.linkFail ? Status.WARN : Status.FAIL;
  return result('link', 'Radio link', status,
    `${Math.round(q * 100)} % link quality`,
    [
      ['Crazyradio', `${ctx.radio.name} (firmware ${ctx.radio.version})`],
      ['URI', ctx.radio.uri],
      ['Safelink', ctx.link.safelink ? 'on (no duplicated or lost packets)' : 'off (old firmware)'],
      ['ACK rate', `${Math.round(ctx.link.ackRate * 100)} %`],
      ['Avg. retransmissions', ctx.link.avgRetries.toFixed(2)],
    ],
    'Every byte of telemetry rides in radio ACKs. A poor link shows up as stale or missing values in every other check, so fix it first: move closer, change channel away from busy Wi-Fi, or replace the dongle.');
}

export function checkFirmware(ctx) {
  const { info } = ctx;
  const details = [
    ['Device', info.deviceType ?? 'UNKNOWN (firmware did not report it)'],
    ['Firmware', info.firmware ?? 'UNKNOWN'],
    ['CRTP protocol', String(info.protocolVersion)],
  ];
  if (ctx.cpuId) details.push(['CPU id', ctx.cpuId]);
  if (ctx.stabilizer?.estimator !== undefined) {
    details.push(['Estimator', ESTIMATORS[ctx.stabilizer.estimator] ?? `type ${ctx.stabilizer.estimator}`]);
  }
  if (ctx.stabilizer?.controller !== undefined) {
    details.push(['Controller', CONTROLLERS[ctx.stabilizer.controller] ?? `type ${ctx.stabilizer.controller}`]);
  }
  const consoleProblems = (ctx.console ?? []).filter((l) => CONSOLE_PROBLEM.test(l));
  if (consoleProblems.length) {
    details.push(['Console', `${consoleProblems.length} line(s) mention a problem, e.g. "${consoleProblems[0].slice(0, 80)}"`]);
  }
  let status = Status.PASS;
  let summary = info.deviceType ?? 'Crazyflie';
  if (ctx.selftest === undefined) {
    details.push(['Boot self-test', 'not reported by this firmware']);
  } else {
    details.push(['Boot self-test', ctx.selftest ? 'passed' : 'FAILED']);
    if (!ctx.selftest) {
      status = Status.FAIL;
      summary = 'Boot self-test failed';
    }
  }
  return result('firmware', 'Platform & firmware', status, summary, details,
    'At power-up the firmware tests its sensors and radio. A failed self-test means a component did not initialise. The console output in cfclient names the part; reboot once, and if it persists the drone needs repair.');
}

export function checkBattery(ctx) {
  const v = ctx.telemetry.get('pm.vbat');
  if (v === undefined) return result('battery', 'Battery', Status.NA, 'pm.vbat not available');
  const state = ctx.telemetry.get('pm.state');
  const stateLabel = state === undefined ? 'UNKNOWN' : (PM_STATES[state] ?? `state ${state}`);
  const status = v >= THRESHOLDS.batteryPassV ? Status.PASS : v >= THRESHOLDS.batteryFailV ? Status.WARN : Status.FAIL;
  const advice = status === Status.PASS ? 'Charged enough to fly'
    : status === Status.WARN ? 'Low: short flights only, charge soon' : 'Too low to fly: charge or swap the battery';
  const details = [['Voltage (at rest)', `${v.toFixed(2)} V`], ['Power state', stateLabel]];
  if (state === 1 || state === 2) details.push(['Note', 'On USB power: voltage reflects the charger, not the pack']);
  return result('battery', 'Battery', status, `${v.toFixed(2)} V. ${advice}`, details,
    `1S LiPo: 4.2 V full, about 3.7 V nominal. Under hover load the voltage sags several tenths of a volt, so a pack below ${THRESHOLDS.batteryFailV} V at rest reaches the low-voltage cut-off almost immediately in flight.`);
}

export function checkSupervisor(ctx) {
  const bits = ctx.telemetry.get('supervisor.info');
  if (bits === undefined) {
    return result('supervisor', 'Supervisor state', Status.NA, 'supervisor.info not available in this firmware');
  }
  const flags = decodeSupervisor(bits);
  const set = (label) => flags.find((f) => f.label === label)?.set;
  const problems = [];
  if (set('is tumbled')) problems.push('upside down / tumbled');
  if (set('is locked')) problems.push('LOCKED: must be power-cycled');
  if (set('is crashed')) problems.push('crash detected');
  if (set('deck fault')) problems.push('deck fault: a deck reported a hardware fault');
  const autoArm = set('auto arm');
  const details = [
    ['Raw bitfield', `0x${bits.toString(16).padStart(4, '0')}`],
    ['Active flags', flags.filter((f) => f.set).map((f) => f.label).join(', ') || 'none'],
    ['Arming', autoArm
      ? 'auto-arm (brushed behaviour)'
      : 'explicit arm request required (brushless behaviour: your flight code must arm)'],
  ];
  let status = Status.PASS;
  let summary = set('can be armed') || set('is armed') ? 'Ready: pre-flight checks passed' : 'Not ready to arm';
  if (!set('can be armed') && !set('is armed')) status = Status.WARN;
  if (problems.length) {
    status = Status.FAIL;
    summary = problems.join('; ');
  }
  return result('supervisor', 'Supervisor state', status, summary, details,
    'The supervisor is the firmware state machine that decides whether motors may run. Locked and crashed states only clear with a reboot. A deck fault means a mounted deck failed its hardware check. On a Crazyflie 2.1 Brushless, "can be armed" without "is armed" is normal on the ground: arming happens only when your flight script asks for it.');
}

/** The firmware's power-up pin check (deck_info.c checkPeriphAndGpioConflicts). */
export const DECK_CONFLICT_LINE = /conflicts with a previously enumerated deck driver/i;

const FLOW_DECKS = ['bcFlow2', 'bcFlow'];
/** Height readings from here up are outliers to the firmware (zranger2.c RANGE_OUTLIER_LIMIT). */
const FLOW_RANGE_LIMIT_MM = 5000;
/** The height sensor's own driver flag: the Flow deck driver starts it first (flowdeck_v1v2.c). */
const FLOW_LASER = Object.freeze({ bcFlow2: 'bcZRanger2', bcFlow: 'bcZRanger' });
const FLOW_RESEAT = 'Switch off, reseat the deck (pins straight, fully in), switch on.';
const FLOW_SWAP = 'Still failing? Try it on another drone: that tells a bad deck from a bad connector.';

/**
 * What exactly is the matter with the Flow deck, from what the drone reports:
 *   1. the deck's ID chip (1-wire memory), read at power-up: is a deck connected at all?
 *   2. deck.bcZRanger2 (v1: bcZRanger): did its laser height sensor answer?
 *   3. deck.bcFlow2 (v1: bcFlow): did its floor camera answer with the right chip id?
 * flowdeck_v1v2.c starts 2 and then 3 and sets each flag on its own, so a deck with
 * one broken sensor shows which. The firmware starts no deck at all when any deck's ID
 * chip is unreadable or two decks conflict (deck_info.c). Same in 2024.10.2 and 2025.02.
 *
 * @param {{decks, deckInventory, console}} src a session or a check context
 * @returns {{code, ok, summary, fix, rows}} ok: both sensors started. rows: what was found, for a card
 */
export function flowDeckState(src) {
  const flags = new Map((src.decks ?? []).map((d) => [d.name, d]));
  const on = (n) => !!flags.get(n)?.value;
  const unread = (n) => !!flags.get(n)?.error;
  const inv = src.deckInventory?.decks ?? null;
  const chip = inv?.find((d) => d.ok && FLOW_DECKS.includes(d.name));
  const badChip = chip ? null : inv?.find((d) => !d.ok && (!d.name || FLOW_DECKS.includes(d.name)));
  const name = FLOW_DECKS.find(on) ?? chip?.name ?? 'bcFlow2';
  const laser = FLOW_LASER[name];
  const camOn = on(name);
  const laserKnown = flags.has(laser) && !unread(laser);
  const laserOn = laserKnown && on(laser);

  const sensor = (known, ok) => (!known ? 'not known' : ok ? 'answered at power-up' : 'NO answer at power-up');
  const rows = [
    ['Deck ID chip', chip ? `found: ${deckLabel(chip.name)}, rev ${chip.revision ?? '?'}`
      : badChip ? `answers, but unreadable (${badChip.problem})`
        : !inv ? 'could not be read'
          : `no signal (${inv.length ? `${inv.length} other deck${inv.length > 1 ? 's' : ''} found` : 'no deck found at all'})`],
    ['Height sensor (laser)', sensor(laserKnown, laserOn)],
    ['Floor camera', sensor(flags.has(name) && !unread(name), camOn)],
  ];
  const out = (code, summary, fix = '') => ({
    code, ok: code === 'ok', summary, fix, rows: fix ? [...rows, ['What to do', fix]] : rows,
  });
  const anyStarted = [...flags.values()].some((d) => d.value);
  const selftest = ' The drone also fails its power-up self-test because of it.';

  if (!src.decks) return out('unknown', 'This firmware does not report its decks, so the Flow deck cannot be checked');
  if (camOn) {
    if (laserKnown && !laserOn) {
      return out('laser', 'Flow deck detected, but its height sensor is not working (the floor camera is)',
        `Check for dirt or damage on the small laser sensor. ${FLOW_RESEAT} ${FLOW_SWAP}${selftest}`);
    }
    return out('ok', 'Flow deck detected, height sensor and floor camera both started');
  }
  if (unread(name)) {
    return out('unread', 'Flow deck not checked: the radio could not read its state',
      'This says nothing about the deck. Move closer, then press Disconnect and Connect.');
  }
  if (chip) {
    if (!flags.has(name)) return out('nodriver', 'Flow deck detected, but this firmware has no driver for it', 'Update the drone\'s firmware with cfclient.');
    const otherBad = inv.find((d) => !d.ok);
    const conflict = pinConflicts(inv).length > 0 || (src.console ?? []).some((l) => DECK_CONFLICT_LINE.test(l));
    if (!anyStarted && (otherBad || conflict)) {
      const culprit = !otherBad ? 'two decks conflict' : `${otherBad.name ? `the ${deckLabel(otherBad.name)}` : 'another deck'} has an unreadable ID chip`;
      return out('blocked', `Flow deck detected, but the drone started no decks because ${culprit}`,
        'The Flow deck itself may be fine. Switch off, take the other decks off, switch on and check again.');
    }
    if (laserOn) {
      return out('camera', 'Flow deck detected, but its floor camera is not working (the height sensor is)',
        `${FLOW_RESEAT} ${FLOW_SWAP}${selftest}`);
    }
    return out('dead', laserKnown ? 'Flow deck detected, but neither of its sensors answers' : 'Flow deck detected, but its floor camera does not answer',
      `${FLOW_RESEAT} ${FLOW_SWAP}${selftest}`);
  }
  if (badChip) {
    return out('unreadable', `${badChip.name ? 'Flow deck' : 'A deck'} detected, but its ID chip is unreadable${anyStarted ? '' : ', so the drone started no decks'}`,
      `${badChip.name ? '' : 'It may be the Flow deck. '}Usually a poor contact. ${FLOW_RESEAT} ${FLOW_SWAP}`);
  }
  if (!inv) {
    return out('unsure', 'Flow deck not running, and its ID chip could not be read: missing and broken look the same',
      `Press Disconnect and Connect to read it again. If it stays: ${FLOW_RESEAT}`);
  }
  return out('absent', 'No Flow deck detected: no signal from its ID chip',
    `If it is fitted, it has no contact or was added after power-up. ${FLOW_RESEAT} ${FLOW_SWAP}`);
}

export function checkDecks(ctx) {
  const inv = ctx.deckInventory;
  const params = new Map((ctx.decks ?? []).map((d) => [d.name, d.value]));
  const expected = ctx.expectedDecks ?? [];
  const flow = flowDeckState(ctx);
  // Either version of the Flow deck will do.
  const has = (set, e) => set.has(e) || (FLOW_DECKS.includes(e) && FLOW_DECKS.some((f) => set.has(f)));
  const conflictLine = (ctx.console ?? []).find((l) => DECK_CONFLICT_LINE.test(l));
  const why = 'Each deck carries a small memory with its name, revision and the connector pins it drives; the firmware reads them at power-up to start the deck drivers. A deck that is missing or unreadable is usually badly seated (bent or misaligned pins) or was fitted after power-up: decks are only read at power-up. If two decks drive the same pin, the firmware starts no deck at all.';
  if (!inv?.decks) {
    // No identity memories (the read failed): the drivers' parameters only.
    if (!ctx.decks) return result('decks', 'Decks', Status.NA, 'Firmware exposes no deck information');
    const started = startedDecks(ctx.decks).map(deckLabel);
    const running = new Set(ctx.decks.filter((d) => d.value).map((d) => d.name));
    const missing = expected.filter((e) => !has(running, e));
    return result('decks', 'Decks', missing.length ? Status.FAIL : started.length ? Status.PASS : Status.WARN,
      missing.length ? `Not running: ${missing.map(deckLabel).join(', ')}` : started.length ? `${started.length} deck driver(s) started` : 'No deck drivers started',
      [['Started', started.join(', ') || 'none'], ['Deck memories', inv?.error ? `not readable: ${inv.error}` : 'not read']], why);
  }
  const problems = [];
  const warnings = [];
  const details = [];
  for (const d of inv.decks) {
    const label = d.name ? deckLabel(d.name) : `Unknown deck ${d.vid?.toString(16) ?? '?'}:${d.pid?.toString(16) ?? '?'}`;
    if (!d.ok) {
      problems.push(`${label}: memory unreadable`);
      details.push([label, `memory unreadable (${d.problem}): reseat the deck`]);
      continue;
    }
    let driver;
    if (!d.name || !params.has(d.name)) {
      driver = 'no driver for it in this firmware';
      warnings.push(`${label}: no driver in this firmware`);
    } else if (FLOW_DECKS.includes(d.name) && ['laser', 'camera', 'dead', 'unread'].includes(flow.code)) {
      driver = { laser: 'height sensor NOT working', camera: 'floor camera NOT working', dead: 'sensors NOT answering', unread: 'state not read' }[flow.code];
      (flow.code === 'unread' ? warnings : problems).push(flow.summary);
    } else if (params.get(d.name)) {
      driver = 'driver running';
    } else {
      driver = 'driver NOT started';
      problems.push(`${label}: driver not started`);
    }
    const pins = pinsDriven(d.usedPins).map((x) => `${x.pin.split(' ')[0]}${x.high ? '' : ' (pull-down)'}`);
    details.push([label, [`rev ${d.revision ?? '?'}`, driver, pins.length ? `drives ${pins.join(', ')}` : 'no pins listed'].join(' · ')]);
  }
  for (const c of pinConflicts(inv.decks)) problems.push(`${c.decks.join(' and ')} both drive ${c.pin}`);
  if (conflictLine) problems.push('the firmware found a pin conflict at power-up and started no deck');
  // An unreadable deck is already listed as that: it is not missing.
  const fitted = new Set(inv.decks.map((d) => d.name).filter(Boolean));
  const missing = expected.filter((e) => !has(fitted, e));
  if (missing.length) problems.push(`missing: ${missing.map(deckLabel).join(', ')}`);
  if (!inv.decks.length) details.push(['Found', 'no decks']);
  if (expected.length) details.push(['Expected', expected.map(deckLabel).join(', ')]);
  if (conflictLine) details.push(['Console', conflictLine]);
  const names = inv.decks.filter((d) => d.ok).map((d) => deckLabel(d.name));
  const status = problems.length ? Status.FAIL : warnings.length ? Status.WARN : inv.decks.length ? Status.PASS : Status.WARN;
  const summary = problems.length ? problems.join('; ')
    : warnings.length ? warnings.join('; ')
      : inv.decks.length ? `${inv.decks.length} on the board: ${names.join(', ')}` : 'No decks on the board';
  return result('decks', 'Decks on the board', status, summary, details, why);
}

export function checkImu(ctx) {
  const t0 = ctx.imuStart;
  const ax = ctx.telemetry.since('acc.x', t0);
  const ay = ctx.telemetry.since('acc.y', t0);
  const az = ctx.telemetry.since('acc.z', t0);
  const gx = ctx.telemetry.since('gyro.x', t0);
  const gy = ctx.telemetry.since('gyro.y', t0);
  const gz = ctx.telemetry.since('gyro.z', t0);
  const n = Math.min(ax.length, ay.length, az.length);
  if (n < 5) return result('imu', 'IMU (accelerometer + gyro)', Status.NA, 'Not enough IMU samples received');
  const accMag = mean(Array.from({ length: n }, (_, i) => Math.hypot(ax[i], ay[i], az[i])));
  const m = Math.min(gx.length, gy.length, gz.length);
  const gyroMag = m ? mean(Array.from({ length: m }, (_, i) => Math.hypot(gx[i], gy[i], gz[i]))) : NaN;
  const roll = ctx.telemetry.get('stabilizer.roll');
  const pitch = ctx.telemetry.get('stabilizer.pitch');

  const accStatus = Math.abs(accMag - 1) <= THRESHOLDS.accMagTolG ? Status.PASS : Status.FAIL;
  const gyroStatus = Number.isNaN(gyroMag) ? Status.NA
    : gyroMag <= THRESHOLDS.gyroWarnDps ? Status.PASS : gyroMag <= THRESHOLDS.gyroFailDps ? Status.WARN : Status.FAIL;
  const levelStatus = roll === undefined || pitch === undefined ? Status.NA
    : Math.max(Math.abs(roll), Math.abs(pitch)) <= THRESHOLDS.levelWarnDeg ? Status.PASS : Status.WARN;
  const status = worst(accStatus, gyroStatus, levelStatus);

  const details = [
    ['|acceleration|', `${accMag.toFixed(3)} g (expect 1.000 ± ${THRESHOLDS.accMagTolG})`],
    ['|angular rate|', Number.isNaN(gyroMag) ? 'n/a' : `${gyroMag.toFixed(2)} °/s (expect < ${THRESHOLDS.gyroWarnDps})`],
  ];
  if (levelStatus !== Status.NA) details.push(['Roll / pitch', `${roll.toFixed(1)}° / ${pitch.toFixed(1)}°`]);
  const summary = status === Status.PASS ? 'Still and level, sensors consistent'
    : accStatus === Status.FAIL ? 'Accelerometer does not read 1 g at rest'
      : gyroStatus !== Status.PASS ? 'Gyro reads rotation while still'
        : 'Not level';
  return result('imu', 'IMU (accelerometer + gyro)', status, summary, details,
    'At rest the accelerometer sees only gravity (1 g) and the gyro about 0 °/s. Rotation read while still usually means the drone was moved while it booted: the gyro bias is measured at power-up, so reboot it on a flat table and leave it alone for 3 s. A wrong |a| points to a damaged sensor or a drone that was touched during the test.');
}


/**
 * Controller gains against the firmware defaults. A changed gain is not a fault,
 * but it is the first thing to rule out when a drone that flew yesterday flies
 * badly today, and it survives until the drone is switched off.
 * ctx.tune: Map name -> {value, def}
 */
export function checkTuning(ctx) {
  const why = 'Gains written from this page (or cfclient, or a script) stay in the drone until it is switched off, and Aerostack2 does not reset them when it connects. A changed gain is fine if it was intended; otherwise switch the drone off and on to restore the defaults.';
  const entries = [...(ctx.tune ?? new Map()).entries()].filter(([, t]) => Number.isFinite(t.value));
  if (!entries.length) return result('tuning', 'Controller gains', Status.NA, 'Gains not read', [], why);
  const withDefault = entries.filter(([, t]) => Number.isFinite(t.def));
  if (!withDefault.length) {
    return result('tuning', 'Controller gains', Status.NA, 'This firmware does not report default values',
      [['Gains read', String(entries.length)]], why);
  }
  const close = (a, b) => Math.abs(a - b) <= 1e-6 * Math.max(1, Math.abs(a), Math.abs(b));
  const changed = withDefault.filter(([, t]) => !close(t.value, t.def));
  const fmt = (v) => (Number.isInteger(v) ? String(v) : Number(v.toPrecision(5)).toString());
  if (!changed.length) {
    return result('tuning', 'Controller gains', Status.PASS, `All ${withDefault.length} gains at firmware defaults`,
      [['Compared', `${withDefault.length} PID gains and limits`]], why);
  }
  return result('tuning', 'Controller gains', Status.WARN,
    `${changed.length} gain${changed.length > 1 ? 's' : ''} changed from the firmware default`,
    changed.slice(0, 8).map(([name, t]) => [name, `${fmt(t.value)} (default ${fmt(t.def)})`])
      .concat(changed.length > 8 ? [['…', `${changed.length - 8} more`]] : []),
    why);
}

/**
 * What the selected flight setup needs from the drone, as far as the drone can tell.
 * ctx.setup: a SETUPS entry (setups.js)
 */
export function checkSetup(ctx) {
  const s = ctx.setup;
  if (!s) return result('setup', 'Flight setup', Status.NA, 'No setup selected');
  const fitted = (ctx.decks ?? []).filter((d) => d.value).map((d) => d.name);
  const hasFlow = FLOW_DECKS.some((d) => fitted.includes(d));
  const est = ctx.stabilizer?.estimator;
  const estName = est === undefined ? 'unknown' : (ESTIMATORS[est] ?? `type ${est}`);
  const details = [
    ['Aerostack2', `${s.as2.config}, namespace ${s.as2.namespace}, estimator plugin ${s.as2.estimator}`],
    ['Start with', s.as2.start],
  ];
  const title = `Setup: ${s.label}`;
  if (s.id === 'flow') {
    const why = 'With raw odometry the drone flies on its own Kalman estimate, built from the Flow deck\'s height and floor-motion sensors. Without the deck it has no position at all. The firmware selects the Kalman filter at power-up because the Flow deck driver requires it (flowdeck_v1v2.c); Aerostack2 also selects it when it connects.';
    const flow = flowDeckState(ctx);
    const rows = [...flow.rows];
    if (flow.ok) {
      const mm = ctx.telemetry?.get('range.zrange');
      const squal = ctx.telemetry?.get('motion.squal');
      rows.push(['Reading now', `${Number.isFinite(mm) ? `height ${(mm / 10).toFixed(1)} cm` : 'no height yet'}, ${Number.isFinite(squal) ? `floor texture ${Math.round(squal)} (low is normal on the floor)` : 'no camera data yet'}`]);
    }
    details.unshift(...rows, ['Estimator now', estName]);
    if (!flow.ok) {
      const unknown = ['unknown', 'unread'].includes(flow.code);
      return result('setup', title, unknown ? Status.WARN : Status.FAIL, flow.summary, details, why);
    }
    const mm = ctx.telemetry?.get('range.zrange');
    if (mm >= FLOW_RANGE_LIMIT_MM) {
      return result('setup', title, Status.WARN, `Flow deck detected, but its height reading is impossible (${(mm / 1000).toFixed(1)} m on the floor)`, details,
        `${why} The laser sees nothing to measure: clean it and check that nothing covers it.`);
    }
    if (est !== 2) {
      return result('setup', title, Status.WARN, `Flow deck fitted, but the estimator is ${estName}`, details,
        `${why} Something changed stabilizer.estimator after power-up. Aerostack2 sets Kalman when it connects; a cflib script may not.`);
    }
    return result('setup', title, Status.PASS, 'Flow deck: both sensors started, Kalman filter running', details,
      `${why} Started is not the same as measuring well: run the Flow deck test below before flying.`);
  }
  // OptiTrack: the drone cannot see Motive; check what it can, and how level it sits.
  const why = 'Aerostack2\'s mocap_pose plugin reads the rigid body from the arena\'s OptiTrack stream and sends it to the drone. It takes its reference (earth to map) from the first OptiTrack frame, tilt included, so Aerostack2 must start with the drone level; the mission refuses more than 5 degrees. This page cannot see Motive: tick the checklist below.';
  const roll = ctx.telemetry?.get('stabilizer.roll');
  const pitch = ctx.telemetry?.get('stabilizer.pitch');
  const tilt = Number.isFinite(roll) && Number.isFinite(pitch) ? Math.max(Math.abs(roll), Math.abs(pitch)) : undefined;
  details.unshift(['Rigid body', `"${s.as2.rigidBody}" in Motive (exact name)`]);
  if (tilt !== undefined) details.push(['Level now', `${tilt.toFixed(1)}° (Aerostack2 needs < ${s.as2.maxTiltDeg}° when it starts)`]);
  if (hasFlow) details.push(['Note', 'A Flow deck is fitted: the drone\'s filter will fuse it with the OptiTrack pose']);
  details.push(['Estimator now', `${estName} (Aerostack2 selects Kalman when it connects)`]);
  if (tilt !== undefined && tilt > s.as2.maxTiltDeg) {
    return result('setup', title, Status.WARN, `Not level (${tilt.toFixed(1)}°): Aerostack2 would take a tilted reference`, details, why);
  }
  return result('setup', title, Status.PASS, 'Level and ready for Aerostack2 to take the OptiTrack reference', details, why);
}

/** The setup's hands-on checklist as a result; ticks: boolean per item. */
export function checklistResult(setup, ticks = []) {
  const items = setup?.checklist ?? [];
  const done = items.filter((_, i) => ticks[i]).length;
  const status = !items.length ? Status.NA : done === items.length ? Status.PASS : Status.PENDING;
  return result('checklist', `${setup?.label ?? ''} checklist`, status,
    done === items.length ? 'All confirmed' : `${done} of ${items.length} confirmed`,
    items.map((text, i) => [ticks[i] ? '✓' : '·', text]),
    'Things only a person can check. They are part of the report, so the next team knows what was confirmed.');
}

export function motorsNotTested() {
  return result('motors', 'Motors & propellers', Status.NA, 'Not tested one by one here',
    [['Why not', 'A per-motor test spins one motor at a time near hands'], ['Instead', 'Run the propeller test in cfclient with an instructor'],
      ['All four together', 'Take off (Flow deck setup) shows whether the drone holds a hover']],
    'A motor and propeller test needs the propellers clear, an explicit arm request on the Brushless, and someone watching. That is a job for cfclient with an instructor, not a web page. Note also that the firmware\'s built-in propeller test does not spin brushless motors unless health.propTestPWMRatio is configured.');
}

// --------------------------------------------------------------------------
// Guided (interactive) tests: evaluated continuously while the student acts.


export function evalRangerTest(ctx, t0, now) {
  const dirs = RANGER_DIRS.filter((d) => ctx.telemetry.has(`range.${d}`));
  if (!dirs.length) return result('ranger', 'Multi-ranger', Status.NA, 'No multi-ranger variables (deck not fitted?)');
  const covered = {};
  for (const d of dirs) {
    const s = ctx.telemetry.since(`range.${d}`, t0);
    covered[d] = s.some((v) => v > 0 && v < THRESHOLDS.rangerNearMm);
  }
  const done = dirs.filter((d) => covered[d]);
  const details = dirs.map((d) => [d, `${covered[d] ? '✓ responded' : '… waiting'} (now ${ctx.telemetry.get(`range.${d}`) ?? '-'} mm)`]);
  const why = 'Each of the five time-of-flight sensors must see a near object. A sensor that never reads close is blocked, damaged or not initialised. Obstacle avoidance silently loses that direction.';
  if (done.length === dirs.length) return result('ranger', 'Multi-ranger', Status.PASS, `All ${dirs.length} sensors respond`, details, why);
  if (now - t0 > THRESHOLDS.rangerTimeoutMs) {
    return result('ranger', 'Multi-ranger', Status.FAIL,
      `No response from: ${dirs.filter((d) => !covered[d]).join(', ')}`, details, why);
  }
  return result('ranger', 'Multi-ranger', Status.RUNNING,
    `Hold your hand about 5 cm from each sensor in turn (${done.length}/${dirs.length} done)`, details, why);
}

// --------------------------------------------------------------------------

export function overall(results) {
  return worst(...results.map((r) => (r.status === Status.RUNNING || r.status === Status.PENDING ? Status.NA : r.status)));
}

export function reportText(results, meta) {
  const icon = { pass: 'PASS', warn: 'WARN', fail: 'FAIL', na: 'N/A ', pending: '... ', running: '... ' };
  const lines = [
    'Crazyflie pre-flight diagnostics',
    `Date: ${meta.date}`,
    `Drone: ${meta.device ?? 'UNKNOWN'} | firmware ${meta.firmware ?? 'UNKNOWN'} | ${meta.uri}`,
    ...(meta.setup ? [`Setup: ${meta.setup}`] : []),
    `Overall: ${icon[overall(results)].trim()}`,
    '',
  ];
  for (const r of results) {
    lines.push(`[${icon[r.status]}] ${r.title}: ${r.summary}`);
    for (const [k, v] of r.details) lines.push(`        ${k}: ${v}`);
  }
  return lines.join('\n');
}
