// Simulated Crazyradio + Crazyflie, used for (a) the page's Demo mode and
// (b) automated tests of the full protocol stack without hardware.
//
// FakeCrazyradioDevice implements the subset of the WebUSB USBDevice API that
// crazyradio.js uses. SimFirmware answers CRTP the way the firmware source
// describes it (platform, log, param incl. writes and default values, console).
// Both are models: passing tests here proves the client is self-consistent and
// survives loss and duplication. It does not replace a test against a real drone
// (see dev/hardware.html).

import { Port, encodePacket, parseHeader, writeValue, MAX_PAYLOAD, readValue, decodeHoverSetpoint, crc32, MemType } from './crtp.js';
import { DECK_PIDS, DECK_PINS, DECK_OW_BYTES } from './decks.js';

// ---------------------------------------------------------------- deck memories
// Each simulated deck gets a 1-wire identity memory built to the firmware's
// deck_memory_format.md. Revisions and driven pins are made up but plausible (the
// deck drives its sensor's outputs: SPI MISO, I2C SDA pulled low, UART RX lines).
// The LED ring's is the example in that document, except the header checksum: the
// document prints 0x44, but the firmware's own check gives 0xB1 for those bytes.
const pinBits = (pushPull = [], pullDown = []) => {
  const idx = (name) => DECK_PINS.findIndex((p) => p.startsWith(`${name} `) || p === name);
  let v = 0;
  for (const n of pushPull) v |= (1 << idx(n)) | (1 << (16 + idx(n)));
  for (const n of pullDown) v |= 1 << idx(n);
  return v >>> 0;
};
const SIM_DECK_OW = Object.freeze({
  bcFlow2: { rev: 'B', pins: pinBits(['MISO'], ['SDA']) },
  bcMultiranger: { rev: 'B', pins: pinBits([], ['SDA']) },
  bcLedRing: { rev: 'b', pins: 0 },
  bcAI: { rev: 'A', pins: pinBits(['RX1', 'RX2']) },
  bcLighthouse4: { rev: 'C', pins: pinBits(['RX1']) },
  bcZRanger2: { rev: 'A', pins: pinBits([], ['SDA']) },
  bcTestDeck: { rev: 'X', pins: pinBits(['RX2']) }, // only in the conflict scenario
});

/** A deck's 1-wire memory image (deck_memory_format.md). corrupt flips a header bit. */
export function owImage(name, revision, usedPins = 0, corrupt = false) {
  const pid = Number(Object.keys(DECK_PIDS).find((k) => DECK_PIDS[k] === name) ?? 0);
  const head = [0xeb, usedPins & 0xff, (usedPins >>> 8) & 0xff, (usedPins >>> 16) & 0xff, (usedPins >>> 24) & 0xff, pid ? 0xbc : 0, pid];
  head.push(crc32(Uint8Array.from(head)) & 0xff);
  const text = (t) => [...t].map((c) => c.charCodeAt(0));
  const elements = [1, name.length, ...text(name), 2, revision.length, ...text(revision)];
  const kv = [0, elements.length, ...elements];
  kv.push(crc32(Uint8Array.from(kv)) & 0xff);
  const out = new Uint8Array(DECK_OW_BYTES);
  out.set([...head, ...kv]);
  if (corrupt) out[3] ^= 0x5a;
  return out;
}

/** The deck memory's info section (deck_memory.c, version 3): the AI deck's ESP32 and GAP8. */
function deckMemImage(deckOrder, s) {
  const out = new Uint8Array(1 + 4 * 2 * 0x20);
  out[0] = 3;
  deckOrder.forEach((name, d) => {
    if (name !== 'bcAI') return;
    ['esp', 'gap8'].forEach((mem, slot) => {
      const o = 1 + (d * 2 + slot) * 0x20;
      out[o] = 1 | 2 | (s.aiBootloader === mem ? 64 : 0); // valid, started (driver up), bootloader active
      out.set([...mem].map((c) => c.charCodeAt(0)), o + 0x0e);
    });
  });
  return out;
}

const ease = (x) => (1 - Math.cos(Math.PI * Math.min(1, Math.max(0, x)))) / 2;

const LOG_TYPE_CODE = { uint8_t: 1, uint16_t: 2, uint32_t: 3, int8_t: 4, int16_t: 5, int32_t: 6, float: 7 };
const PARAM_TYPE_CODE = { int8_t: 0x00, int16_t: 0x01, int32_t: 0x02, float: 0x06, uint8_t: 0x08, uint16_t: 0x09, uint32_t: 0x0a };
const SIZE = { int8_t: 1, uint8_t: 1, int16_t: 2, uint16_t: 2, int32_t: 4, uint32_t: 4, float: 4 };
const ENOENT = 2;
const DEG = Math.PI / 180;

// Supervisor timing, firmware 2024.10.2 supervisor.c / platform_defaults.h.
const WDT_LEVEL_OUT_MS = 500; // COMMANDER_WDT_TIMEOUT_STABILIZE
const WDT_SHUTDOWN_MS = 2000; // COMMANDER_WDT_TIMEOUT_SHUTDOWN
const IS_FLYING_HYSTERESIS_MS = 2000; // IS_FLYING_HYSTERESIS_THRESHOLD
const LANDING_TIMEOUT_MS = 3000;
const MOTORS_RUN = new Set(['ready', 'flying', 'levelOut', 'landed']); // supervisorAreMotorsAllowedToRun
const G = 9.81;
const wrapPi = (a) => ((((a + Math.PI) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)) - Math.PI;

// ---------------------------------------------------------------- demo flight
// The route of mission_autofly.py (project_crazyflie_brushless), for the demo only:
// take off 0.7 m, forward 0.5 m, up 0.2 m, one full circle to the right (radius
// 0.5 m, clockwise seen from above, facing along the path, 0.5 m/s), down 0.2 m,
// back 0.5 m, land. Moves at 0.2 m/s with the script's 1 s pauses. Positions are
// relative to the take-off spot and heading: [forward, left, up], metres.
const DEMO_SPEED = 0.2;
const DEMO_CIRCLE = Object.freeze({ centre: [0.5, -0.5, 0.9], r: 0.5, speed: 0.5 });
const DEMO_SPINUP = 'Armed: props spinning';
const DEMO_ROUTE = (() => {
  const legs = [];
  let at = [0, 0, 0];
  const pause = (phase, T) => legs.push({ phase, T, from: at, to: at });
  const move = (phase, to) => {
    legs.push({ phase, T: Math.hypot(...to.map((v, i) => v - at[i])) / DEMO_SPEED, from: at, to });
    at = to;
  };
  pause(DEMO_SPINUP, 1);
  move('Taking off', [0, 0, 0.7]);
  pause('Hovering', 1);
  move('Forward 0.5 m', [0.5, 0, 0.7]);
  pause('Hovering', 1);
  move('Up 0.2 m', [0.5, 0, 0.9]);
  pause('Hovering', 1);
  legs.push({ phase: 'Circle', T: (2 * Math.PI * DEMO_CIRCLE.r) / DEMO_CIRCLE.speed, from: at, to: at, circle: true });
  move('Down 0.2 m', [0.5, 0, 0.7]);
  pause('Hovering', 1);
  move('Back 0.5 m', [0, 0, 0.7]);
  move('Landing', [0, 0, 0]);
  return Object.freeze(legs);
})();
/** Length of the demo route, s. */
export const DEMO_ROUTE_S = DEMO_ROUTE.reduce((a, l) => a + l.T, 0);
// Each leg starts and stops smoothly, so the drone tilts as it speeds up and slows down.

/** Take off straight up to h (m) and hover until told to land (the OptiTrack demo take-off). */
export function hoverRouteAt(t, h) {
  const up = h / DEMO_SPEED;
  if (t < 1) return { pos: [0, 0, 0], yaw: 0, phase: DEMO_SPINUP, done: false };
  if (t < 1 + up) return { pos: [0, 0, h * ease((t - 1) / up)], yaw: 0, phase: 'Taking off', done: false };
  return { pos: [0, 0, h], yaw: 0, phase: 'Hovering', done: false };
}

/** Pose on the demo route t seconds after its start: {pos, yaw (rad, relative), phase, done}. */
export function demoRouteAt(t) {
  let t0 = 0;
  for (const leg of DEMO_ROUTE) {
    if (t < t0 + leg.T) {
      const k = ease((t - t0) / leg.T);
      if (leg.circle) {
        const { centre, r } = DEMO_CIRCLE;
        const a = Math.PI / 2 - 2 * Math.PI * k; // mission_autofly.py: clockwise, seen from above
        return { pos: [centre[0] + r * Math.cos(a), centre[1] + r * Math.sin(a), centre[2]], yaw: a - Math.PI / 2, phase: leg.phase, done: false };
      }
      return { pos: leg.from.map((v, i) => v + (leg.to[i] - v) * k), yaw: 0, phase: leg.phase, done: false };
    }
    t0 += leg.T;
  }
  return { pos: [0, 0, 0], yaw: 0, phase: 'Landed', done: true };
}

/** Resolve after the event loop ran other tasks (not throttled like a timer). */
function macrotask() {
  return new Promise((resolve) => {
    const ch = new MessageChannel();
    ch.port1.onmessage = () => {
      ch.port1.close();
      resolve();
    };
    ch.port2.postMessage(0);
  });
}

/** Small seeded PRNG so test runs are reproducible. */
export function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// Default gains from crazyflie-firmware platform_defaults_cf21bl.h (Brushless)
// and platform_defaults_cf2.h (2.x brushed).
const GAINS = {
  brushless: {
    rate: { roll: [200, 400, 2.5], pitch: [200, 400, 2.5], yaw: [120, 16.7, 0] },
    att: { roll: [6, 3, 0], pitch: [6, 3, 0], yaw: [6, 1, 0.35] },
    vel: { vx: [25, 1, 0], vy: [25, 1, 0], vz: [25, 15, 0] },
    pos: { x: [2, 0, 0], y: [2, 0, 0], z: [2, 0.5, 0] },
    thrustBase: 30000,
  },
  brushed: {
    rate: { roll: [250, 500, 2.5], pitch: [250, 500, 2.5], yaw: [120, 16.7, 0] },
    att: { roll: [6, 3, 0], pitch: [6, 3, 0], yaw: [6, 1, 0.35] },
    vel: { vx: [25, 1, 0], vy: [25, 1, 0], vz: [25, 15, 0] },
    pos: { x: [2, 0, 0], y: [2, 0, 0], z: [2, 0.5, 0] },
    thrustBase: 36000,
  },
};

export const SCENARIOS = Object.freeze({
  brushless: {
    deviceType: 'Crazyflie 2.1 Brushless', firmware: '2025.02 (simulated)', protocol: 12, gains: 'brushless',
    vbat: 3.97, pmState: 0, supervisorInfo: 0x0001, selftest: 1,
    decks: { bcFlow2: 1, bcMultiranger: 1, bcLighthouse4: 0, bcLedRing: 0, bcAI: 0 },
    gyroBias: 0.2, roll: 0.6, pitch: -0.4, yaw: 12, baro: true, actor: true, sway: true,
  },
  brushed: {
    deviceType: 'Crazyflie 2.1', firmware: '2025.02 (simulated)', protocol: 12, gains: 'brushed',
    vbat: 4.05, pmState: 0, supervisorInfo: 0x000f, selftest: 1,
    decks: { bcFlow2: 1, bcMultiranger: 0, bcLighthouse4: 0, bcLedRing: 1, bcAI: 1 },
    gyroBias: 0.1, roll: 0.2, pitch: 0.3, yaw: -35, baro: true, actor: true, sway: true,
  },
  // crazy01 as measured on 2026-11-30 in its OptiTrack setup: no Flow deck, so the
  // firmware auto-selected the complementary estimator at power-up.
  brushlessMocap: {
    deviceType: 'Crazyflie 2.1 Brushless', firmware: '2024.10.2 (simulated)', protocol: 8, gains: 'brushless',
    vbat: 4.02, pmState: 0, supervisorInfo: 0x0001, selftest: 1, estimator: 1,
    decks: { bcFlow2: 0, bcMultiranger: 1, bcLighthouse4: 0, bcLedRing: 0, bcAI: 0 },
    gyroBias: 0.1, roll: 0.4, pitch: 0.4, yaw: 3, baro: true, actor: true, sway: true,
  },
  faulty: {
    deviceType: 'Crazyflie 2.1 Brushless', firmware: '2025.02 (simulated)', protocol: 12, gains: 'brushless',
    vbat: 3.52, pmState: 0, supervisorInfo: (1 << 5) | (1 << 11), selftest: 0,
    decks: { bcFlow2: 0, bcMultiranger: 1, bcLighthouse4: 0, bcLedRing: 0, bcAI: 0 },
    gyroBias: 14, roll: 9, pitch: 2, yaw: 80, baro: false, actor: false, sway: false,
    // A gain someone changed and forgot about.
    changed: { 'pid_rate.roll_kp': 320 },
    // The Multi-ranger's identity memory reads back wrong: a badly seated deck.
    owCorrupt: ['bcMultiranger'],
    console: ['IMU: BMI088 gyro self-test [FAIL]'],
  },
});

const BOOT_CONSOLE = (s) => [
  'SYS: ----------------------------',
  `SYS: ${s.deviceType} is up and running!`,
  'SYS: Build (simulated) clean',
  `DECK_CORE: ${Object.values(s.decks).filter(Boolean).length + (s.extraDecks?.length ?? 0)} deck(s) found`,
  ...(s.deckConflict
    ? ['DECK_INFO: ERROR: Driver Gpio usage conflicts with a previously enumerated deck driver. No decks will be initialized!']
    : Object.entries(s.decks).filter(([, v]) => v).map(([k]) => `DECK_CORE: ${k} [OK]`)),
  ...(s.decks.bcAI && !s.deckConflict ? ['AIDECK: AI-deck will become access point'] : []),
  'IMU: BMI088 accel and gyro [OK]',
  ...(s.console ?? []),
  'EEPROM: I2C connection [OK].',
  'ESTKALMAN: State out of bounds, resetting',
  `SUPERVISOR: ${s.supervisorInfo & 1 ? 'Can be armed' : 'Can not be armed'}`,
];

export class SimFirmware {
  constructor(scenario = SCENARIOS.brushless, { rand = Math.random, fillerLog = 300, fillerParam = 150, now = () => performance.now() } = {}) {
    this.s = scenario;
    this.rand = rand;
    this.now = now;
    this.t0 = now();
    this.queue = [];
    this.blocks = new Map();
    this.logToc = this._buildLogToc(fillerLog);
    this.paramToc = this._buildParamToc(fillerParam);
    this.logCrc = 0x1234abcd ^ this.logToc.length;
    this.paramCrc = 0x0badf00d ^ this.paramToc.length;
    this.writes = [];
    this.consoleSent = false;
    /**
     * Supervisor and height model, created by the first flight packet (arm, setpoint,
     * emergency stop). Until then the scenario's fixed supervisorInfo is reported,
     * so diagnostics see exactly the scenario.
     */
    this.sup = null;
    /** Demo hook: the simulated student moves the drone only while this says so. */
    this.actorActive = () => true;
    /** Where a hand holds the drone (m, estimator frame); moveHand() moves it smoothly. */
    this.hand = { from: [0, 0, 0], to: [0, 0, 0], t0: 0, ms: 1 };
    this.estOrigin = [0, 0];
    this.mems = this._buildMemories();
  }

  /** Decks physically on the connectors, in enumeration order. */
  _decksPresent() {
    return [...Object.entries(this.s.decks).filter(([, v]) => v).map(([k]) => k), ...(this.s.extraDecks ?? [])];
  }

  _buildMemories() {
    const order = this._decksPresent();
    const mems = [{ type: MemType.EEPROM, size: 8192, data: new Uint8Array(8192) }];
    order.filter((name) => !(this.s.owSilent ?? []).includes(name)).forEach((name) => {
      const info = SIM_DECK_OW[name] ?? { rev: 'A', pins: 0 };
      mems.push({ type: MemType.OW, size: DECK_OW_BYTES, data: owImage(name, info.rev, info.pins, (this.s.owCorrupt ?? []).includes(name)) });
    });
    if (order.includes('bcAI')) mems.push({ type: MemType.DECK_MEM, size: 0x10000000, data: deckMemImage(order, this.s) });
    return mems.map((m, id) => ({ ...m, id, serial: Array.from({ length: 8 }, (_, i) => (id * 37 + i * 11 + 0x28) & 0xff) }));
  }

  /** A person moves the drone to `to` = [x, y, z] (m) over `seconds` (demo, tests). */
  moveHand(to, seconds = 1.5) {
    this.hand = { from: this._hand(), to: [...to], t0: this.now(), ms: Math.max(1, seconds * 1000) };
  }

  _hand(now = this.now()) {
    const h = this.hand;
    const k = ease((now - h.t0) / h.ms);
    return h.from.map((v, i) => v + (h.to[i] - v) * k);
  }

  _handMoving(now = this.now()) {
    return now - this.hand.t0 < this.hand.ms;
  }

  // ------------------------------------------------------------ flight model
  // A model of the parts of supervisor.c / supervisor_state_machine.c the page
  // relies on: arming, the commander watchdog (level out at 0.5 s, cut at 2 s),
  // landing timeout, and the latched emergency stop that locks until reboot.

  _supervisor() {
    if (this.sup) return this.sup;
    const bits = this.s.supervisorInfo;
    const tumbled = (bits & 0x20) !== 0;
    const autoArm = (bits & 0x04) !== 0;
    const armed = ((bits & 0x02) !== 0 || autoArm) && !tumbled;
    const now = this.now();
    this.sup = {
      state: tumbled ? 'notPassed' : (bits & 0x10) ? 'flying' : armed ? 'ready' : 'passed',
      armed, autoArm, tumbled, estop: false,
      extraBits: bits & ~0xff, // e.g. deck fault (bit 11)
      lastThrustAt: (bits & 0x10) ? now : 0,
      landedAt: 0,
      setpoint: null, // {type: 'hover'|'stop', z, at}
      x: 0, y: 0, z: 0, vz: 0, vx: 0, vy: 0, yaw: 0, motors: 0, last: now, // yaw: turned since take-off, deg
      demo: null, // the demo route in progress (startDemoFlight)
    };
    return this.sup;
  }

  /**
   * Demo only: take off and fly mission_autofly.py's route by itself, the way the
   * onboard high-level commander flies an uploaded trajectory: it needs no setpoints
   * from the page, so the page's flight rules stay as they are. Land and STOP work.
   * Returns false when the drone cannot arm now (or has no Flow deck to fly by).
   */
  startDemoFlight({ timeScale = 1, hover = 0, mocap = false } = {}) {
    // hover > 0: straight up to that height, then hover until landDemoFlight().
    // mocap: the position comes from OptiTrack (through Aerostack2), so no Flow deck is needed.
    const sup = this._supervisor();
    this._stepFlight();
    if ((!mocap && !this.s.decks.bcFlow2) || (sup.state !== 'passed' && sup.state !== 'ready') || sup.demo) return false;
    const t = (this.now() - this.t0) / 1000;
    sup.armed = true;
    sup.demo = { t0: this.now(), timeScale, yaw0: (this.attitude(t).yaw + sup.yaw) * DEG, x0: sup.x, y0: sup.y, landFrom: null, phase: DEMO_SPINUP, hover, mocap };
    this._stepFlight();
    return true;
  }

  /** Demo route: straight down from where it is, then disarm (before the climb: just disarm). */
  landDemoFlight() {
    const d = this.sup?.demo;
    if (!d || d.landFrom) return;
    const t = ((this.now() - d.t0) / 1000) * d.timeScale;
    const r = this._demoRel(d, t);
    if (r.phase === DEMO_SPINUP) {
      this.sup.demo = null;
      this.sup.armed = false;
      return;
    }
    d.landFrom = { t, pos: r.pos, yaw: r.yaw };
  }

  /** What the demo route is doing now, or null when none is flying. */
  get demoFlightPhase() {
    return this.sup?.demo?.phase ?? null;
  }

  /** 'hover' (the OptiTrack take-off) or 'route' (mission_autofly.py's route), or null. */
  get demoFlightKind() {
    const d = this.sup?.demo;
    return d ? (d.hover ? 'hover' : 'route') : null;
  }

  _demoRel(d, t) {
    if (!d.landFrom) return d.hover ? hoverRouteAt(t, d.hover) : demoRouteAt(t);
    const { t: tl, pos, yaw } = d.landFrom;
    const T = Math.max(0.5, pos[2] / DEMO_SPEED);
    const k = ease((t - tl) / T);
    return { pos: [pos[0], pos[1], pos[2] * (1 - k)], yaw, phase: 'Landing', done: t - tl >= T };
  }

  /** Demo route pose in the estimator's world frame: {xyz, yawW, phase, done}. */
  _demoWorld(d, t) {
    const r = this._demoRel(d, t);
    const c = Math.cos(d.yaw0);
    const s = Math.sin(d.yaw0);
    const [f, l, u] = r.pos;
    return { ...r, xyz: [d.x0 + f * c - l * s, d.y0 + f * s + l * c, u], yawW: d.yaw0 + r.yaw };
  }

  /**
   * Attitude, yaw rate and specific force along the demo route at t (s since boot):
   * the tilt that produces the route's acceleration (thrust along body z), so the
   * drone leans into the circle and pitches as it speeds up and slows down.
   */
  _demoKinematics(t) {
    const d = this.sup?.demo;
    if (!d) return null;
    if (this._kin?.t === t && this._kin.d === d) return this._kin.k;
    const tr = ((this.t0 + t * 1000 - d.t0) / 1000) * d.timeScale;
    const h = 0.03 * d.timeScale; // route time step for the finite differences
    const [a, b, c] = [-h, 0, h].map((dt) => this._demoWorld(d, Math.max(0, tr + dt)));
    const dtReal = h / d.timeScale;
    const acc = [0, 1, 2].map((i) => (c.xyz[i] - 2 * b.xyz[i] + a.xyz[i]) / (dtReal * dtReal));
    const cy = Math.cos(b.yawW);
    const sy = Math.sin(b.yawW);
    const fwd = cy * acc[0] + sy * acc[1];
    const left = -sy * acc[0] + cy * acc[1];
    const up = G + acc[2];
    const k = {
      roll: -Math.atan2(left, up) / DEG, // into the turn: right side down turning right
      pitch: -Math.atan2(fwd, up) / DEG, // legacy sign: nose up positive, so speeding up is negative
      yaw: wrapPi(b.yawW) / DEG,
      yawRate: wrapPi(c.yawW - a.yawW) / (2 * dtReal) / DEG,
      fz: Math.hypot(acc[0], acc[1], up) / G,
    };
    this._kin = { t, d, k };
    return k;
  }

  _flightPacket(port, channel, d, reply) {
    const sup = this._supervisor();
    this._stepFlight();
    if (port === Port.LOCALIZATION && channel === 1 && d[0] === 3) sup.estop = true;
    else if (port === Port.PLATFORM && channel === 0 && d[0] === 1) {
      // supervisorRequestArming: arming only from "pre-flight checks passed".
      const doArm = d[1] === 1;
      let ok = true;
      if (doArm !== sup.armed) {
        if (doArm && sup.state !== 'passed') ok = false;
        else sup.armed = doArm;
      }
      reply([1, ok ? 1 : 0]);
    } else if (port === Port.COMMANDER_GENERIC && channel === 0) {
      if (sup.state === 'locked') return;
      const hover = decodeHoverSetpoint(d);
      if (hover) sup.setpoint = { type: 'hover', z: hover.z, vx: hover.vx, vy: hover.vy, yawrate: hover.yawrate, at: this.now() };
      else if (d[0] === 0) sup.setpoint = { type: 'stop', z: 0, at: this.now() };
    }
    this._stepFlight();
  }

  /** Advance the supervisor state machine and the height to now. */
  _stepFlight() {
    const sup = this.sup;
    if (!sup) return;
    const now = this.now();
    const dt = Math.min(1, Math.max(0, (now - sup.last) / 1000)); // exact for the lag, clamped at the floor for the fall
    sup.last = now;
    // The demo route flies like an onboard trajectory: its setpoint never ages.
    const d = sup.demo;
    const pose = d ? this._demoWorld(d, ((now - d.t0) / 1000) * d.timeScale) : null;
    if (d) d.phase = pose.phase;
    const age = pose || sup.setpoint?.planner ? 0 : sup.setpoint ? now - sup.setpoint.at : Infinity;
    const hoverCmd = !pose && sup.setpoint?.type === 'hover' && age <= WDT_SHUTDOWN_MS;
    if (MOTORS_RUN.has(sup.state) && ((hoverCmd && (sup.setpoint.z > 0.02 || sup.z > 0.02)) || (pose && pose.xyz[2] > 0.02))) {
      sup.lastThrustAt = now;
    }
    const isFlying = sup.lastThrustAt > 0 && now - sup.lastThrustAt < IS_FLYING_HYSTERESIS_MS;
    const from = sup.state;
    const to = (state) => {
      sup.state = state;
      if (state === 'landed') sup.landedAt = now;
      if (!MOTORS_RUN.has(state)) sup.armed = false;
      if (state === 'passed' && sup.autoArm) {
        sup.armed = true;
        sup.state = 'ready';
      }
    };
    switch (from) {
      case 'notPassed':
      case 'passed':
      case 'ready':
        if (sup.estop) to('locked');
        else if (from === 'notPassed' && !sup.tumbled) to('passed');
        else if (from === 'passed' && sup.armed) to('ready');
        else if (from === 'ready' && !sup.armed) to('passed');
        else if (from === 'ready' && isFlying) to('flying');
        break;
      case 'flying':
      case 'levelOut':
        if (sup.estop || age > WDT_SHUTDOWN_MS) to('locked'); // via "exception: free fall"
        // transitionsWarningLevelOut: from level-out only back to flying or to locked,
        // never to landed or reset (supervisor_state_machine.c).
        else if (from === 'flying' && !sup.armed) to('passed'); // via reset
        else if (from === 'flying' && age > WDT_LEVEL_OUT_MS) to('levelOut');
        else if (from === 'levelOut' && age <= WDT_LEVEL_OUT_MS) to('flying');
        else if (from === 'flying' && !isFlying) to('landed');
        break;
      case 'landed':
        if (!sup.armed || now - sup.landedAt > LANDING_TIMEOUT_MS) to('passed');
        else if (isFlying) to('flying');
        break;
      default: // locked: only a reboot leaves it
        break;
    }
    // Height: the hover controller holds the setpoint (level-out keeps the height
    // mode); without thrust the drone falls. The demo route sets the pose itself.
    const run = MOTORS_RUN.has(sup.state);
    const g = GAINS[this.s.gains ?? 'brushless'];
    if (sup.demo && !run) sup.demo = null; // STOP, or anything else that cut the motors
    if (sup.demo) {
      [sup.x, sup.y, sup.z] = pose.xyz;
      sup.vz = 0;
      if (pose.done) {
        sup.demo = null;
        sup.armed = false; // touched down: the mission disarms
        sup.z = 0;
        // A stopped onboard planner still hands the commander a (zero) setpoint every
        // cycle (crtp_commander_high_level.c), so its watchdog does not fire after
        // the flight: without this the drone would go to "locked" after landing.
        sup.setpoint = { type: 'stop', z: 0, at: now, planner: true }; // renewed until someone sends another
      }
    } else if (run && hoverCmd) {
      sup.z += (sup.setpoint.z - sup.z) * (1 - Math.exp(-dt / 0.35));
      sup.vz = 0;
      // Velocities in the drone's own directions; type 5 turns clockwise for a positive yaw rate.
      const k = 1 - Math.exp(-dt / 0.2);
      sup.vx += ((sup.setpoint.vx ?? 0) - sup.vx) * k;
      sup.vy += ((sup.setpoint.vy ?? 0) - sup.vy) * k;
      sup.yaw -= (sup.setpoint.yawrate ?? 0) * dt;
      const h = (this.attitude((now - this.t0) / 1000).yaw + sup.yaw) * DEG;
      sup.x += (sup.vx * Math.cos(h) - sup.vy * Math.sin(h)) * dt;
      sup.y += (sup.vx * Math.sin(h) + sup.vy * Math.cos(h)) * dt;
    } else {
      sup.vz -= 9.81 * dt;
      sup.z += sup.vz * dt;
      sup.vx = 0;
      sup.vy = 0;
    }
    if (sup.z <= 0) {
      sup.z = 0;
      sup.vz = 0;
    }
    const idle = this.s.gains === 'brushed' ? 0 : 7000; // CONFIG_MOTORS_DEFAULT_IDLE_THRUST (cf21bl)
    if (!run) sup.motors = 0;
    else if (sup.demo && sup.z > 0.005) sup.motors = Math.round(g.thrustBase * (this._demoKinematics((now - this.t0) / 1000)?.fz ?? 1));
    else if (hoverCmd && (sup.z > 0.01 || sup.setpoint.z > 0.02)) sup.motors = g.thrustBase;
    else sup.motors = sup.armed ? idle : 0;
  }

  _supervisorInfo() {
    const sup = this.sup;
    let info = sup.extraBits;
    if (sup.state === 'passed') info |= 0x01;
    if (sup.armed) info |= 0x02;
    if (sup.autoArm) info |= 0x04;
    if (MOTORS_RUN.has(sup.state)) info |= 0x08;
    if (sup.state === 'flying' || sup.state === 'levelOut') info |= 0x10;
    if (sup.tumbled) info |= 0x20;
    if (sup.state === 'locked') info |= 0x40;
    return info;
  }

  _buildLogToc(filler) {
    const v = [];
    const add = (group, name, ctype) => v.push({ group, name, ctype });
    add('pm', 'vbat', 'float');
    add('pm', 'state', 'int8_t');
    add('pm', 'batteryLevel', 'uint8_t');
    add('supervisor', 'info', 'uint16_t');
    add('radio', 'rssi', 'uint8_t');
    for (const a of ['x', 'y', 'z']) add('acc', a, 'float');
    for (const a of ['x', 'y', 'z']) add('gyro', a, 'float');
    for (const a of ['roll', 'pitch', 'yaw']) add('stabilizer', a, 'float');
    for (const a of ['x', 'y', 'z']) add('stateEstimate', a, 'float');
    for (const m of ['m1', 'm2', 'm3', 'm4']) add('motor', m, 'uint16_t');
    if (this.s.baro) add('baro', 'pressure', 'float');
    if (this.s.decks.bcFlow2) {
      add('range', 'zrange', 'uint16_t');
      add('motion', 'deltaX', 'int16_t');
      add('motion', 'deltaY', 'int16_t');
      add('motion', 'squal', 'uint8_t');
      add('motion', 'shutter', 'uint16_t');
      add('motion', 'maxRaw', 'uint8_t');
    }
    if (this.s.decks.bcMultiranger) {
      for (const d of ['front', 'back', 'left', 'right', 'up']) add('range', d, 'uint16_t');
    }
    for (let i = 0; i < filler; i++) add('simfill', `v${i}`, i % 2 ? 'float' : 'uint16_t');
    return v.map((e, id) => ({ ...e, id }));
  }

  _buildParamToc(filler) {
    const p = [];
    const add = (group, name, ctype, value, ro = false) => p.push({ group, name, ctype, value, def: value, ro });
    // As deck_info.c: a pin conflict or one unreadable identity memory, and no deck starts.
    // flowFault ('laser', 'camera', 'both'): that sensor did not answer (flowdeck_v1v2.c).
    const { flowFault, owSilent = [] } = this.s;
    const none = this.s.deckConflict || (this.s.owCorrupt ?? []).length > 0;
    const starts = (deck, present) => (none || owSilent.includes(deck) ? 0 : present);
    for (const [deck, present] of Object.entries(this.s.decks)) {
      if ((this.s.noDriver ?? []).includes(deck)) continue;
      const broken = deck === 'bcFlow2' && (flowFault === 'camera' || flowFault === 'both');
      add('deck', deck, 'uint8_t', broken ? 0 : starts(deck, present), true);
    }
    if (!('bcZRanger2' in this.s.decks)) {
      const broken = flowFault === 'laser' || flowFault === 'both';
      add('deck', 'bcZRanger2', 'uint8_t', broken ? 0 : starts('bcFlow2', this.s.decks.bcFlow2 ?? 0), true);
    }
    if (this.s.decks.bcFlow2) add('motion', 'disable', 'uint8_t', 0);
    add('system', 'selftestPassed', 'int8_t', flowFault ? 0 : this.s.selftest, true);
    add('cpu', 'id0', 'uint32_t', 0x0031003a, true);
    add('cpu', 'id1', 'uint32_t', 0x3236510f, true);
    add('cpu', 'id2', 'uint32_t', 0x34363833, true);
    add('stabilizer', 'estimator', 'uint8_t', this.s.estimator ?? 2);
    add('stabilizer', 'controller', 'uint8_t', 1);
    add('stabilizer', 'stop', 'uint8_t', 0);
    const g = GAINS[this.s.gains ?? 'brushless'];
    for (const [ax, [kp, ki, kd]] of Object.entries(g.rate)) {
      add('pid_rate', `${ax}_kp`, 'float', kp);
      add('pid_rate', `${ax}_ki`, 'float', ki);
      add('pid_rate', `${ax}_kd`, 'float', kd);
      add('pid_rate', `${ax}_kff`, 'float', 0);
    }
    add('pid_rate', 'rateFiltEn', 'int8_t', 0);
    for (const ax of ['omx', 'omy', 'omz']) add('pid_rate', `${ax}FiltCut`, 'float', 20);
    for (const [ax, [kp, ki, kd]] of Object.entries(g.att)) {
      add('pid_attitude', `${ax}_kp`, 'float', kp);
      add('pid_attitude', `${ax}_ki`, 'float', ki);
      add('pid_attitude', `${ax}_kd`, 'float', kd);
      add('pid_attitude', `${ax}_kff`, 'float', 0);
    }
    add('pid_attitude', 'yawMaxDelta', 'float', 0);
    add('pid_attitude', 'attFiltEn', 'int8_t', 0);
    add('pid_attitude', 'attFiltCut', 'float', 15);
    for (const [ax, [kp, ki, kd]] of Object.entries(g.vel)) {
      add('velCtlPid', `${ax}Kp`, 'float', kp);
      add('velCtlPid', `${ax}Ki`, 'float', ki);
      add('velCtlPid', `${ax}Kd`, 'float', kd);
      add('velCtlPid', `${ax}KFF`, 'float', 0);
    }
    for (const [ax, [kp, ki, kd]] of Object.entries(g.pos)) {
      add('posCtlPid', `${ax}Kp`, 'float', kp);
      add('posCtlPid', `${ax}Ki`, 'float', ki);
      add('posCtlPid', `${ax}Kd`, 'float', kd);
      add('posCtlPid', `${ax}Kff`, 'float', 0);
    }
    add('posCtlPid', 'thrustBase', 'uint16_t', g.thrustBase);
    add('posCtlPid', 'thrustMin', 'uint16_t', 20000);
    add('posCtlPid', 'rLimit', 'float', 20);
    add('posCtlPid', 'pLimit', 'float', 20);
    for (const ax of ['x', 'y', 'z']) add('posCtlPid', `${ax}VelMax`, 'float', 1);
    add('motorPowerSet', 'enable', 'uint8_t', 0);
    for (const m of ['m1', 'm2', 'm3', 'm4']) add('motorPowerSet', m, 'uint16_t', 0);
    add('health', 'startPropTest', 'uint8_t', 0);
    add('kalman', 'resetEstimation', 'uint8_t', 0);
    add('ring', 'effect', 'uint8_t', 6);
    add('led', 'bitmask', 'uint8_t', 0); // onboard LEDs (drivers/src/led.c): bit 7 overrides the sequencer
    for (let i = 0; i < filler; i++) add('simfill', `p${i}`, 'float', i * 0.5);
    const out = p.map((e, id) => ({ ...e, id }));
    for (const [name, value] of Object.entries(this.s.changed ?? {})) {
      const el = out.find((e) => `${e.group}.${e.name}` === name);
      if (el) el.value = value;
    }
    return out;
  }

  /** The simulated drone's attitude (degrees, firmware conventions) at time t (s). */
  attitude(t) {
    const s = this.s;
    if (!s.sway) return { roll: s.roll, pitch: s.pitch, yaw: s.yaw, rates: [0, 0, 0] };
    // A drone resting on a hand: slow sway that stays inside the at-rest
    // thresholds (|gyro| < 3 deg/s, tilt < 5 deg), so demo diagnoses still pass.
    const w = [2 * Math.PI * 0.11, 2 * Math.PI * 0.07, 2 * Math.PI * 0.03];
    const A = [2.2, 1.8, 7];
    return {
      roll: s.roll + A[0] * Math.sin(w[0] * t),
      pitch: s.pitch + A[1] * Math.sin(w[1] * t + 1),
      yaw: s.yaw + A[2] * Math.sin(w[2] * t),
      // Body rates (deg/s): roll rate, right-handed pitch rate (= -legacy pitch rate), yaw rate.
      rates: [A[0] * w[0] * Math.cos(w[0] * t), -A[1] * w[1] * Math.cos(w[1] * t + 1), A[2] * w[2] * Math.cos(w[2] * t)],
    };
  }

  /** Model of what each sensor would read at time t (seconds since boot). */
  value(name, t) {
    const n = (sigma) => (this.rand() - 0.5) * 2 * sigma;
    const s = this.s;
    const sup = this.sup;
    if (name === 'range.zrange' && (s.flowFault === 'laser' || s.flowFault === 'both')) return 0;
    if (sup) {
      // Under the flight model the drone sits on the floor or flies: no hands on it.
      switch (name) {
        case 'supervisor.info': return this._supervisorInfo();
        case 'stateEstimate.x': return sup.x + 0.01 * Math.sin(t / 3) + n(0.002);
        case 'stateEstimate.y': return sup.y + 0.01 * Math.cos(t / 4) + n(0.002);
        case 'range.zrange': return Math.max(0, Math.round(22 + sup.z * 1000 + n(2)));
        case 'stateEstimate.z': return (s.decks.bcFlow2 || sup.demo?.mocap ? sup.z : 0) + n(0.002);
        case 'motor.m1': case 'motor.m2': case 'motor.m3': case 'motor.m4':
          return sup.motors ? Math.max(0, Math.round(sup.motors * (1 + n(0.03)))) : 0;
        case 'motion.deltaX': case 'motion.deltaY': return sup.z > 0.05 ? Math.round(n(2)) : 0;
        default: break;
      }
      const k = sup.demo ? this._demoKinematics(t) : null;
      if (k) {
        switch (name) {
          case 'stabilizer.roll': return k.roll + n(0.05);
          case 'stabilizer.pitch': return k.pitch + n(0.05);
          case 'stabilizer.yaw': return k.yaw + n(0.05);
          case 'gyro.x': case 'gyro.y': return n(0.4);
          case 'gyro.z': return k.yawRate + n(0.3);
          // In flight the accelerometer feels only the thrust, along body z.
          case 'acc.x': case 'acc.y': return n(0.01);
          case 'acc.z': return k.fz + n(0.01);
          default: break;
        }
      }
    }
    const acting = s.actor && !sup && this.actorActive();
    const cyc = (period, phase = 0) => ((t + phase) % period) / period;
    const att = this.attitude(t);
    const P = att.pitch * DEG;
    const R = att.roll * DEG;
    switch (name) {
      case 'pm.vbat': return s.vbat - 0.0004 * t + n(0.004);
      case 'pm.state': return s.pmState;
      case 'pm.batteryLevel': return Math.max(0, Math.min(100, Math.round((s.vbat - 3.0) / 1.1 * 100)));
      case 'supervisor.info': return s.supervisorInfo;
      case 'radio.rssi': return Math.round(38 + n(4));
      // Specific force at rest, body frame. Legacy pitch P is nose-up positive:
      // acc = (sin P, cos P sin R, cos P cos R) in g.
      case 'acc.x': return Math.sin(P) + n(0.01);
      case 'acc.y': return Math.cos(P) * Math.sin(R) + n(0.01);
      case 'acc.z': return Math.cos(P) * Math.cos(R) + n(0.01);
      case 'gyro.x': return att.rates[0] + s.gyroBias + n(0.3);
      case 'gyro.y': return att.rates[1] + n(0.3);
      case 'gyro.z': return att.rates[2] + n(0.3);
      case 'stabilizer.roll': return att.roll + n(0.05);
      case 'stabilizer.pitch': return att.pitch + n(0.05);
      case 'stabilizer.yaw': return wrapPi((att.yaw + (sup?.yaw ?? 0)) * DEG) / DEG + n(0.05);
      case 'stateEstimate.x':
      case 'stateEstimate.y': {
        // The Flow deck integrates what its camera sees; a broken one sees nothing.
        const i = name.endsWith('x') ? 0 : 1;
        const moved = s.flowBroken ? 0 : this._hand()[i] - this.estOrigin[i];
        return moved + 0.01 * (i ? Math.cos(t / 4) : Math.sin(t / 3)) + n(0.002);
      }
      case 'motion.squal': {
        if (s.flowBroken) return 0;
        // Out of focus on the table, texture seen once held up.
        return this.value('range.zrange', t) > 80 ? Math.round(55 + n(25)) : Math.round(Math.abs(n(3)));
      }
      case 'motion.shutter': return Math.round(1500 + n(120));
      case 'motion.maxRaw': return Math.round(s.flowBroken ? 2 : 140 + n(12));
      case 'stateEstimate.z': return (this.s.decks.bcFlow2 ? this.value('range.zrange', t) / 1000 : 0) + n(0.002);
      case 'motor.m1': case 'motor.m2': case 'motor.m3': case 'motor.m4': return 0;
      case 'baro.pressure': return 1012.4 + n(0.05);
      case 'range.zrange': {
        const hz = this._hand()[2];
        if (hz > 0.005) return Math.max(0, Math.round(22 + hz * 1000 + n(3)));
        if (!acting) return 22 + Math.round(n(2));
        // 12 s cycle: rest, lift to about 35 cm, set down.
        const c = cyc(12);
        const lift = c < 0.33 ? 0 : c < 0.66 ? (c - 0.33) / 0.33 : 1 - (c - 0.66) / 0.34;
        return Math.max(0, Math.round(22 + 330 * lift + n(3)));
      }
      case 'motion.deltaX':
      case 'motion.deltaY': {
        if (!s.flowBroken && this._handMoving()) return Math.round(n(8));
        if (!acting) return 0;
        const c = cyc(12);
        return c > 0.4 && c < 0.6 ? Math.round(n(6)) : 0;
      }
      case 'range.front': case 'range.back': case 'range.left': case 'range.right': case 'range.up': {
        const dirs = ['front', 'back', 'left', 'right', 'up'];
        const i = dirs.indexOf(name.split('.')[1]);
        if (acting && cyc(10, -i * 2) < 0.08) return 45 + Math.round(n(5));
        return 1800 + i * 300 + Math.round(n(10));
      }
      default: return name.endsWith('state') ? 0 : n(1);
    }
  }

  /** Handle one uplink CRTP packet (link bits already irrelevant here). */
  handle(bytes) {
    const { port, channel } = parseHeader(bytes[0]);
    const d = bytes.subarray(1);
    const reply = (payload) => this.queue.push(encodePacket(port, channel, payload));
    if (!this.consoleSent) this._sendConsole(BOOT_CONSOLE(this.s));

    if (port === Port.PLATFORM && channel === 1) {
      const str = (s) => [...s].map((c) => c.charCodeAt(0)).slice(0, MAX_PAYLOAD - 1);
      if (d[0] === 0) reply([0, this.s.protocol]);
      else if (d[0] === 1) reply([1, ...str(this.s.firmware)]);
      else if (d[0] === 2) reply([2, ...str(this.s.deviceType)]);
      return;
    }
    if ((port === Port.LOGGING || port === Port.PARAM) && channel === 0) {
      const toc = port === Port.LOGGING ? this.logToc : this.paramToc;
      if (d[0] === 3) {
        const crc = port === Port.LOGGING ? this.logCrc : this.paramCrc;
        const out = [3, toc.length & 0xff, toc.length >> 8, crc & 0xff, (crc >> 8) & 0xff, (crc >> 16) & 0xff, (crc >>> 24) & 0xff];
        if (port === Port.LOGGING) out.push(16, 128);
        reply(out);
      } else if (d[0] === 2) {
        const id = d[1] | (d[2] << 8);
        const el = toc[id];
        if (!el) {
          reply([2]);
          return;
        }
        const type = port === Port.LOGGING ? LOG_TYPE_CODE[el.ctype] : PARAM_TYPE_CODE[el.ctype] | (el.ro ? 0x40 : 0);
        const names = [...`${el.group}\0${el.name}\0`].map((c) => c.charCodeAt(0));
        reply([2, id & 0xff, id >> 8, type, ...names]);
      }
      return;
    }
    if (port === Port.PARAM && channel === 1) {
      const id = d[0] | (d[1] << 8);
      const el = this.paramToc[id];
      if (!el) reply([d[0], d[1], ENOENT]);
      else reply([d[0], d[1], 0, ...writeValue(el.ctype, el.value)]);
      return;
    }
    if (port === Port.PARAM && channel === 2) {
      // param_logic.c paramWriteProcess: unknown id -> [id, PARAM_NOT_FOUND];
      // read-only -> no reply at all; otherwise apply and echo the packet.
      const id = d[0] | (d[1] << 8);
      const el = this.paramToc[id];
      if (!el) {
        reply([d[0], d[1], ENOENT]);
        return;
      }
      if (el.ro) return;
      el.value = readValue(d, 2, el.ctype);
      if (el.group === 'kalman' && el.name === 'resetEstimation' && el.value) {
        const h = this._hand();
        this.estOrigin = [h[0], h[1]]; // the estimate restarts from zero where the drone is
      }
      this.writes.push([`${el.group}.${el.name}`, el.value]);
      reply([...d.subarray(0, 2 + SIZE[el.ctype])]);
      return;
    }
    if (port === Port.PARAM && channel === 3) {
      const cmd = d[0];
      const id = d[1] | (d[2] << 8);
      const el = this.paramToc[id];
      if ((cmd === 6 || cmd === 8) && !this.s.noDefaults) {
        if (!el || el.ro) reply([cmd, d[1], d[2], ENOENT]);
        else if (cmd === 6) reply([cmd, d[1], d[2], ...writeValue(el.ctype, el.def)]);
        else reply([cmd, d[1], d[2], 0, ...writeValue(el.ctype, el.def)]);
      }
      return;
    }
    if (port === Port.MEM) {
      this._memory(channel, d, reply);
      return;
    }
    if (port === Port.LOGGING && channel === 1) this._logControl(d, reply);
    else if ((port === Port.LOCALIZATION && channel === 1) || (port === Port.PLATFORM && channel === 0) ||
      port === Port.COMMANDER_GENERIC) {
      this._flightPacket(port, channel, d, reply);
    }
  }

  /** Memory port (crtp_mem.c): number, details, reads. Writes are not modelled: the page never sends them. */
  _memory(channel, d, reply) {
    const u32 = (v) => [v & 0xff, (v >>> 8) & 0xff, (v >>> 16) & 0xff, (v >>> 24) & 0xff];
    if (channel === 0 && d[0] === 1) {
      reply([1, this.mems.length]);
    } else if (channel === 0 && d[0] === 2) {
      const m = this.mems[d[1]];
      if (m) reply([2, d[1], m.type, ...u32(m.size), ...m.serial]);
    } else if (channel === 1) {
      const m = this.mems[d[0]];
      const addr = d[1] | (d[2] << 8) | (d[3] << 16) | (d[4] << 24);
      if (!m || addr + d[5] > m.data.length) {
        reply([d[0], ...d.subarray(1, 5), 5]); // EIO
        return;
      }
      reply([d[0], ...d.subarray(1, 5), 0, ...m.data.subarray(addr, addr + d[5])]);
    }
  }

  _sendConsole(lines) {
    this.consoleSent = true;
    const text = [...lines.map((l) => `${l}\n`).join('')].map((c) => c.charCodeAt(0));
    for (let i = 0; i < text.length; i += 29) this.queue.push(encodePacket(Port.CONSOLE, 0, text.slice(i, i + 29)));
  }

  _logControl(d, reply) {
    const cmd = d[0];
    const id = d[1];
    if (cmd === 5) {
      this.blocks.clear();
      reply([5, 0, 0]);
    } else if (cmd === 6) {
      if (this.blocks.has(id)) {
        reply([6, id, 17]); // EEXIST
        return;
      }
      const vars = [];
      // Entries of 3 bytes after [cmd, blockId]: [logType][var id u16 LE]
      for (let i = 2; i + 2 < d.length; i += 3) {
        const varId = d[i + 1] | (d[i + 2] << 8);
        const el = this.logToc[varId];
        if (!el) {
          reply([6, id, 2]); // ENOENT
          return;
        }
        vars.push(el);
      }
      this.blocks.set(id, { vars, period: 0, next: 0 });
      reply([6, id, 0]);
    } else if (cmd === 3) {
      const b = this.blocks.get(id);
      if (!b) {
        reply([3, id, 2]);
        return;
      }
      b.period = d[2] * 10;
      b.next = this.now();
      reply([3, id, 0]);
    } else if (cmd === 4) {
      const b = this.blocks.get(id);
      if (b) b.period = 0;
      reply([4, id, b ? 0 : 2]);
    } else if (cmd === 2) {
      const had = this.blocks.delete(id);
      reply([2, id, had ? 0 : 2]);
    }
  }

  /** Next downlink packet, emitting due log data first. */
  poll() {
    this._stepFlight();
    const now = this.now();
    for (const [id, b] of this.blocks) {
      if (b.period > 0 && now >= b.next) {
        b.next = Math.max(b.next + b.period, now - b.period);
        const t = (now - this.t0) / 1000;
        const ts = Math.floor(now - this.t0) & 0xffffff;
        const payload = [id, ts & 0xff, (ts >> 8) & 0xff, (ts >> 16) & 0xff];
        for (const el of b.vars) payload.push(...writeValue(el.ctype, this.value(`${el.group}.${el.name}`, t)));
        this.queue.push(encodePacket(Port.LOGGING, 2, payload));
      }
    }
    return this.queue.shift() ?? null;
  }
}

/** Minimal WebUSB USBDevice stand-in for a Crazyradio talking to simulated drones. */
export class FakeCrazyradioDevice {
  /**
   * @param {SimFirmware} firmware the drone this dongle talks to, at channel/datarate/address
   * @param {object} [o]
   * @param {{channel:number, datarate:number, address:number[], firmware:SimFirmware}[]} [o.drones] more
   *        full drones in the room, each with its own radio state (Multi mode)
   * @param {{channel:number, datarate:number, address:number[]}[]} [o.otherDrones] more drones in
   *        the room that only ACK (enough to be found by a scan)
   * @param {number[]} [o.unsupportedRates] data-rate codes the dongle rejects (0 = 250K)
   */
  constructor(firmware, { lossRate = 0, ackLossRate = 0, rand = Math.random, channel = 80, datarate = 2, address = [0xe7, 0xe7, 0xe7, 0xe7, 0xe7], latencyMs = 0, supportSafelink = true, drones = [], otherDrones = [], unsupportedRates = [] } = {}) {
    this.fw = firmware;
    this.otherDrones = otherDrones.map((d) => `${d.channel}|${d.datarate}|${d.address.join(',')}`);
    this.unsupportedRates = unsupportedRates;
    this.supportSafelink = supportSafelink;
    this.lossRate = lossRate;
    this.ackLossRate = ackLossRate;
    this.rand = rand;
    /**
     * Every drone this dongle can reach, the first being `firmware`. Each keeps its own
     * safelink state, as real drones do. `received`: every non-null packet that reached
     * that drone, for safety tests. `silent`: switched off (no ACK at all).
     */
    this.endpoints = [{ channel, datarate, address, firmware }, ...drones].map((d) => ({
      key: `${d.channel}|${d.datarate}|${d.address.join(',')}`,
      uri: `radio://0/${d.channel}/${['250K', '1M', '2M'][d.datarate]}/${d.address.map((b) => b.toString(16).toUpperCase().padStart(2, '0')).join('')}`,
      fw: d.firmware, safelink: false, expectUp: 0, pending: null, received: [], silent: false,
    }));
    this.radio = { channel: 2, datarate: 2, address: '' };
    this.latencyMs = latencyMs;
    this.productName = 'Crazyradio (simulated)';
    this.deviceVersionMajor = 0;
    this.deviceVersionMinor = 5;
    this.deviceVersionSubminor = 2;
    this.opened = false;
    this.configuration = null;
    this._out = null;
    this.duplicatesDropped = 0;
  }

  /** Every non-null packet that reached the first drone, for safety tests. */
  get received() {
    return this.endpoints[0].received;
  }

  /** The simulated drone at `uri` (radio://...), or undefined. */
  endpoint(uri) {
    return this.endpoints.find((e) => e.uri === uri.toUpperCase().replace('RADIO://', 'radio://'));
  }

  async open() { this.opened = true; }
  async selectConfiguration(v) { this.configuration = { configurationValue: v }; }
  async claimInterface() {}
  async releaseInterface() {}
  async close() { this.opened = false; }

  async controlTransferOut(setup, data) {
    if (setup.request === 0x03 && this.unsupportedRates.includes(setup.value)) return { status: 'stall' };
    if (setup.request === 0x01) this.radio.channel = setup.value;
    if (setup.request === 0x03) this.radio.datarate = setup.value;
    if (setup.request === 0x02) this.radio.address = [...data].join(',');
    return { status: 'ok', bytesWritten: data?.byteLength ?? 0 };
  }

  async transferOut(_ep, data) {
    this._out = Uint8Array.from(data);
    return { status: 'ok', bytesWritten: data.byteLength };
  }

  async transferIn() {
    // Always yield a real task, like USB I/O does: the radio loop polls without
    // pausing, so a microtask-only transfer would never let the page run.
    if (this.latencyMs) await new Promise((r) => setTimeout(r, this.latencyMs));
    else await macrotask();
    const pkt = this._out;
    this._out = null;
    const key = `${this.radio.channel}|${this.radio.datarate}|${this.radio.address}`;
    const ep = this.endpoints.find((e) => e.key === key && !e.silent);
    if (!ep && pkt && this.otherDrones.includes(key)) {
      return this._status(0x01, []); // another drone in the room ACKs
    }
    // Uplink lost in the air: the drone never saw it, so after ARC retries
    // the dongle reports no ACK (status 0x30 = 3 retransmissions, ACK bit clear).
    if (!pkt || !ep || this.rand() < this.lossRate) return this._status(0x30, []);
    const payload = this._droneReceive(ep, pkt);
    // ACK lost on the way back: the drone processed the packet but the host
    // never learns it, which is the case safelink exists to make harmless.
    if (this.rand() < this.ackLossRate) return this._status(0x30, []);
    return this._status(0x01, payload);
  }

  _status(byte, payload) {
    const out = new Uint8Array(1 + payload.length);
    out[0] = byte;
    out.set(payload, 1);
    return { status: 'ok', data: new DataView(out.buffer) };
  }

  _droneReceive(ep, pkt) {
    if (this.supportSafelink && !ep.safelink && pkt.length === 3 && pkt[0] === 0xff && pkt[1] === 0x05 && pkt[2] === 0x01) {
      ep.safelink = true;
      ep.expectUp = 0;
      ep.pending = null;
      return [0xff, 0x05, 0x01];
    }
    const isNull = (pkt[0] & 0xf3) === 0xf3;
    if (!isNull) ep.received.push(Uint8Array.from(pkt));
    if (!ep.safelink) {
      if (!isNull) ep.fw.handle(pkt);
      const out = ep.fw.poll();
      return out ? [...out] : [];
    }
    const up = (pkt[0] >> 3) & 1;
    const down = (pkt[0] >> 2) & 1;
    if (up === ep.expectUp) {
      if (!isNull) ep.fw.handle(pkt);
      ep.expectUp ^= 1;
    } else {
      this.duplicatesDropped += 1;
    }
    // The host flips its down bit once it has accepted our last payload; a
    // changed bit therefore acknowledges the pending downlink packet.
    if (ep.pending && ep.pending.tag !== down) ep.pending = null;
    if (!ep.pending) {
      const next = ep.fw.poll() ?? Uint8Array.of(0xf3);
      const bytes = Uint8Array.from(next);
      bytes[0] = (bytes[0] & 0xf3) | (down << 2);
      ep.pending = { bytes, tag: down };
    }
    return [...ep.pending.bytes];
  }
}

const hexBytes = (hex) => [0, 2, 4, 6, 8].map((i) => parseInt(hex.slice(i, i + 2), 16));

/**
 * The demo's room: besides the drone the single demo connects to, the course's usual
 * addresses (scanner.js) on their channels, each a full simulated drone, so a scan finds
 * them and Multi mode can watch them. Four swarm drones on channel 85 (E7E7E7E701..04;
 * CW2's config_real has the first three as drone0..2); their batteries differ so the
 * fleet view has something to say.
 */
export const ROOM = Object.freeze([
  { channel: 30, datarate: 2, address: 'E7E7E7E7E7', scenario: 'brushed', vbat: 4.08 },
  { channel: 85, datarate: 2, address: 'E7E7E7E701', scenario: 'brushless', vbat: 4.03 },
  { channel: 85, datarate: 2, address: 'E7E7E7E702', scenario: 'brushless', vbat: 3.86 },
  { channel: 85, datarate: 2, address: 'E7E7E7E703', scenario: 'brushless', vbat: 3.74 }, // half: flies, warns
  { channel: 85, datarate: 2, address: 'E7E7E7E704', scenario: 'brushless', vbat: 3.95 },
  { channel: 56, datarate: 2, address: 'E7E7E7E756', scenario: 'faulty' },
]);

/**
 * A simulated dongle in that room. The first drone (`main`, the single demo's) runs
 * `mainScenario`; the room's drones sit still on the floor.
 * @returns {FakeCrazyradioDevice}
 */
export function roomDevice(mainScenario = SCENARIOS.brushless, { main = { channel: 80, datarate: 2, address: 'E7E7E7E7E7' }, rand = Math.random, latencyMs = 1, firmware = {} } = {}) {
  const fw = new SimFirmware(mainScenario, { rand, ...firmware });
  fw.actorActive = () => false;
  const drones = ROOM.map((d) => {
    const f = new SimFirmware({ ...SCENARIOS[d.scenario], ...(d.vbat ? { vbat: d.vbat } : {}) }, { rand, ...firmware });
    f.actorActive = () => false;
    return { channel: d.channel, datarate: d.datarate, address: hexBytes(d.address), firmware: f };
  });
  return new FakeCrazyradioDevice(fw, { channel: main.channel, datarate: main.datarate, address: hexBytes(main.address), drones, latencyMs, rand });
}
