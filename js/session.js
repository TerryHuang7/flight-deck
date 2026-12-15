// One connection to one drone: dongle -> link -> drone -> telemetry, console,
// parameters and checks. Holds no DOM code, so tests drive it directly against
// the simulator (and dev/hardware.html against a real drone).
//
// Events (CustomEvent.detail):
//   stage      string        connection step: radio, link, platform, toc, params, telemetry
//   status     string        progress text while connecting
//   toc        {which, n, total, cached}
//   connected  info
//   telemetry  values        one log packet's {name: value}
//   console    line          one line of firmware console text
//   param      {name, value, source}   a parameter value was read, written or changed by the drone
//   linkerror  message
//   disconnected

import { Crazyradio, DataRate } from './crazyradio.js';
import { RadioLink } from './radiolink.js';
import { Crazyflie } from './crazyflie.js';
import { parseRadioUri } from './crtp.js';
import {
  Telemetry, LOG_PLAN, THRESHOLDS,
  checkLink, checkFirmware, checkBattery, checkSupervisor, checkDecks, checkImu, checkTuning, checkSetup,
  motorsNotTested, evalRangerTest,
} from './diagnostics.js';
import { tunedNames, bounds } from './tuning.js';
import { SafetyError } from './safety.js';
import { FlightControl } from './flight.js';
import { readDeckInventory } from './decks.js';

const CONSOLE_KEEP = 2000;

/**
 * How late telemetry arrives, from the drone's own timestamps. Every log packet
 * carries the drone's clock (ms since boot); arrival minus that clock is constant
 * plus any queueing delay. The smallest value seen is taken as "no delay", so the
 * rest is the extra delay: radio backlog or a busy page.
 */
export class DelayTracker {
  constructor(windowMs = 3000) {
    this.windowMs = windowMs;
    this.base = Infinity;
    this.samples = [];
    this.lastAt = 0;
  }

  add(droneMs, now = performance.now()) {
    const off = now - droneMs;
    // First sample, a faster one, or a jump (24-bit clock wrap after 4.7 h, reboot).
    if (off < this.base || off - this.base > 600000) this.base = off;
    this.samples.push([now, off - this.base]);
    while (this.samples.length && now - this.samples[0][0] > this.windowMs) this.samples.shift();
    this.lastAt = now;
  }

  /** 95th percentile of the extra delay over the window, ms (NaN without data). */
  p95() {
    if (!this.samples.length) return NaN;
    const d = this.samples.map(([, x]) => x).sort((a, b) => a - b);
    return d[Math.min(d.length - 1, Math.floor(d.length * 0.95))];
  }
}

export class DiagnosticSession extends EventTarget {
  /**
   * @param {object} opts
   * @param {USBDevice} opts.device WebUSB device (real, bridged or simulated)
   * @param {string} opts.uri radio URI, e.g. radio://0/80/2M/E7E7E7E7E7
   * @param {string[]} [opts.expectedDecks] deck driver names the course setup requires
   * @param {object} [opts.setup] the selected flight setup (setups.js)
   */
  constructor({ device, uri, expectedDecks = [], setup = null }) {
    super();
    this.device = device;
    this.uri = uri;
    this.target = parseRadioUri(uri);
    this.expectedDecks = expectedDecks;
    this.setup = setup;
    this.telemetry = new Telemetry();
    this.delay = new DelayTracker();
    this.decks = null;
    /** {decks: [...identity memories], deckMemory} (decks.js), or {error} */
    this.deckInventory = null;
    this.selftest = undefined;
    this.cpuId = null;
    this.stabilizer = {};
    this.missingVars = [];
    this.console = [];
    /** name -> {value, def, atConnect} for the Tuning tab's parameters present in this firmware */
    this.tune = new Map();
    this.connected = false;
    this.error = null;
    /** Take off / land / emergency stop (flight.js). */
    this.flight = new FlightControl(this);
  }

  _emit(type, detail) {
    if (type === 'stage') this.timings.push([detail, Math.round(performance.now() - this._t0)]);
    this.dispatchEvent(new CustomEvent(type, { detail }));
  }

  _status(text) {
    this._emit('status', text);
  }

  async connect() {
    this._t0 = performance.now();
    /** [stage, ms since connect started], for diagnosing slow connections */
    this.timings = [];
    this.radio = new Crazyradio(this.device);
    this._emit('stage', 'radio');
    this._status('Opening Crazyradio…');
    await this.radio.open();

    this.link = new RadioLink(this.radio, {
      onPacket: (bytes) => this.cf.handleIncoming(bytes),
      onError: (msg) => this._onLinkError(msg),
    });
    this.cf = new Crazyflie(this.link);
    // The flight state machine runs in the radio loop, never on a timer.
    this.link.onTick = (now) => this.flight.tick(now);
    this.cf.onConsoleLine = (line) => {
      this.console.push(line);
      if (this.console.length > CONSOLE_KEEP) this.console.splice(0, this.console.length - CONSOLE_KEEP);
      this._emit('console', line);
    };
    this.cf.onParamValue = (name, value, source) => {
      const t = this.tune.get(name);
      if (t) t.value = value;
      // Keep the estimator/controller current: Take off checks the estimator.
      if (name === 'stabilizer.estimator' || name === 'stabilizer.controller') this.stabilizer[name.slice(11)] = Number(value);
      this._emit('param', { name, value, source });
    };

    this._emit('stage', 'link');
    this._status(`Searching for the Crazyflie on ${this.uri}…`);
    await this.link.connect({
      channel: this.target.channel,
      datarate: DataRate[this.target.datarate],
      address: this.target.address,
    });

    this._emit('stage', 'platform');
    this._status('Reading platform information…');
    await this.cf.fetchPlatformInfo();

    this._emit('stage', 'toc');
    await this.cf.fetchTocs((which, n, total, cached) => {
      this._emit('toc', { which, n, total, cached });
    });

    this._emit('stage', 'params');
    this._status('Reading decks, self-test and controller settings…');
    const deckParams = this.cf.paramsInGroup('deck');
    const infoNames = [
      ...deckParams.map((p) => p.fullName),
      'system.selftestPassed', 'cpu.id0', 'cpu.id1', 'cpu.id2', 'stabilizer.estimator', 'stabilizer.controller',
    ].filter((n) => this.cf.hasParam(n));
    const { values } = await this.cf.readParams(infoNames);
    if (deckParams.length) {
      this.decks = deckParams.map((p) => (values.has(p.fullName)
        ? { name: p.name, value: Number(values.get(p.fullName)) }
        : { name: p.name, value: 0, error: true }));
    }
    if (values.has('system.selftestPassed')) this.selftest = Number(values.get('system.selftestPassed')) !== 0;
    if (['cpu.id0', 'cpu.id1', 'cpu.id2'].every((n) => values.has(n))) {
      this.cpuId = ['cpu.id0', 'cpu.id1', 'cpu.id2']
        .map((n) => (values.get(n) >>> 0).toString(16).toUpperCase().padStart(8, '0')).join('-');
    }
    for (const k of ['estimator', 'controller']) {
      if (values.has(`stabilizer.${k}`)) this.stabilizer[k] = Number(values.get(`stabilizer.${k}`));
    }

    // What is physically on the deck connectors: each deck's identity memory.
    this._status('Reading the decks\' identity memories…');
    try {
      this.deckInventory = await readDeckInventory(this.cf);
    } catch (e) {
      this.deckInventory = { error: e.message, decks: null, deckMemory: null };
    }

    this._status('Reading controller gains and their defaults…');
    await this.loadTuning();

    this._emit('stage', 'telemetry');
    this._status('Starting telemetry…');
    await this._startTelemetry();

    this.connected = true;
    this._telemetryStartedAt = performance.now();
    this.timings.push(['connected', Math.round(performance.now() - this._t0)]);
    this._status('Connected');
    this._emit('connected', this.cf.info);
  }

  /**
   * (Re)create the log blocks of LOG_PLAN and start them. All blocks are created
   * before any starts, so the replies to the create requests do not queue behind
   * streaming data, and the slowest blocks start first.
   */
  async _startTelemetry() {
    // Clear blocks left by a previous client (or by us) so ids and log memory are ours.
    await this.cf.resetLogging();
    const onData = (values, timestamp) => {
      this.delay.add(timestamp);
      this.telemetry.push(values);
      this._emit('telemetry', values);
    };
    this.missingVars = [];
    const created = [];
    for (const { periodMs, vars } of LOG_PLAN) {
      const r = await this.cf.createLogBlocks(vars, periodMs, onData);
      this.missingVars.push(...r.missing);
      created.push(...r.blocks);
    }
    created.sort((a, b) => b.period10 - a.period10);
    await this.cf.startLogBlocks(created);
    this.delay = new DelayTracker();
  }

  /** True when connected but no telemetry has arrived for `ms`. */
  telemetryStale(ms = 1500, now = performance.now()) {
    return this.connected && !this._restarting && now - Math.max(this.delay.lastAt, this._telemetryStartedAt ?? 0) > ms;
  }

  /**
   * Restart telemetry after the drone dropped it. The firmware deletes all log
   * blocks when it hears nothing for 1 s (log.c, RADIO_ACTIVITY_TIMEOUT_MS), which
   * happens when the browser throttles a page in a background tab.
   */
  async restartTelemetry() {
    if (this._restarting || !this.connected) return false;
    this._restarting = true;
    try {
      await this._startTelemetry();
      this._telemetryStartedAt = performance.now();
      this.telemetryRestarts = (this.telemetryRestarts ?? 0) + 1;
      return true;
    } finally {
      this._restarting = false;
    }
  }

  /** Read the Tuning tab's parameters: current value and firmware default. */
  async loadTuning() {
    const names = tunedNames().filter((n) => this.cf.hasParam(n));
    const { values } = await this.cf.readParams(names);
    const defaults = await this.cf.readParamDefaults(names);
    this.tune = new Map(names.filter((n) => values.has(n)).map((n) => [n, {
      value: values.get(n),
      def: defaults.get(n) ?? null,
      atConnect: values.get(n),
    }]));
  }

  /** Reference value for bounds: the firmware default, else the value at connect. */
  reference(name) {
    const t = this.tune.get(name);
    if (!t) return undefined;
    return Number.isFinite(t.def) ? t.def : t.atConnect;
  }

  setInstructorMode(on) {
    if (this.cf) this.cf.writeMode.instructor = !!on;
  }

  /** Write one parameter (RAM only) and return the value the drone confirmed. */
  async writeParam(name, value) {
    if (!this.connected) throw new Error('Not connected');
    if (this.flight.active) throw new Error('A flight is in progress: land first, then change parameters.');
    if (this.telemetry.has('supervisor.info') && (this.telemetry.get('supervisor.info') >> 4) & 1) {
      throw new Error('The drone reports that it is flying: parameters are not changed in flight from this page.');
    }
    // Tuning bounds (tuning.js) apply to students; instructor mode lifts them,
    // never the locks in safety.js.
    if (!this.cf.writeMode.instructor && this.tune.has(name)) {
      const b = bounds(name, (n) => this.reference(n));
      if (b && !(value >= b.min && value <= b.max)) {
        throw new SafetyError(`${name}: ${value} is outside the allowed range ${b.min} to ${b.max}.`);
      }
    }
    return this.cf.setParam(name, value);
  }

  _onLinkError(msg) {
    this.error = msg;
    this.connected = false;
    this.flight.onLinkLost();
    this._emit('linkerror', msg);
  }

  context(extra = {}) {
    return {
      info: this.cf.info,
      radio: { name: this.radio.productName, version: this.radio.versionString, uri: this.uri },
      link: { ...this.link.stats, safelink: this.link.safelink },
      telemetry: this.telemetry,
      decks: this.decks,
      deckInventory: this.deckInventory,
      selftest: this.selftest,
      cpuId: this.cpuId,
      stabilizer: this.stabilizer,
      console: this.console,
      tune: new Map([...this.tune].map(([n, t]) => [n, { value: t.value, def: t.def }])),
      expectedDecks: this.expectedDecks,
      setup: this.setup,
      ...extra,
    };
  }

  /**
   * Automatic checks. The IMU check needs a window of still samples, so the
   * drone must stay untouched on a flat surface for imuWindowMs.
   */
  async runAutoChecks(onProgress = () => {}) {
    const imuStart = performance.now();
    const steps = 10;
    for (let i = 1; i <= steps; i++) {
      await new Promise((r) => setTimeout(r, THRESHOLDS.imuWindowMs / steps));
      onProgress(i / steps);
    }
    const ctx = this.context({ imuStart });
    return [
      checkLink(ctx),
      checkFirmware(ctx),
      checkBattery(ctx),
      checkSupervisor(ctx),
      checkDecks(ctx),
      checkSetup(ctx),
      checkImu(ctx),
      checkTuning(ctx),
      motorsNotTested(),
    ];
  }

  evalGuided(kind, t0) {
    const ctx = this.context();
    const now = performance.now();
    return evalRangerTest(ctx, t0, now); // the Flow deck test is decktests.js FlowDeckTest
  }

  async disconnect() {
    // Never leave a drone flying or armed: STOP in the air, disarm on the ground.
    // Both go ahead of the log-stop requests below, whose replies confirm they left.
    if (this.cf && this.link && !this.error) this.flight.abandon();
    this.connected = false;
    if (this.cf && this.link && !this.error) {
      try {
        await this.cf.stopAllLogging();
      } catch {
        // Drone gone: nothing to clean up on its side.
      }
    }
    if (this.link) await this.link.stop();
    if (this.radio) await this.radio.close();
    this._emit('disconnected');
  }
}
