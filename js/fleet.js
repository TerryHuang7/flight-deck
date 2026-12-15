// Multi mode: several drones live at once on one Crazyradio (radioshare.js). For each:
// battery, power state, supervisor state, attitude and link quality; Identify (blink its
// LEDs); STOP. Holds no DOM code, so tests drive it against the simulator.
//
// It never flies them. Each drone's Crazyflie client keeps its flight interlock closed
// (crazyflie.js flight.open), so arming and setpoints are refused before they reach the
// radio (safety.js assertPacketAllowed); the emergency stop and the LED parameter are the
// only things it sends besides reads and log settings. Swarms fly with Aerostack2, which
// needs the Crazyradio itself: disconnect first.
//
// Events (CustomEvent.detail is the member):
//   member      a drone's state changed (connecting, live, failed, lost, identifying)
//   telemetry   a drone's log packet arrived
//   radioerror  string: the dongle itself failed; every drone is gone

import { Crazyradio, DataRate } from './crazyradio.js';
import { SharedRadio } from './radioshare.js';
import { Crazyflie } from './crazyflie.js';
import { parseRadioUri } from './crtp.js';
import { THRESHOLDS, deckLabel, startedDecks } from './diagnostics.js';

/** One log block per drone: 19 bytes at 10 Hz, inside one packet. */
export const FLEET_LOG = Object.freeze({
  periodMs: 100,
  vars: ['pm.vbat', 'pm.state', 'supervisor.info', 'stabilizer.roll', 'stabilizer.pitch', 'stabilizer.yaw'],
});

/**
 * Identify: led.bitmask (firmware drivers/src/led.c) overrides the LED sequencer when bit
 * 7 is set; bits 0-5 are the six onboard LEDs. All on, all off, every 250 ms, then the
 * value read before goes back (0: the sequencer shows the usual status again).
 */
export const IDENTIFY = Object.freeze({ param: 'led.bitmask', seconds: 4, periodMs: 250, on: 0x80 | 0x3f, off: 0x80 });

/** A drone's telemetry older than this counts as stopped (the firmware drops log blocks after 1 s of silence). */
export const FLEET_STALE_MS = 1500;

// supervisor.info bits (diagnostics.js SUPERVISOR_BITS).
const SUP = Object.freeze({ armed: 1, flying: 4, tumbled: 5, locked: 6, crashed: 7 });
const bit = (v, i) => Number.isFinite(v) && ((v >> i) & 1) === 1;

const PM = ['on battery', 'charging', 'charged', 'low power', 'shutting down'];

/** Is this drone armed or flying, by its own supervisor? (false when unknown) */
export function isUp(m) {
  const s = m.values?.['supervisor.info'];
  return bit(s, SUP.armed) || bit(s, SUP.flying);
}

/**
 * What a drone's row says, most important first: {text, level} with level ok | warn | bad | busy.
 * @param {object} m a fleet member
 * @param {number} now performance.now()
 */
export function memberStatus(m, now = performance.now()) {
  if (m.state === 'waiting') return { text: 'Waiting', level: 'busy' };
  if (m.state === 'connecting') return { text: 'Connecting…', level: 'busy' };
  if (m.state === 'failed') return { text: 'Not found', level: 'bad' };
  if (m.state === 'lost') return { text: 'Lost', level: 'bad' };
  if (m.identifying) return { text: 'Blinking', level: 'busy' };
  const v = m.values ?? {};
  if (!m.at || now - m.at > FLEET_STALE_MS) return { text: 'No telemetry', level: 'warn' };
  const sup = v['supervisor.info'];
  if (bit(sup, SUP.crashed)) return { text: 'Crashed', level: 'bad' };
  if (bit(sup, SUP.tumbled)) return { text: 'Tumbled', level: 'bad' };
  if (bit(sup, SUP.locked)) return { text: 'Locked: power-cycle it', level: 'bad' };
  if (bit(sup, SUP.flying)) return { text: 'Flying', level: 'warn' };
  if (bit(sup, SUP.armed)) return { text: 'Armed', level: 'warn' };
  const pm = v['pm.state'];
  if (pm === 1 || pm === 2) return { text: PM[pm][0].toUpperCase() + PM[pm].slice(1), level: 'warn' };
  if (pm >= 3) return { text: 'Battery empty', level: 'bad' };
  const vbat = v['pm.vbat'];
  if (Number.isFinite(vbat) && vbat < THRESHOLDS.batteryFailV) return { text: 'Battery low', level: 'bad' };
  if (Number.isFinite(vbat) && vbat < THRESHOLDS.batteryPassV) return { text: 'Battery half', level: 'warn' };
  return { text: 'Ready', level: 'ok' };
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

export class FleetSession extends EventTarget {
  /**
   * @param {object} o
   * @param {USBDevice} o.device WebUSB device (real, bridged or simulated)
   * @param {{name: string, uri: string}[]} o.members the drones to watch, in order
   */
  constructor({ device, members }) {
    super();
    this.device = device;
    this.members = members.map(({ name, uri }) => ({
      name, uri, target: parseRadioUri(uri), state: 'waiting', error: null, link: null, cf: null,
      values: {}, at: 0, info: null, decks: [], selftest: undefined, missing: [], identifying: false,
    }));
    this.connected = false;
    this.error = null;
    this.radio = null;
    this.shared = null;
  }

  _emit(type, detail) {
    this.dispatchEvent(new CustomEvent(type, { detail }));
  }

  member(name) {
    return this.members.find((m) => m.name === name);
  }

  get live() {
    return this.members.filter((m) => m.state === 'live');
  }

  /** Open the dongle, then each drone in turn; the ones already connected keep streaming meanwhile. */
  async connect({ onRadio = () => {} } = {}) {
    this.radio = new Crazyradio(this.device);
    await this.radio.open();
    this.shared = new SharedRadio(this.radio);
    this.shared.onError = (msg) => {
      this.error = msg;
      this.connected = false;
      this._emit('radioerror', msg);
    };
    await this.shared.start();
    this.connected = true;
    onRadio();
    for (const m of this.members) {
      if (!this.connected) return;
      await this._connectMember(m);
    }
  }

  async _connectMember(m) {
    m.state = 'connecting';
    m.error = null;
    m.values = {};
    m.at = 0;
    this._emit('member', m);
    let cf = null;
    const link = this.shared.addLink(
      { channel: m.target.channel, datarate: DataRate[m.target.datarate], address: m.target.address },
      {
        onPacket: (bytes) => cf?.handleIncoming(bytes),
        onError: (msg) => this._lost(m, msg),
      },
    );
    cf = new Crazyflie(link);
    m.link = link;
    m.cf = cf;
    try {
      await link.connect();
      await cf.fetchPlatformInfo();
      await cf.fetchTocs();
      const deckParams = cf.paramsInGroup('deck');
      const names = [...deckParams.map((p) => p.fullName), 'system.selftestPassed'].filter((n) => cf.hasParam(n));
      const { values } = await cf.readParams(names);
      m.decks = startedDecks(deckParams.map((p) => ({ name: p.name, value: Number(values.get(p.fullName)) }))).map(deckLabel);
      if (values.has('system.selftestPassed')) m.selftest = Number(values.get('system.selftestPassed')) !== 0;
      m.info = cf.info;
      await this._startTelemetry(m);
      if (m.state !== 'connecting') return; // lost meanwhile
      m.state = 'live';
    } catch (e) {
      if (m.state === 'connecting') {
        m.state = 'failed';
        m.error = e.message;
      }
      await link.stop();
    }
    this._emit('member', m);
  }

  async _startTelemetry(m) {
    // Clear blocks left by another client (or by us) so ids and log memory are ours.
    await m.cf.resetLogging();
    const r = await m.cf.createLogBlocks(FLEET_LOG.vars, FLEET_LOG.periodMs, (values) => {
      Object.assign(m.values, values);
      m.at = performance.now();
      this._emit('telemetry', m);
    });
    m.missing = r.missing;
    await m.cf.startLogBlocks(r.blocks);
    m.telemetryFrom = performance.now();
  }

  _lost(m, msg) {
    if (m.state !== 'live' && m.state !== 'connecting') return;
    m.state = 'lost';
    m.error = msg;
    this._emit('member', m);
  }

  /** True when a live drone has sent nothing for FLEET_STALE_MS (telemetry dropped, e.g. a background tab). */
  stale(m, now = performance.now()) {
    return m.state === 'live' && !m.restarting && now - Math.max(m.at, m.telemetryFrom ?? 0) > FLEET_STALE_MS;
  }

  /** Set a drone's log block up again after the firmware dropped it (log.c, 1 s without a packet). */
  async restartTelemetry(m) {
    if (m.state !== 'live' || m.restarting) return false;
    m.restarting = true;
    try {
      await this._startTelemetry(m);
      return true;
    } finally {
      m.restarting = false;
    }
  }

  /** Try a drone that was not found or was lost again. */
  async reconnect(name) {
    const m = this.member(name);
    if (!m || !this.connected || !['failed', 'lost'].includes(m.state)) return;
    await m.link?.stop();
    await this._connectMember(m);
  }

  /**
   * Blink one drone's onboard LEDs, to find it in the room. Resolves when its LEDs are
   * back to what they were. Refused in the air.
   */
  identify(name) {
    const m = this.member(name);
    if (!m || m.state !== 'live') return Promise.reject(new Error(`${name} is not connected.`));
    if (m.identifying) return m.identifying;
    if (!m.cf.hasParam(IDENTIFY.param)) {
      return Promise.reject(new Error(`${name}: this firmware has no ${IDENTIFY.param} parameter, so it cannot blink its LEDs.`));
    }
    if (bit(m.values['supervisor.info'], SUP.flying)) {
      return Promise.reject(new Error(`${name} reports that it is flying: Identify only blinks drones on the ground.`));
    }
    m.identifyStop = false;
    m.identifying = (async () => {
      let before = null;
      try {
        before = Number(await m.cf.readParam(IDENTIFY.param));
        const end = performance.now() + IDENTIFY.seconds * 1000;
        for (let on = true; performance.now() < end && m.state === 'live' && !m.identifyStop; on = !on) {
          try {
            await m.cf.setParam(IDENTIFY.param, on ? IDENTIFY.on : IDENTIFY.off);
          } catch {
            // Blinking is best-effort: a late echo of the write before (same parameter, the
            // other value) can answer this one. The value is checked when it is put back.
          }
          await sleep(IDENTIFY.periodMs);
        }
      } finally {
        if (before !== null) await this._restoreLeds(m, before);
        m.identifying = false;
        this._emit('member', m);
      }
    })();
    this._emit('member', m);
    return m.identifying;
  }

  /**
   * Put led.bitmask back, then read it back until it is: a write is matched to its reply by
   * the parameter alone, so a late echo of a blink write can confirm a write that has not
   * reached the drone yet. Reads come back on another channel. Left dark, a drone would hide
   * its status lights (low battery, charging) until it restarts.
   */
  async _restoreLeds(m, value) {
    for (let i = 0; i < 5 && m.state === 'live'; i++) {
      try {
        await m.cf.setParam(IDENTIFY.param, value);
      } catch {
        // checked by the read below
      }
      try {
        if (Number(await m.cf.readParam(IDENTIFY.param)) === value) return true;
      } catch {
        // try again
      }
    }
    return false;
  }

  /** The firmware's emergency stop for these drones (all live ones when names is null). */
  stop(names = null) {
    const hit = [];
    for (const m of this.live) {
      if (names && !names.includes(m.name)) continue;
      m.cf.emergencyStop();
      hit.push(m.name);
    }
    return hit;
  }

  async disconnect() {
    this.connected = false;
    // LEDs back first, then the log blocks, as the single session leaves a drone.
    await Promise.all(this.members.filter((m) => m.identifying).map((m) => {
      m.identifyStop = true;
      return Promise.race([m.identifying, sleep(1500)]);
    }));
    await Promise.all(this.live.map(async (m) => {
      try {
        await m.cf.stopAllLogging();
      } catch {
        // Drone gone: nothing to clean up on its side.
      }
    }));
    for (const m of this.members) await m.link?.stop();
    if (this.shared) await this.shared.stop();
    if (this.radio) await this.radio.close();
    this._emit('disconnected');
  }
}
