// Flight: take off, hover, keyboard driving, land, and the emergency stop.
//
// Climb straight up from where the drone sits and hold that height; while it hovers the
// keys move it slowly near that spot (DRIVE, the limits of mission_autofly.py --drive);
// then come straight down. Only in the
// Flow deck setup, where the drone estimates its own position: in the OptiTrack
// setup the position reaches the drone through Aerostack2 (external_odom), which
// cannot run while this page holds the Crazyradio.
//
// Design, cited to crazyflie-firmware 2024.10.2 (the version on the course drones):
// - Hover setpoints are streamed from the radio loop at 20 Hz, as cflib's
//   MotionCommander does, rather than handed to the onboard high-level commander.
//   If this page stops (tab closed, laptop asleep, dongle pulled), the firmware
//   levels the drone after 0.5 s without a setpoint and cuts its motors at 2 s
//   (supervisor.c COMMANDER_WDT_TIMEOUT_STABILIZE / _SHUTDOWN). The high-level
//   commander renews its own setpoint every cycle (stabilizer.c), so a drone flown
//   by it would keep hovering with nobody in control.
// - Arming is the first step of Take off and nothing else: on the Brushless the
//   props spin at idle whenever it is armed (platform_defaults_cf21bl.h
//   CONFIG_MOTORS_DEFAULT_IDLE_THRUST 7000, power_distribution_quadrotor.c).
// - After touchdown a drone that arms itself (2.x brushed, AUTO_ARMING) needs the stop
//   setpoint streamed until the firmware sees the landing. supervisor.c calls it
//   "flying" for 2 s after the last thrust (IS_FLYING_HYSTERESIS_THRESHOLD); disarming
//   does not help, as it arms again at once, and silence then trips the same 2 s
//   watchdog as a lost link: the drone locks until it is switched off and on.
// - STOP is the emergency stop (Crazyflie.emergencyStop): motors off at once, and
//   the drone stays locked until it is switched off and on.
//
// The state machine advances in tick(), which the radio loop calls on every pass,
// so it keeps running when the browser holds back timers (background tab).

import { hoverSetpoint, Port } from './crtp.js';
import { MAX_HOVER_Z_M, DRIVE_LIMITS } from './safety.js';
import { flowDeckState } from './diagnostics.js';

export const FLIGHT = Object.freeze({
  heights: [0.5, 0.7, 1.0],
  defaultHeight: 0.5,
  climbSpeed: 0.25, // m/s (cflib MotionCommander's default is 0.2)
  landSpeed: 0.2, // m/s (mission_autofly.py SPEED)
  setpointPeriodMs: 50, // 20 Hz: ten chances before the firmware's 500 ms level-out
  spinUpMs: 1000, // armed with the props idling before the climb: a warning you can see and hear
  minBatteryV: 3.7, // at rest, before take-off (mission_autofly.py MIN_BATTERY_V)
  maxTiltDeg: 5,
  groundZ: 0.15, // m: the height estimate must say "on the floor" before take-off
  touchdownZ: 0.05, // m: a landing ends below this...
  touchdownTimeoutMs: 1500, // ...or this long after the setpoint reached 0
  settleMinMs: 2300, // auto-arming drones: longer than the firmware's 2 s "flying" hysteresis...
  settleMaxMs: 6000, // ...and no longer than this if the drone never says it has landed
  telemetryStaleMs: 600, // take-off refused when telemetry is older
  lostTelemetryLandMs: 1000, // in flight: land when telemetry stops for this long
});

/** Keyboard driving, as mission_autofly.py --drive does it for OptiTrack flights. */
export const DRIVE = Object.freeze({
  speed: DRIVE_LIMITS.speed, // m/s, in the drone's own directions; diagonals no faster
  climb: 0.2, // m/s up and down
  yawDps: DRIVE_LIMITS.yawDps,
  fenceM: 1.0, // never further than this from where it first hovered, in x and in y
  height: [DRIVE_LIMITS.minZ, MAX_HOVER_Z_M],
  fenceGain: 1.0, // 1/s: towards the fence at most this x the distance left, so it slows to a stop
  staleMs: 300, // a key state older than this counts as released (the page repeats it every 100 ms)
  poseFreshMs: 300, // no moving on an older position: the fence would be blind
});

/** Speed v along one axis at d, slowed to stop at lo..hi; outside, only the way back in. */
function fenceAxis(v, d, lo, hi) {
  if (v > 0) return Math.min(v, Math.max(0, (hi - d) * DRIVE.fenceGain));
  if (v < 0) return Math.max(v, -Math.max(0, (d - lo) * DRIVE.fenceGain));
  return 0;
}

/**
 * Keys (each -1, 0 or 1) to a velocity in the drone's own directions (vx forward, vy left,
 * m/s), kept inside the fence around `home`. yawDeg: heading, counter-clockwise positive.
 */
export function driveVelocity({ fwd, left }, { x, y }, yawDeg, home) {
  const k = fwd && left ? DRIVE.speed / Math.SQRT2 : DRIVE.speed;
  const c = Math.cos((yawDeg * Math.PI) / 180);
  const s = Math.sin((yawDeg * Math.PI) / 180);
  const wx = fenceAxis(k * (fwd * c - left * s), x - home.x, -DRIVE.fenceM, DRIVE.fenceM);
  const wy = fenceAxis(k * (fwd * s + left * c), y - home.y, -DRIVE.fenceM, DRIVE.fenceM);
  return { vx: wx * c + wy * s, vy: -wx * s + wy * c };
}

const NO_KEYS = Object.freeze({ fwd: 0, left: 0, up: 0, turn: 0 });

export const FlightState = Object.freeze({
  IDLE: 'idle',
  ARMING: 'arming',
  SPINUP: 'spinup',
  CLIMBING: 'climbing',
  HOVERING: 'hovering',
  LANDING: 'landing',
  SETTLING: 'settling', // on the floor, motors off, until the firmware has seen the landing
  STOPPED: 'stopped',
  LOST: 'lost',
});

const ACTIVE = new Set([FlightState.ARMING, FlightState.SPINUP, FlightState.CLIMBING, FlightState.HOVERING, FlightState.LANDING, FlightState.SETTLING]);
const STREAMING = new Set([FlightState.CLIMBING, FlightState.HOVERING, FlightState.LANDING]);

// supervisor.info bits (supervisor.c updateLogData).
const SUP = Object.freeze({ canArm: 0, armed: 1, autoArm: 2, flying: 4, tumbled: 5, locked: 6, crashed: 7 });
const supBit = (info, b) => Number.isFinite(info) && ((info >> b) & 1) === 1;
// pm.state values (hal/interface/pm.h PMStates).
const PM = Object.freeze({ charging: 1, charged: 2, lowPower: 3, shutDown: 4 });

const isSetpointPacket = (bytes) => bytes[0] >> 4 === Port.COMMANDER_GENERIC;

export class FlightError extends Error {}

export class FlightControl extends EventTarget {
  /** @param {import('./session.js').DiagnosticSession} session */
  constructor(session) {
    super();
    this.session = session;
    this.state = FlightState.IDLE;
    this.message = '';
    /** Height the climb goes to, m. */
    this.target = FLIGHT.defaultHeight;
    /** Height setpoint being sent, m. */
    this.zCmd = 0;
    this._t = 0;
    this._lastSent = 0;
    this._landFrom = 0;
    this._zeroAt = 0;
    this._keys = NO_KEYS;
    this._keysAt = 0;
    this._tickAt = 0;
    /** Where it first hovered (m, its own estimate): the middle of the fence. */
    this.home = null;
  }

  /** The keys count now: hovering, with a position to keep the fence by. */
  get drivable() {
    return this.state === FlightState.HOVERING && !!this.home;
  }

  /** Which keys are down: fwd, left, up, turn (left positive), each -1, 0 or 1. Repeat while held. */
  drive(keys, now = performance.now()) {
    if (!this.drivable) return;
    const unit = (v) => Math.max(-1, Math.min(1, Math.trunc(v) || 0));
    this._keys = { fwd: unit(keys.fwd), left: unit(keys.left), up: unit(keys.up), turn: unit(keys.turn) };
    this._keysAt = now;
  }

  /** The keys that count now, in words ('none'), as dev/as2_helper.py logs them. */
  keysText(now = performance.now()) {
    if (now - this._keysAt > DRIVE.staleMs) return 'none';
    const names = { fwd: ['forward', 'back'], left: ['left', 'right'], up: ['up', 'down'], turn: ['turn left', 'turn right'] };
    return Object.entries(names).filter(([k]) => this._keys[k]).map(([k, [plus, minus]]) => (this._keys[k] > 0 ? plus : minus)).join(', ') || 'none';
  }

  _position() {
    const [x, y, yaw] = ['stateEstimate.x', 'stateEstimate.y', 'stabilizer.yaw'].map((n) => this.session.telemetry.get(n));
    return [x, y, yaw].every(Number.isFinite) ? { x, y, yaw } : null;
  }

  /** The setpoint for the keys held now; moves the target height for R/F. */
  _driveSetpoint(now, dt) {
    const still = { vx: 0, vy: 0, yawrate: 0 };
    const at = this._position();
    const last = Math.max(this.session.delay.lastAt, this.session._telemetryStartedAt ?? 0);
    if (!this.home || !at || now - this._keysAt > DRIVE.staleMs || now - last > DRIVE.poseFreshMs) return still;
    const k = this._keys;
    if (k.up) this.target = Math.max(DRIVE.height[0], Math.min(DRIVE.height[1], this.target + k.up * DRIVE.climb * dt));
    // Hover setpoint type 5 turns clockwise for a positive yaw rate in every firmware
    // (crtp_commander_generic.c: attitudeRate.yaw = -yawrate), and "left" is counter-clockwise.
    return { ...driveVelocity(k, at, at.yaw, this.home), yawrate: k.turn ? -k.turn * DRIVE.yawDps : 0 };
  }

  get cf() {
    return this.session.cf;
  }

  /** Arming, armed or flying from this page: Space means STOP, other controls wait. */
  get active() {
    return ACTIVE.has(this.state);
  }

  /** Setpoints are being streamed (the drone may be off the ground). */
  get streaming() {
    return STREAMING.has(this.state);
  }

  /** The drone reports its supervisor locked: it must be switched off and on. */
  get locked() {
    return supBit(this.session.telemetry.get('supervisor.info'), SUP.locked);
  }

  _set(state, message = '') {
    this.state = state;
    this.message = message;
    this._t = performance.now();
    this._keys = NO_KEYS;
    if (this.cf) this.cf.flight.drive = state === FlightState.HOVERING;
    this.dispatchEvent(new CustomEvent('state', { detail: { state, message } }));
  }

  /**
   * Why Take off is not possible now; an empty list when it is. Each line says what
   * to do. optitrack: the checks before handing the drone to Aerostack2 (app.js), so
   * none of the Flow-deck ones: the position will come from OptiTrack.
   */
  blockers(now = performance.now(), { optitrack = false } = {}) {
    const s = this.session;
    if (!s.connected || !s.cf) return ['Not connected.'];
    if (this.active) return ['A flight is in progress.'];
    const tel = s.telemetry;
    const out = [];
    // system.c: after a failed self-test the sensors, battery and stabilizer tasks never start.
    if (s.selftest === false) {
      out.push('The drone did not start: its power-up self-test failed (front right light: 5 short red blinks), so battery and motion readings stay dead. Often a deck: switch off, take the decks off, switch on and reconnect.');
    }
    const flow = optitrack ? null : flowDeckState(s);
    if (!optitrack && s.setup?.id !== 'flow') {
      out.push('Switch to the Flow deck setup. With OptiTrack the drone gets its position from Aerostack2, which cannot run while this page has the radio.');
    }
    if (optitrack) {
      // Position from OptiTrack: mission_autofly.py checks the stream before it arms.
    } else if (!flow.ok) {
      // Both sensors must have started: without the laser the height is a guess.
      out.push(`${flow.summary}. See Preflight.`);
    } else if (s.stabilizer.estimator !== 2) {
      out.push(s.stabilizer.estimator === undefined
        ? 'Could not read which estimator runs (stabilizer.estimator).'
        : 'The Kalman filter is not running (stabilizer.estimator): restart the drone.');
    }
    const info = tel.get('supervisor.info');
    if (info === undefined) out.push('No supervisor state from the drone yet.');
    else if (supBit(info, SUP.locked)) out.push('The drone is locked (after a STOP or a fault): switch it off and on.');
    else if (supBit(info, SUP.crashed)) out.push('The drone detected a crash: switch it off and on.');
    else if (supBit(info, SUP.tumbled)) out.push('The drone reads tumbled: put it upright on the floor.');
    else if (supBit(info, SUP.flying)) out.push('The drone reports it is already flying.');
    else if (!supBit(info, SUP.canArm) && !supBit(info, SUP.armed)) out.push('The drone\'s supervisor is not ready to arm yet.');
    const pmState = tel.get('pm.state');
    const v = tel.get('pm.vbat');
    if (pmState === PM.charging || pmState === PM.charged) out.push('The drone is on USB power: unplug the cable.');
    else if (!Number.isFinite(v)) out.push('No battery reading yet.');
    else if (v < FLIGHT.minBatteryV) out.push(`Battery ${v.toFixed(2)} V: charge it to at least ${FLIGHT.minBatteryV} V.`);
    // A reading that has not arrived blocks too: no check may pass by default.
    const roll = tel.get('stabilizer.roll');
    const pitch = tel.get('stabilizer.pitch');
    if (!Number.isFinite(roll) || !Number.isFinite(pitch)) out.push('No attitude reading yet.');
    else {
      const tilt = Math.max(Math.abs(roll), Math.abs(pitch));
      if (tilt > FLIGHT.maxTiltDeg) out.push(`Not level (${tilt.toFixed(1)}°): put it on a flat floor.`);
    }
    const z = tel.get('stateEstimate.z');
    if (optitrack) {
      // Without a Flow deck the drone's own height estimate means nothing.
    } else if (!Number.isFinite(z)) out.push('No height estimate yet.');
    else if (z > FLIGHT.groundZ) out.push(`Not on the floor (height ${z.toFixed(2)} m): put it down, props clear.`);
    const last = Math.max(s.delay.lastAt, s._telemetryStartedAt ?? 0);
    if (now - last > FLIGHT.telemetryStaleMs) out.push('Telemetry is not arriving.');
    return out;
  }

  /**
   * Arm and start the climb to `height`. Resolves once the drone is armed (the
   * climb then runs in tick()); rejects with a FlightError that says why not.
   */
  async takeOff(height = FLIGHT.defaultHeight) {
    const why = this.blockers();
    if (why.length) throw new FlightError(why[0]);
    if (!(height > 0 && height <= MAX_HOVER_Z_M)) throw new FlightError(`Height must be between 0 and ${MAX_HOVER_Z_M} m.`);
    this.target = height;
    this.zCmd = 0;
    this.home = null;
    this.cf.flight.open = true;
    this._set(FlightState.ARMING, 'Arming');
    let ok;
    try {
      ok = await this.cf.requestArming(true);
    } catch (e) {
      if (this.state !== FlightState.ARMING) return;
      this._endOnGround('Arming failed: no answer from the drone.');
      throw new FlightError(`Arming failed: ${e.message}`);
    }
    if (this.state !== FlightState.ARMING) {
      // STOP or Land was pressed while the request was out. A late "armed" answer
      // must not leave the drone armed: disarm again (STOP already locked it).
      if (ok && this.state === FlightState.IDLE) this.cf.requestArming(false).catch(() => {});
      return;
    }
    if (!ok) {
      this._endOnGround('The drone refused to arm.');
      throw new FlightError('The drone refused to arm: its supervisor is not ready (pre-flight checks).');
    }
    this._set(FlightState.SPINUP, 'Armed: propellers spinning');
  }

  /** Come straight down and disarm. Before the climb, this just disarms. */
  land(reason = 'Landing') {
    if (this.state === FlightState.ARMING || this.state === FlightState.SPINUP) {
      this._endOnGround('Take-off cancelled.');
    } else if (this.state === FlightState.CLIMBING || this.state === FlightState.HOVERING) {
      this._landFrom = this.zCmd;
      this._zeroAt = 0;
      this._set(FlightState.LANDING, reason);
    }
  }

  /**
   * Emergency stop, at any time and in any state: motors off, drone locked until
   * restarted. Queued setpoints are dropped so nothing follows the stop.
   */
  stop(reason = 'STOP') {
    const wasActive = this.active;
    this.cf.flight.open = false;
    this.session.link?.purge(isSetpointPacket);
    this.cf.emergencyStop();
    this._set(FlightState.STOPPED, `${reason}: motors cut. The drone stays locked until you switch it off and on.`);
    return wasActive;
  }

  /** The radio link died: nothing more can be sent. Say what the drone does now. */
  onLinkLost() {
    if (!this.active) return;
    this.cf.flight.open = false;
    if (this.state === FlightState.SETTLING) {
      this._set(FlightState.LOST, 'Radio link lost just after landing: motors are off. If the drone is locked, switch it off and on.');
      return;
    }
    this._set(FlightState.LOST, this.streaming
      ? 'Radio link lost in flight: the drone levels itself after 0.5 s without commands and cuts its motors at 2 s.'
      : 'Radio link lost while armed on the ground: the propellers may keep idling until the drone is switched off.');
  }

  /** The page is disconnecting: never leave a drone flying or armed. */
  abandon() {
    if (this.streaming) this.stop('Disconnected in flight');
    else if (this.active) this._endOnGround('Disconnected: take-off cancelled.');
  }

  /** Stop setpoint, disarm, close the flight. */
  _endOnGround(message) {
    try {
      this.session.link?.purge(isSetpointPacket);
      this.cf.sendStopSetpoint();
      this.cf.requestArming(false).catch(() => {});
    } finally {
      this.cf.flight.open = false;
      this._set(FlightState.IDLE, message);
    }
  }

  /** Called by the radio loop on every pass. */
  tick(now) {
    if (this.state === FlightState.SPINUP && now - this._t >= FLIGHT.spinUpMs) {
      this._set(FlightState.CLIMBING, 'Climbing');
    }
    if (this.state === FlightState.SETTLING) this._tickSettling(now);
    const dt = Math.min(0.1, Math.max(0, (now - this._tickAt) / 1000));
    this._tickAt = now;
    if (!this.streaming) return;
    this._watch(now);
    let move;
    if (this.state === FlightState.CLIMBING) {
      this.zCmd = Math.min(this.target, (FLIGHT.climbSpeed * (now - this._t)) / 1000);
      if (this.zCmd >= this.target) {
        this.home = this._position();
        this._set(FlightState.HOVERING, `Hovering at ${this.target.toFixed(1)} m`);
      }
    } else if (this.state === FlightState.HOVERING) {
      move = this._driveSetpoint(now, dt);
      this.zCmd = this.target;
    } else if (this.state === FlightState.LANDING) {
      this.zCmd = Math.max(0, this._landFrom - (FLIGHT.landSpeed * (now - this._t)) / 1000);
      if (this.zCmd === 0) {
        if (!this._zeroAt) this._zeroAt = now;
        const z = this.session.telemetry.get('stateEstimate.z');
        if ((Number.isFinite(z) && z < FLIGHT.touchdownZ) || now - this._zeroAt > FLIGHT.touchdownTimeoutMs) {
          if (supBit(this.session.telemetry.get('supervisor.info'), SUP.autoArm)) this._settle(now);
          else this._endOnGround('Landed and disarmed.');
          return;
        }
      }
    }
    if (this.streaming && now - this._lastSent >= FLIGHT.setpointPeriodMs) {
      this._lastSent = now;
      this.cf.sendSetpoint(hoverSetpoint(Math.max(0, Math.min(MAX_HOVER_Z_M, this.zCmd)), move));
    }
  }

  /** Touched down on a drone that arms itself: motors off, and keep saying so (see the top). */
  _settle(now) {
    this.session.link?.purge(isSetpointPacket);
    this.cf.flight.open = false; // no hover setpoint can follow; the stop setpoint always passes
    this.cf.sendStopSetpoint();
    this._lastSent = now;
    this._set(FlightState.SETTLING, 'Landed: motors off');
  }

  _tickSettling(now) {
    const info = this.session.telemetry.get('supervisor.info');
    const landed = now - this._t >= FLIGHT.settleMinMs && !supBit(info, SUP.flying);
    if (landed || supBit(info, SUP.locked) || now - this._t >= FLIGHT.settleMaxMs) {
      this._set(FlightState.IDLE, 'Landed, motors off.');
    } else if (now - this._lastSent >= FLIGHT.setpointPeriodMs) {
      this._lastSent = now;
      this.cf.sendStopSetpoint();
    }
  }

  /** In flight: react to what the drone reports. */
  _watch(now) {
    const s = this.session;
    const info = s.telemetry.get('supervisor.info');
    if (supBit(info, SUP.locked)) {
      this.stop('The drone locked itself');
      return;
    }
    if (supBit(info, SUP.tumbled) || supBit(info, SUP.crashed)) {
      this.stop('The drone tumbled');
      return;
    }
    if (this.state === FlightState.LANDING) return;
    const last = Math.max(s.delay.lastAt, s._telemetryStartedAt ?? 0);
    if (now - last > FLIGHT.lostTelemetryLandMs) this.land('Telemetry stopped: landing');
    else if (s.telemetry.get('pm.state') === PM.lowPower) this.land('Battery low: landing');
  }
}
