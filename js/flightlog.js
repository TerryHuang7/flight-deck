// Records the flights the page sees over the radio (the Flow-deck setup, and the demo) as
// Flight Deck flight logs (format in js/review.js). Aerostack2 flights are recorded by the
// helper (dev/as2_helper.py): the page does not hold the radio then.

import { LOG_FORMAT, LOG_VERSION } from './review.js';
import { FlightState, DRIVE } from './flight.js';

const PRE_S = 3; // kept from before the take-off: the drone on the floor
const END_AFTER_S = 1.5; // on the floor and not flying this long: the flight is over
const POSE_DT = 0.04; // 25 Hz path
const MOTOR_DT = 0.1;
const BATTERY_DT = 0.5;
const MOTOR_FULL = 65535; // motor.m1..m4 are PWM ratios
const FLYING_BIT = 4; // supervisor.info (supervisor.h)
const ARMED_BIT = 1;

const r3 = (v) => Math.round(v * 1000) / 1000;
const bit = (info, n) => Number.isFinite(info) && ((info >> n) & 1) === 1;

/** Local time as a file-name-safe id: 2026-12-04_16-42-10. */
export function logStamp(date = new Date()) {
  const p = (n) => String(n).padStart(2, '0');
  return `${date.getFullYear()}-${p(date.getMonth() + 1)}-${p(date.getDate())}_${p(date.getHours())}-${p(date.getMinutes())}-${p(date.getSeconds())}`;
}

export class PageFlightRecorder {
  /**
   * @param {() => object} context  {drone, setup, source, how} read at the take-off
   * @param {(log: object) => void} onFlight  a flight is over (landed or stopped)
   */
  constructor(context, onFlight) {
    this.context = context;
    this.onFlight = onFlight;
    this._reset();
  }

  _reset() {
    this.samples = []; // [t ms, {x, y, z, yaw}], also before a flight (PRE_S)
    this.motors = [];
    this.battery = [];
    this.events = [];
    this.recording = false;
    this.start = 0;
    this.lastActive = 0;
    this.airborne = false;
    this.armed = undefined;
    this.state = undefined;
    this.demoPhase = null;
    this.target = undefined;
    this.ctx = null;
    this.keys = 'none';
    this.fence = null;
  }

  /**
   * One telemetry packet.
   * @param {object} v  log variable -> value
   * @param {number} now  ms (performance.now())
   * @param {object} page  {flightState, flightTarget, demoPhase, demoKind} at this moment
   */
  feed(v, now, page) {
    const info = v['supervisor.info'];
    if ('stateEstimate.x' in v) {
      const last = this.samples[this.samples.length - 1];
      if (!last || now - last[0] >= POSE_DT * 1000) {
        const yaw = Number.isFinite(v['stabilizer.yaw']) ? (v['stabilizer.yaw'] * Math.PI) / 180 : NaN;
        this.samples.push([now, { x: v['stateEstimate.x'], y: v['stateEstimate.y'], z: v['stateEstimate.z'], yaw }]);
      }
    }
    if (this.recording) {
      if ('motor.m1' in v && (!this.motors.length || now - this.motors[this.motors.length - 1][0] >= MOTOR_DT * 1000)) {
        this.motors.push([now, [1, 2, 3, 4].map((i) => (100 * v[`motor.m${i}`]) / MOTOR_FULL)]);
      }
      if ('pm.vbat' in v && (!this.battery.length || now - this.battery[this.battery.length - 1][0] >= BATTERY_DT * 1000)) {
        this.battery.push([now, v['pm.vbat']]);
      }
    } else {
      while (this.samples.length && now - this.samples[0][0] > PRE_S * 1000) this.samples.shift();
      if ('pm.vbat' in v) this.battery = [[now, v['pm.vbat']]]; // the battery just before
    }
    const flying = bit(info, FLYING_BIT);
    const active = flying || (page.flightState && ![FlightState.IDLE, FlightState.STOPPED, FlightState.LOST].includes(page.flightState))
      || !!page.demoPhase;
    if (active && !this.recording) this._begin(now);
    if (!this.recording) return;
    if (active) this.lastActive = now;
    this._events(now, info, page);
    if (!active && now - this.lastActive > END_AFTER_S * 1000) this._finish(now);
  }

  _begin(now) {
    this.recording = true;
    this.start = this.samples.length ? this.samples[0][0] : now;
    this.lastActive = now;
    this.ctx = this.context();
    if (this.battery.length) this.battery[0][0] = Math.max(this.battery[0][0], this.start);
  }

  _event(now, kind, text) {
    const e = { t: r3((now - this.start) / 1000), kind };
    if (text) e.text = text;
    this.events.push(e);
  }

  _events(now, info, page) {
    if (Number.isFinite(info)) {
      const armed = bit(info, ARMED_BIT);
      if (this.armed !== undefined && armed !== this.armed) this._event(now, armed ? 'armed' : 'disarmed');
      this.armed = armed;
    }
    const s = page.flightState;
    if (s && s !== this.state) {
      if (s === FlightState.CLIMBING) this._event(now, 'takeoff'); // armed: from the supervisor bit
      else if (s === FlightState.HOVERING) {
        this._event(now, 'flying');
        this._event(now, 'hold'); // Flight Deck's take-off hovers in place until Land
      }
      else if (s === FlightState.LANDING) this._event(now, 'landing');
      else if (s === FlightState.STOPPED) this._event(now, 'stop');
      else if (s === FlightState.LOST) this._event(now, 'note', 'radio link lost');
      else if ((s === FlightState.IDLE || s === FlightState.SETTLING) && this.state === FlightState.LANDING) this._event(now, 'landed');
      if (s === FlightState.CLIMBING) this.target = page.flightTarget;
      this.state = s;
    }
    // Keyboard driving on the page's own flight: which keys, and the fence once they are used.
    const keys = page.flightKeys ?? 'none';
    if (keys !== this.keys) {
      if (!this.fence && page.flightHome) {
        this._event(now, 'drive');
        const [zmin, zmax] = DRIVE.height;
        this.fence = { x: r3(page.flightHome.x), y: r3(page.flightHome.y), half: DRIVE.fenceM, zmin, zmax };
      }
      this._event(now, 'keys', keys);
      this.keys = keys;
    }
    const d = page.demoPhase ?? null;
    if (d !== this.demoPhase) {
      const prev = this.demoPhase;
      if (d === 'Taking off') {
        this._event(now, 'takeoff');
        if (page.demoKind === 'hover' && Number.isFinite(page.demoHeight)) this.target = page.demoHeight;
      } else if (d === 'Landing') this._event(now, 'landing');
      else if (d === 'Landed' || (!d && prev === 'Landing')) this._event(now, 'landed');
      else if (d && this.events.some((e) => e.kind === 'takeoff')) {
        if (prev === 'Taking off') this._event(now, 'flying');
        if (d === 'Hovering') this._event(now, 'hold'); // the route's pauses, the OptiTrack hover
        else this._event(now, 'move', d); // Forward 0.5 m, Circle, ...
      }
      this.demoPhase = d;
    }
    const last = this.samples[this.samples.length - 1];
    if (last && this.samples.length > 1) {
      const z0 = this.samples[0][1].z;
      if (last[1].z - z0 > 0.1) this.airborne = true;
    }
  }

  _finish(now) {
    const ctx = this.ctx ?? {};
    const keep = this.samples.filter(([t]) => t >= this.start);
    const flew = this.airborne || this.events.some((e) => e.kind === 'takeoff');
    if (flew && keep.length >= 2) {
      const T = (t) => r3((t - this.start) / 1000);
      const log = {
        format: LOG_FORMAT,
        version: LOG_VERSION,
        id: `${logStamp(new Date(Date.now() - (now - this.start)))}_${ctx.drone ?? 'drone'}`,
        drone: ctx.drone ?? 'drone',
        setup: ctx.setup,
        source: ctx.source ?? 'page',
        started: new Date(Date.now() - (now - this.start)).toISOString(),
        how: ctx.how ?? 'Flight Deck',
        path: 'the drone\'s own estimate (stateEstimate)',
        pose: {
          t: keep.map(([t]) => T(t)),
          x: keep.map(([, p]) => r3(p.x)),
          y: keep.map(([, p]) => r3(p.y)),
          z: keep.map(([, p]) => r3(p.z)),
          yaw: keep.map(([, p]) => (Number.isFinite(p.yaw) ? r3(p.yaw) : null)),
        },
        events: this.events,
      };
      if (Number.isFinite(this.target)) log.target = { z: this.target };
      if (this.fence) log.fence = this.fence;
      if (this.battery.length) log.battery = { t: this.battery.map(([t]) => T(t)), v: this.battery.map(([, v]) => r3(v)) };
      if (this.motors.length) {
        log.motors = { t: this.motors.map(([t]) => T(t)) };
        for (let i = 0; i < 4; i++) log.motors[`m${i + 1}`] = this.motors.map(([, m]) => Math.round(m[i] * 10) / 10);
      }
      try {
        this.onFlight(log);
      } catch (e) {
        console.error('Flight log handler failed', e);
      }
    }
    const tail = this.samples.slice(-1);
    this._reset();
    this.samples = tail; // the drone where it landed, for a next take-off soon after
  }
}
