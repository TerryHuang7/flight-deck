// The demo's Aerostack2 helper, inside the page: Multi mode's Take off all, played on
// simulated drones exactly as dev/as2_helper.py and dev/swarm_hold.py fly a real swarm, with
// the network helper's interface (js/as2link.js) and its words: the same phases, the same
// lines, swarm_hold.py's numbers (climb and descent at 0.2 m/s, the 120 s hold limit, 0.5 m
// apart), the swarm monitor's status, and a flight log per drone for the Review tab, in the
// real recorder's format (as2_helper.py FlightRecorder). So the demo shows a swarm flight as
// it would look in the arena, anywhere: no drones, no ./start.sh, no ROS. And the demo can
// never reach a real helper: this one starts nothing and moves nothing.

import { NAME_RE } from './fleetstore.js';

const SPEED = 0.2; // m/s, swarm_hold.py SPEED (mission_autofly.py's)
const HOLD_LIMIT_S = 120; // swarm_hold.py HOLD_LIMIT_S
const MIN_SEPARATION_M = 0.5; // swarm_hold.py MIN_SEPARATION_M
const SWARM_MAX = 8; // as2_helper.py SWARM_MAX
const HEIGHTS = [0.5, 0.7, 1.0]; // as2_helper.py HEIGHTS: what the page offers
const URI_RE = /^radio:\/\/0\/(\d{1,3})\/(250K|1M|2M)\/[0-9A-Fa-f]{10}$/;
// Where the drones stand in the OptiTrack frame: CW2's world_swarm.yaml places, then a 1 m grid.
const PLACES = [[-1, 0], [1, 0], [0, 0], [0, 1], [0, -1], [-1, 1], [1, 1], [-1, -1]];
// How long the helper's steps take on the drone laptop, roughly.
const STEPS_S = Object.freeze({ start: 2.5, connectEach: 0.7, preflight: 1.2, arm: 0.6, stop: 1.5 });
const TICK_MS = 100; // the helper's status: 10 times a second
const AIRBORNE = new Set(['TAKING_OFF', 'FLYING', 'LANDING']);
// The recorder's numbers (as2_helper.py FlightRecorder).
const REC = Object.freeze({ preS: 3, batteryDt: 0.5, endAfterDisarmS: 1, endOnFloorS: 3 });

/** Why a swarm take-off request cannot be flown, or null (as2_helper.py swarm_request_problem). */
export function swarmRequestProblem(drones, height, setup) {
  if (!Array.isArray(drones) || drones.length < 1 || drones.length > SWARM_MAX) return `1 to ${SWARM_MAX} drones.`;
  const names = new Set();
  const uris = new Set();
  for (const d of drones) {
    if (typeof d?.name !== 'string' || typeof d?.uri !== 'string') return 'Each drone needs a name and a URI.';
    if (!NAME_RE.test(d.name)) return `'${d.name}' is not an Aerostack2 namespace (letters, digits and _, not starting with a digit).`;
    const m = URI_RE.exec(d.uri);
    if (!m || Number(m[1]) > 125) return `'${d.uri}' is not a radio URI (radio://0/<channel 0-125>/<rate>/<10 hex digits>).`;
    if (names.has(d.name) || uris.has(d.uri.toUpperCase())) return `${d.name} (${d.uri}) is listed twice.`;
    names.add(d.name);
    uris.add(d.uri.toUpperCase());
  }
  if (!HEIGHTS.includes(height)) return `Height must be one of (${HEIGHTS.join(', ')}) m.`;
  if (setup !== 'flow' && setup !== 'optitrack') return 'Setup must be flow or optitrack.';
  return null;
}

const stamp = (ms) => {
  const d = new Date(ms);
  const p = (n) => String(n).padStart(2, '0');
  return { id: `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())}_${p(d.getHours())}-${p(d.getMinutes())}-${p(d.getSeconds())}`,
    iso: `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())}T${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}` };
};
const r3 = (v) => Math.round(v * 1000) / 1000;

export class SimAs2Link extends EventTarget {
  /** @param {{timeScale?: number, tickMs?: number}} [o] faster flights and status (tests) */
  constructor({ timeScale = 1, tickMs = TICK_MS } = {}) {
    super();
    this.timeScale = timeScale;
    this.tickMs = tickMs;
    this.phase = 'idle';
    this.message = '';
    this.lines = [];
    this.radioFree = true;
    this.result = null;
    this.swarmFlight = null;
    /** @type {Map<string, object>} the drones Aerostack2 reports: name -> state */
    this.drones = new Map();
    this.flights = []; // finished flight logs, newest last
    this.f = null; // the flight in progress
    this._timer = null;
    this.status = this._status();
  }

  /** Seconds on the simulation's clock. */
  now() {
    return (performance.now() / 1000) * this.timeScale;
  }

  start() {
    if (this._timer) return;
    this._timer = setInterval(() => this._tick(), this.tickMs);
    this._tick();
  }

  /** No more status (the demo is over). A flight in progress is played to its end first. */
  pause() {
    if (this.flying || !this._timer) return;
    clearInterval(this._timer);
    this._timer = null;
  }

  get connected() {
    return true;
  }

  get flying() {
    return this.phase !== 'idle';
  }

  _emit(type, detail) {
    this.dispatchEvent(new CustomEvent(type, { detail }));
  }

  _line(text) {
    this.lines = [...this.lines, text].slice(-200);
    this._emit('line', text);
  }

  _setPhase(phase, message) {
    this.phase = phase;
    this.message = message;
  }

  // ---------------------------------------------------------------- the network helper's operations

  /**
   * Multi mode's Take off all. Drones may carry `battery` (V), the reading the page had
   * before handing them over; the real helper reads it from Aerostack2 instead.
   */
  swarmTakeoff(drones, height, setup) {
    const why = swarmRequestProblem(drones, height, setup) ?? (this.flying ? 'A flight is already in progress.' : null);
    if (why) {
      setTimeout(() => this._emit('error', why));
      return true;
    }
    const names = drones.map((d) => d.name);
    const t = this.now();
    this.lines = [];
    this.result = null;
    this.radioFree = false;
    this.drones.clear();
    this.swarmFlight = { names, height, setup };
    this.f = {
      names, height, setup, stage: 'starting', tStage: t,
      batteries: Object.fromEntries(drones.map((d, i) => [d.name, Number.isFinite(d.battery) ? d.battery : 4.0 - 0.03 * i])),
      cancelled: false, landing: false, hovering: false, tookOff: false,
    };
    this._setPhase('starting', `Starting Aerostack2 for ${names.join(', ')}`);
    this._line(`Aerostack2 started for ${names.join(', ')} (${1 + 3 * names.length} processes): the demo's, nothing runs`);
    this.start();
    return true;
  }

  /** LAND ALL (ns null): the script's one Ctrl+C. One drone: Aerostack2 lands that one. */
  swarmLand(ns = null) {
    if (ns === null) return this.land();
    this._landDrone(this.drones.get(ns));
    return true;
  }

  /** STOP ALL (ns null): every drone's kill switch, and the script ends. One drone: its kill switch. */
  swarmStop(ns = null) {
    if (ns === null) return this.stop();
    this._kill(this.drones.get(ns));
    return true;
  }

  land() {
    if (this.f) this.f.cancelled = true;
    return true;
  }

  stop() {
    if (!this.f) return true;
    for (const d of this.drones.values()) this._kill(d);
    this.f.cancelled = true;
    this._line('KILL SWITCH: motors cut (Flight Deck STOP ALL)');
    return true;
  }

  takeoff() {
    setTimeout(() => this._emit('error', 'The demo flies the single drone itself (Single mode, Take off).'));
    return true;
  }

  drive() {
    return false;
  }

  listFlights() {
    setTimeout(() => this._emit('flights', this.flights.map((log) => ({
      id: log.id, drone: log.drone, setup: log.setup, started: log.started, how: log.how,
      seconds: log.pose.t[log.pose.t.length - 1] - log.pose.t[0],
    })).reverse()));
    return true;
  }

  getFlight(id) {
    const log = this.flights.find((f) => f.id === id) ?? null;
    setTimeout(() => this._emit('flightlog', { id, log }));
    return true;
  }

  // ---------------------------------------------------------------- the flight

  _tick() {
    const now = this.now();
    for (const d of this.drones.values()) this._step(d, now);
    if (this.f) this._advance(now); // after the drones moved: its lines come with the states they describe
    for (const d of this.drones.values()) this._record(d, now);
    this.status = this._status();
    this._emit('status', this.status);
  }

  /** The helper's and swarm_hold.py's sequence (as2_helper.py _fly_swarm, swarm_hold.py main). */
  _advance(now) {
    const f = this.f;
    const ds = () => f.names.map((n) => this.drones.get(n)).filter(Boolean);
    const list = f.names.join(', ');
    const since = now - f.tStage;
    const next = (stage) => {
      f.stage = stage;
      f.tStage = now;
    };
    switch (f.stage) {
      case 'starting':
        if (f.cancelled) this._abort(now, 'Cancelled before take-off');
        else if (since >= STEPS_S.start) {
          next('connecting');
          this._setPhase('connecting', `Waiting for Aerostack2 to connect to ${list}`);
        }
        break;
      case 'connecting': {
        if (f.cancelled) {
          this._abort(now, 'Cancelled before take-off');
          break;
        }
        // one by one, as the Crazyflie platform reaches each drone over the radio: at most one
        // more per status, also after the page was held back
        const n = Math.min(f.names.length, Math.floor(since / STEPS_S.connectEach) + 1, this.drones.size + 1);
        f.names.slice(0, n).forEach((name, i) => {
          if (!this.drones.has(name)) this.drones.set(name, this._newDrone(name, i, now));
        });
        if (n === f.names.length && since >= f.names.length * STEPS_S.connectEach) {
          next('preflight');
          this._setPhase('preflight', 'swarm_hold.py: preflight checks');
          this._line(`Batteries: ${ds().map((d) => `${d.name} ${d.battery.toFixed(2)} V`).join(', ')}`);
          if (f.setup === 'optitrack' && f.names.length > 1) {
            let closest = Infinity;
            for (const a of ds()) for (const b of ds()) if (a !== b) closest = Math.min(closest, Math.hypot(a.x - b.x, a.y - b.y));
            this._line(`Positions: closest pair ${closest.toFixed(2)} m apart (at least ${MIN_SEPARATION_M} m)`);
          } else if (f.setup === 'flow') {
            this._line('Positions: each drone measures from where it started (Flow deck), so their distances cannot be '
              + 'checked here: they must stand at least 1 m apart.');
          }
        }
        break;
      }
      case 'preflight':
        if (f.cancelled) {
          this._line('Ctrl+C before arming: nothing to stop');
          this._abort(now, 'cancelled before take-off', false);
        } else if (since >= STEPS_S.preflight) {
          for (const d of ds()) Object.assign(d, { armed: true, state: 'LANDED' }); // armed, offboard: on the floor
          next('arming');
        }
        break;
      case 'arming':
        if (f.cancelled) {
          // swarm_hold.py: Ctrl+C after arming, before the climb: nothing in the air, disarm them
          this._line('Ctrl+C: landing them all. Press Ctrl+C again to cut every motor.');
          for (const d of ds()) if (d.state === 'LANDED') Object.assign(d, { state: 'DISARMED', armed: false });
          this._line(`Disarmed: ${ds().filter((d) => d.state === 'DISARMED').map((d) => d.name).join(', ')}`);
          this._abort(now, 'cancelled before take-off', false);
        } else if (since >= STEPS_S.arm) {
          this._line(`Taking off to ${f.height.toFixed(2)} m: ${list}`);
          for (const d of ds()) if (d.state === 'LANDED') d.state = 'TAKING_OFF';
          f.tookOff = true;
          next('flying');
        }
        break;
      case 'flying': {
        const up = ds().filter((d) => AIRBORNE.has(d.state));
        if (!f.hovering && ds().every((d) => d.state === 'FLYING')) {
          f.hovering = true;
          f.tHover = now;
          this._line(`Hovering: ${list}. Land all and STOP ALL are in Flight Deck (at most ${HOLD_LIMIT_S} s, then they land by themselves).`);
        }
        if (!f.landing) {
          if (f.cancelled) {
            f.landing = true;
            this._line('Ctrl+C: landing them all. Press Ctrl+C again to cut every motor.');
            if (up.length) this._line(`Landing: ${up.map((d) => d.name).join(', ')}`);
            for (const d of up) this._landDrone(d);
          } else if (f.hovering && now - f.tHover > HOLD_LIMIT_S) {
            f.landing = true;
            this._line(`Hold limit of ${HOLD_LIMIT_S} s reached: landing`);
            this._line(`Landing: ${up.map((d) => d.name).join(', ')}`);
            for (const d of up) this._landDrone(d);
          } else if (!up.length) {
            f.landing = true;
            this._line('Every drone is down (landed or stopped from Flight Deck)');
          }
        }
        if (f.landing && ds().every((d) => d.state === 'DISARMED' || d.state === 'EMERGENCY')) {
          const down = ds().filter((d) => d.state === 'DISARMED').map((d) => d.name);
          this._line(down.length ? `Disarmed: ${down.join(', ')}` : 'Every drone was stopped (kill switch): power-cycle them');
          this._line(`Battery now: ${ds().map((d) => `${d.name} ${d.battery.toFixed(2)} V`).join(', ')}`);
          this.result = { flew: true, text: `swarm_hold.py ended (exit code 0): ${this.lines[this.lines.length - 1]}` };
          this._setPhase('landed', 'swarm_hold.py ended (exit code 0)');
          next('stopping');
        }
        break;
      }
      case 'stopping':
        if (this.phase !== 'stopping' && since >= 0.3) {
          this._setPhase('stopping', 'Stopping Aerostack2 so Flight Deck can have the Crazyradio back');
        }
        if (since >= 0.3 + STEPS_S.stop) {
          // Aerostack2 stopped: the swarm monitor hears the drones no more
          for (const d of this.drones.values()) this._finishRecord(d, now, true);
          this.drones.clear();
          this.f = null;
          this.swarmFlight = null;
          this.radioFree = true;
          this._setPhase('idle', this.lines[this.lines.length - 1] ?? '');
        }
        break;
      default:
        break;
    }
  }

  _abort(now, why, say = true) {
    if (say) this._line(`NOT FLYING: ${why}`);
    this.result = { flew: false, text: why };
    this._setPhase('aborted', say ? why : `Did not take off: ${why}`);
    this.f.stage = 'stopping';
    this.f.tStage = now;
  }

  _newDrone(name, i, now) {
    const shared = this.f.setup === 'optitrack';
    const [px, py] = PLACES[i % PLACES.length];
    return {
      name, index: i, t: now, z: 0, state: 'DISARMED', armed: false, battery: this.f.batteries[name],
      // OptiTrack: one frame for all. Flow deck: each drone's own estimate, from where it started.
      x: shared ? px + 3 * Math.floor(i / PLACES.length) : 0, y: shared ? py : 0,
      sway: 0.7 * i, landAfterClimb: false, downAt: null, setup: shared ? 'optitrack' : 'flow', rec: null,
    };
  }

  _landDrone(d) {
    if (!d) return;
    if (d.state === 'FLYING') d.state = 'LANDING';
    else if (d.state === 'TAKING_OFF') d.landAfterClimb = true; // Aerostack2 cannot land mid-climb
  }

  _kill(d) {
    if (d && ['TAKING_OFF', 'FLYING', 'LANDING', 'LANDED'].includes(d.state)) Object.assign(d, { state: 'EMERGENCY', armed: false });
  }

  _step(d, now) {
    const dt = Math.max(0, now - d.t);
    d.t = now;
    const h = this.f?.height ?? 0.5;
    if (d.state === 'TAKING_OFF') {
      d.z = Math.min(h, d.z + SPEED * dt);
      if (d.z >= h) d.state = d.landAfterClimb ? 'LANDING' : 'FLYING';
    } else if (d.state === 'LANDING') {
      d.z = Math.max(0, d.z - SPEED * dt);
      if (d.z === 0) Object.assign(d, { state: 'LANDED', downAt: now });
    } else if (d.state === 'LANDED' && d.downAt !== null && now - d.downAt > 0.5) {
      Object.assign(d, { state: 'DISARMED', armed: false, downAt: null }); // Aerostack2's land behaviour disarms on touchdown
    } else if (d.state === 'EMERGENCY') {
      d.z = Math.max(0, d.z - 3 * dt);
    }
    if (d.armed) d.battery = Math.max(3.3, d.battery - 0.0005 * dt); // a hovering Crazyflie's sag, roughly
  }

  /**
   * Where it is now: a little sway in the air, as a hover drifts. It grows from the floor and
   * fades back to it, so the path never jumps (a jump would read as a speed in Review).
   */
  _pose(d, now) {
    const k = AIRBORNE.has(d.state) ? Math.min(1, d.z / 0.15) : 0;
    const a = now + d.sway;
    return {
      x: d.x + k * 0.03 * Math.sin(0.9 * a), y: d.y + k * 0.03 * Math.cos(0.7 * a), z: d.z + k * 0.008 * Math.sin(1.3 * a),
      qx: 0, qy: 0, qz: 0, qw: 1,
    };
  }

  _status() {
    const now = this.now();
    const swarm = [...this.drones.values()].map((d) => {
      const p = this._pose(d, now);
      return {
        name: d.name, setup: d.setup, active: true, connected: true, armed: d.armed, state: d.state, infoAge: 0.05,
        battery: r3(d.battery), poseAge: 0.05,
        pose: { x: r3(p.x), y: r3(p.y), z: r3(p.z), qx: 0, qy: 0, qz: 0, qw: 1 },
      };
    });
    // The demo's arena: every rigid body named like a drone is tracked (120 frames/s, as measured on crazy01).
    const rates = new Proxy({}, { get: (_, name) => (typeof name === 'string' ? 120 : undefined) });
    return {
      ev: 'status', phase: this.phase, message: this.message, as2: null, pose: null, battery: null, ros: true,
      rosError: null, simulated: true, radioFree: this.radioFree, tmux: false, result: this.result, drive: false,
      optitrack: { topic: '/optitrack/rigid_bodies', body: 'crazy01', minHz: 30, stream: true, bodies: [], seen: true, hz: 120, rates },
      swarm, swarmFlight: this.swarmFlight,
    };
  }

  // ---------------------------------------------------------------- flight logs (as2_helper.py FlightRecorder)

  _record(d, now) {
    const r = d.rec ??= {
      start: null, pose: { t: [], x: [], y: [], z: [], yaw: [] }, battery: { t: [], v: [] }, events: [],
      ref: { t: [], x: [], y: [], z: [] },
      state: d.state, armed: d.armed, airborne: false, disarmedAt: null, floorAt: null, done: false,
    };
    if (r.done) return;
    const p = this._pose(d, now);
    r.pose.t.push(now);
    r.pose.x.push(p.x);
    r.pose.y.push(p.y);
    r.pose.z.push(p.z);
    r.pose.yaw.push(0);
    if (!r.battery.t.length || now - r.battery.t[r.battery.t.length - 1] >= REC.batteryDt) {
      r.battery.t.push(now);
      r.battery.v.push(d.battery);
    }
    // Aerostack2's setpoint (motion_reference/pose), as the real recorder keeps it: the position
    // take-off and the hover hold the drone at its place, at the height; the landing is by speed.
    if (this.f && (d.state === 'TAKING_OFF' || d.state === 'FLYING')) {
      r.ref.t.push(now);
      r.ref.x.push(d.x);
      r.ref.y.push(d.y);
      r.ref.z.push(this.f.height);
    }
    if (r.start === null && (d.armed || AIRBORNE.has(d.state))) r.start = Math.max(r.pose.t[0], now - REC.preS);
    const ev = (kind) => r.events.push({ t: now, kind });
    if (d.armed !== r.armed) ev(d.armed ? 'armed' : 'disarmed');
    if (d.state !== r.state) {
      if (d.state === 'TAKING_OFF') ev('takeoff');
      else if (d.state === 'FLYING' && r.state === 'TAKING_OFF') ev('flying');
      else if (d.state === 'LANDING') ev('landing');
      else if ((d.state === 'LANDED' || d.state === 'DISARMED') && AIRBORNE.has(r.state)) ev('landed');
      else if (d.state === 'EMERGENCY' && !r.events.some((e) => e.kind === 'stop')) ev('stop');
      if (AIRBORNE.has(d.state)) r.airborne = true;
    }
    r.state = d.state;
    r.armed = d.armed;
    r.disarmedAt = d.armed ? null : (r.disarmedAt ?? now);
    const down = r.airborne && ['LANDED', 'DISARMED', 'EMERGENCY'].includes(d.state);
    r.floorAt = down ? (r.floorAt ?? now) : null;
    if (r.airborne && ((r.disarmedAt !== null && now - r.disarmedAt >= REC.endAfterDisarmS)
      || (r.floorAt !== null && now - r.floorAt >= REC.endOnFloorS))) this._finishRecord(d, now);
  }

  _finishRecord(d, now, gone = false) {
    const r = d.rec;
    if (!r || r.done) return;
    r.done = true;
    if (!r.airborne || r.start === null) return;
    const i0 = r.pose.t.findIndex((t) => t >= r.start);
    const T = (t) => r3(t - r.start); // the simulation's seconds: speeds stay true at any timeScale
    const pick = (a) => a.slice(i0);
    const wall = Date.now() - ((now - r.start) / this.timeScale) * 1000;
    const s = stamp(wall);
    const setup = this.f?.setup ?? d.setup;
    const log = {
      format: 'flightdeck-log', version: 1, id: `${s.id}_${d.name}`, drone: d.name, setup, source: 'aerostack2',
      started: s.iso, how: 'Flight Deck swarm take-off (the demo: simulated drones)',
      path: setup === 'optitrack' ? 'OptiTrack, through Aerostack2 (simulated)' : "Aerostack2's pose: the Flow-deck estimate (simulated)",
      pose: {
        t: pick(r.pose.t).map(T), x: pick(r.pose.x).map(r3), y: pick(r.pose.y).map(r3),
        z: pick(r.pose.z).map(r3), yaw: pick(r.pose.yaw).map(r3),
      },
      battery: {
        t: r.battery.t.filter((t) => t >= r.start).map(T),
        v: r.battery.v.filter((_, k) => r.battery.t[k] >= r.start).map(r3),
      },
      events: r.events.filter((e) => e.t >= r.start).map((e) => ({ t: T(e.t), kind: e.kind })),
      target: { z: this.f?.height ?? this.swarmFlight?.height ?? null },
    };
    const k = r.ref.t.map((t, j) => (t >= r.start ? j : -1)).filter((j) => j >= 0);
    if (k.length > 1) {
      log.ref = { t: k.map((j) => T(r.ref.t[j])), x: k.map((j) => r3(r.ref.x[j])), y: k.map((j) => r3(r.ref.y[j])), z: k.map((j) => r3(r.ref.z[j])) };
    }
    if (gone && !log.events.some((e) => e.kind === 'landed' || e.kind === 'stop')) return; // half a flight: not worth a review
    if (log.pose.t.length < 2) return;
    this.flights.push(log);
    this._emit('flight', log);
  }
}
