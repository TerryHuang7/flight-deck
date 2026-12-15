// Overview tab: 3D attitude, status tiles, supervisor flags, live charts,
// motors, position trail and drone info. Pulls the latest values from the
// session's telemetry store on each animation frame (about 30 per second).

import { $, el, setText, prefersReducedMotion } from './dom.js';
import { Drone3D } from './drone3d.js';
import { StripChart } from './stripchart.js';
import {
  SUPERVISOR_BITS, decodeSupervisor, deckLabel, THRESHOLDS, ESTIMATORS, CONTROLLERS, flowDeckState, startedDecks,
} from '../diagnostics.js';

const PM_STATES = ['on battery', 'charging', 'charged', 'low power', 'shutting down'];
const FLAG_CLASS = {
  'can be armed': 'good', 'can fly': 'good',
  'is tumbled': 'fail', 'is locked': 'fail', 'is crashed': 'fail', 'deck fault': 'fail',
};
const FRAME_MS = 33;
const TRAIL_MS = 20000;
// Decks that measure height (downward range sensor) or give a position fix.
// Without one, the firmware still logs range.zrange (as 0) and stateEstimate.z
// follows the barometer, which is not a height above the table.
const RANGE_DECKS = { bcFlow: 'Flow deck', bcFlow2: 'Flow deck', bcZRanger: 'Z-ranger', bcZRanger2: 'Z-ranger' };
const POSITION_DECKS = ['bcFlow', 'bcFlow2', 'bcLighthouse4', 'bcLoco', 'bcDWM1000'];

/** One-line flight state from supervisor.info, most urgent first. */
export function flightState(bits) {
  if (bits === undefined) return { cls: 'info', text: 'Unknown', sub: 'This firmware has no supervisor.info' };
  const f = Object.fromEntries(decodeSupervisor(bits).map((x) => [x.label, x.set]));
  if (f['is locked']) return { cls: 'fail', text: 'Locked', sub: 'Switch the drone off and on to clear it' };
  if (f['is crashed']) return { cls: 'fail', text: 'Crashed', sub: 'Restart the drone before flying again' };
  if (f['is tumbled']) return { cls: 'fail', text: 'Tumbled', sub: 'The drone is upside down' };
  if (f['deck fault']) return { cls: 'fail', text: 'Deck fault', sub: 'A deck reported a hardware fault' };
  if (f['is flying']) return { cls: 'info', text: 'Flying', sub: 'The controller is producing thrust' };
  if (f['is armed']) {
    return f['auto arm']
      ? { cls: 'good', text: 'Ready to fly', sub: 'Armed automatically (brushed platform)' }
      : { cls: 'warn', text: 'Armed', sub: 'Brushless motors may idle: keep hands clear' };
  }
  if (f['can be armed']) {
    return { cls: 'good', text: 'Ready to arm', sub: f['auto arm'] ? 'Arms automatically' : 'Your flight code arms it (brushless)' };
  }
  return { cls: 'warn', text: 'Not ready', sub: 'The supervisor\'s pre-flight checks have not passed' };
}

/**
 * Live numbers in fixed-width slots, so a changing value never changes the line's
 * width, and with it the wrapping, the tile's height and the layout below.
 * parts: plain strings and [key, width in digits] slots; values: {key: text}.
 */
function setSlots(id, parts, values) {
  const node = $(id);
  if (node.dataset.slots !== '1') {
    node.replaceChildren(...parts.map((p) => (typeof p === 'string' ? p
      : el('span', { class: 'slot', style: `--w: ${p[1]}`, 'data-k': p[0] }))));
    node.dataset.slots = '1';
  }
  for (const span of node.querySelectorAll('.slot')) {
    const t = values[span.dataset.k] ?? '–';
    if (span.textContent !== t) span.textContent = t;
  }
}

export class Overview {
  constructor() {
    this.session = null;
    // Multi mode: a click on a drone of the lineup follows it (onFleetPick, set by the page).
    // A click on a drone in the 3D view follows it: the lineup (Multi mode, by URI) or the swarm (by name).
    this.drone = new Drone3D($('drone3d'), {
      onPick: (key, kind) => (kind === 'swarm' ? this.onSwarmPick?.(key) : this.onFleetPick?.(key)),
    });
    /** @type {((key: string) => void)|null} */
    this.onFleetPick = null;
    /** @type {((name: string) => void)|null} */
    this.onSwarmPick = null;
    this.charts = [
      new StripChart($('chart-att'), {
        title: 'Roll and pitch', unit: '°', minSpan: 10, format: (v) => v.toFixed(1),
        series: [{ key: 'stabilizer.roll', label: 'Roll', color: '--series-1' }, { key: 'stabilizer.pitch', label: 'Pitch', color: '--series-2' }],
      }),
      new StripChart($('chart-gyro'), {
        title: 'Gyroscope', unit: '°/s', minSpan: 12, format: (v) => v.toFixed(1),
        series: [{ key: 'gyro.x', label: 'x', color: '--series-1' }, { key: 'gyro.y', label: 'y', color: '--series-2' }, { key: 'gyro.z', label: 'z', color: '--series-3' }],
      }),
      new StripChart($('chart-acc'), {
        title: 'Accelerometer', unit: 'g', minSpan: 0.4, format: (v) => v.toFixed(3),
        series: [{ key: 'acc.x', label: 'x', color: '--series-1' }, { key: 'acc.y', label: 'y', color: '--series-2' }, { key: 'acc.z', label: 'z', color: '--series-3' }],
      }),
    ];
    this._buildFlags();
    this._buildMotors();
    this.trailCanvas = $('trail');
    this._readTrailTheme();
    this._rate = { t: 0, n: 0, pps: 0 };
    this._lastFrame = 0;
    this._idleYaw = 0;
    $('btn-axes').addEventListener('click', (e) => {
      this.drone.showAxes = !this.drone.showAxes;
      e.currentTarget.setAttribute('aria-pressed', String(this.drone.showAxes));
      this.drone.draw();
    });
    $('btn-follow').addEventListener('click', (e) => {
      this.drone.followYaw = !this.drone.followYaw;
      e.currentTarget.setAttribute('aria-pressed', String(this.drone.followYaw));
      this.drone.draw();
    });
    $('btn-resetview').addEventListener('click', () => this.drone.resetView());
    $('btn-path').addEventListener('click', () => this.setView(this.drone.mode === 'path' ? 'attitude' : 'path'));
    $('btn-clearpath').addEventListener('click', () => this.drone.clearTrace());
    this._onTelemetry = this._onTelemetry.bind(this);
    this._airborne = false;
    this._loop = this._loop.bind(this);
    requestAnimationFrame(this._loop);
    this.reset();
  }

  _buildFlags() {
    this.flagEls = SUPERVISOR_BITS.map((label) => {
      const li = el('li', { class: FLAG_CLASS[label] ?? '' }, el('i', { class: 'dot' }), label);
      $('flags').append(li);
      return li;
    });
  }

  _buildMotors() {
    this.motorEls = [1, 2, 3, 4].map((i) => {
      const fill = el('div', { class: 'motor-fill' });
      const value = el('b', {}, '–');
      $('motors').append(el('div', { class: 'motor' }, el('div', { class: 'motor-track' }, fill), value, el('span', {}, `M${i}`)));
      return { fill, value };
    });
  }

  readTheme() {
    this.drone.readTheme();
    for (const c of this.charts) c.readTheme();
    this._readTrailTheme();
    this._drawTrail();
  }

  /** Colours for the trail, read once per theme (not on every frame). */
  _readTrailTheme() {
    const cs = getComputedStyle(this.trailCanvas);
    const v = (n) => cs.getPropertyValue(n).trim();
    this.trailTheme = {
      grid: v('--grid'), base: v('--baseline'), ink: v('--text-tertiary'), line: v('--series-1'), surface: v('--surface'),
    };
  }

  /** 'attitude' (the drone close up) or 'path' (the room and the path flown). */
  setView(mode) {
    this.drone.setMode(mode);
    const path = mode === 'path';
    $('btn-path').setAttribute('aria-pressed', String(path));
    // Its space is always kept, so the other view buttons never jump at take-off.
    $('btn-clearpath').style.visibility = path ? '' : 'hidden';
    setText('stage-title', path ? 'Flight path' : 'Attitude');
  }

  /**
   * Every log packet, on any tab: the path keeps recording while another tab is
   * open, and a take-off switches to the path view (the camera zooms out).
   */
  _onTelemetry(e) {
    const s = this.session;
    if (!s || this.swarm) return; // swarm mode: the helper's poses drive the view
    const v = e.detail;
    if ('stateEstimate.x' in v && this.showPosition) {
      this.drone.setPosition(v['stateEstimate.x'], v['stateEstimate.y'], v['stateEstimate.z']);
    }
    const info = s.telemetry.get('supervisor.info');
    const airborne = !!s.flight?.active || (Number.isFinite(info) && ((info >> 4) & 1) === 1);
    if (airborne && !this._airborne && this.showPosition) {
      this.drone.clearTrace();
      this.drone.pathLabel = 'Estimated path';
      this.setView('path');
    }
    this._airborne = airborne;
  }

  /**
   * Aerostack2 flies the drone and has the Crazyradio: the 3D view follows its pose
   * (OptiTrack, through Aerostack2), relayed by the helper. Degrees, firmware
   * conventions (pitch nose-up positive), metres.
   */
  showExternal({ x, y, z, roll, pitch, yaw }, label = 'OptiTrack path (Aerostack2)') {
    if (!this.external) {
      this.external = true;
      $('stage-empty').hidden = true;
      this.drone.clearPosition();
      this.drone.clearTrace();
      this.drone.alignOnNextSample();
      this.drone.pathLabel = label;
      this.setView('path');
    }
    this.drone.setAttitude(roll, pitch, yaw);
    this.drone.setPosition(x, y, z);
    setText('ro-roll', roll.toFixed(1));
    setText('ro-pitch', pitch.toFixed(1));
    setText('ro-yaw', yaw.toFixed(1));
  }

  /** The Aerostack2 flight is over. The path stays on screen until the next take-off. */
  endExternal() {
    this.external = false;
  }

  /**
   * Swarm mode: every drone in the path view; the followed one also as the model, with its
   * attitude in the readouts (degrees, firmware conventions, as showExternal).
   * @param {Array<{name, color, pos, yaw, roll, pitch, state, stale}>} drones positions in metres
   * @param {string|null} focus the followed drone
   * @param {object|null} closest {a, b, d, level}, or null when it is not known
   */
  showSwarm(drones, focus, closest) {
    if (!this.swarm) {
      this.swarm = true;
      this.external = false;
      $('stage-empty').hidden = true;
      this.drone.clearPosition();
      // The room as it is, not turned to a drone's heading: the lineup and the swarm view then
      // share one frame, and the camera only zooms out between them.
      if (!this.session) this.drone.clearHeading();
      this.setView('path');
    }
    // Every drone is drawn as the model by the fleet view; the readouts are the followed one's.
    const f = drones.find((d) => d.name === focus && d.pos);
    if (f) {
      setText('ro-roll', Number.isFinite(f.roll) ? f.roll.toFixed(1) : '–');
      setText('ro-pitch', Number.isFinite(f.pitch) ? f.pitch.toFixed(1) : '–');
      setText('ro-yaw', Number.isFinite(f.yaw) ? f.yaw.toFixed(1) : '–');
    } else {
      for (const id of ['ro-roll', 'ro-pitch', 'ro-yaw']) setText(id, '–');
    }
    this.drone.setFleet(drones, { focus: f ? focus : null, closest });
  }

  /**
   * Multi mode: the 3D view shows every drone of the fleet side by side, read from
   * `source()` every frame: {drones: [{key, name, color, roll, pitch, yaw, state, blinking}],
   * focus: the followed one, or null}. The path and follow views need one drone's position
   * and heading, so they wait until the fleet is gone.
   */
  showFleet(source) {
    this.fleetSource = source;
    $('stage-empty').hidden = true;
    this.setView('attitude');
    for (const id of ['btn-path', 'btn-follow']) {
      const b = $(id);
      b.dataset.title = b.title;
      b.disabled = true;
      b.title = 'Needs one drone\'s position and heading: open a drone alone (Single mode)';
    }
  }

  endFleet() {
    if (!this.fleetSource) return;
    this.fleetSource = null;
    this.drone.setLineup(null);
    for (const id of ['btn-path', 'btn-follow']) {
      const b = $(id);
      b.disabled = false;
      b.title = b.dataset.title ?? '';
    }
    if (!this.session) this.reset();
    // Take off all: the swarm view has taken over from the lineup, and stays.
    if (this.swarm) $('stage-empty').hidden = true;
    else setText('stage-title', 'Attitude');
  }

  /** Back to one drone: the swarm has landed or gone. With no drone and no fleet, back to the empty stage. */
  endSwarm() {
    if (!this.swarm) return;
    this.swarm = false;
    this.drone.setFleet(null);
    this.drone.clearPosition();
    if (!this.session && !this.fleetSource) {
      this.setView('attitude');
      this.reset();
    }
  }

  attach(session) {
    this.session = session;
    session.addEventListener('telemetry', this._onTelemetry);
    this._airborne = false;
    const fitted = new Set((session.decks ?? []).filter((d) => d.value).map((d) => d.name));
    const range = Object.keys(RANGE_DECKS).find((d) => fitted.has(d));
    this.flowDeck = flowDeckState(session);
    // A Flow deck with a dead height sensor logs a height of 0: not a measurement.
    this.sensors = { range: range && this.flowDeck.code !== 'laser' ? RANGE_DECKS[range] : null, positioning: POSITION_DECKS.some((d) => fitted.has(d)) };
    for (const c of this.charts) c.setSource(session.telemetry);
    $('stage-empty').hidden = true;
    this.drone.alignOnNextSample();
    this._updateNotes();
    this._renderDroneInfo();
  }

  /** The flight setup changes what position means (setups.js). */
  setSetup(setup) {
    this.setup = setup;
    this._updateNotes();
  }

  _updateNotes() {
    const note = $('pos-note');
    const mocap = this.setup?.id === 'optitrack';
    this.showPosition = !!this.session && !mocap && this.sensors.positioning;
    if (!this.showPosition) this.drone.clearPosition();
    this.drone.pathNote = mocap
      ? 'OptiTrack setup: the position reaches the drone through Aerostack2, not this page.'
      : 'No Flow deck: the drone has no position estimate to draw.';
    if (!this.session) {
      note.hidden = true;
      return;
    }
    if (mocap) {
      note.className = 'card-note';
      note.textContent = 'OptiTrack setup: the position comes from Motive through Aerostack2, and only while Aerostack2 is connected, so this page cannot show it.';
    } else if (!this.sensors.positioning || this.flowDeck.code === 'laser') {
      note.className = 'card-note warn';
      note.textContent = `${this.flowDeck.summary}. Preflight says what to do.`;
    } else {
      note.className = 'card-note';
      note.textContent = 'The drone\'s own position estimate: what Aerostack2\'s raw odometry reads.';
    }
    note.hidden = false;
  }

  detach() {
    this.session?.removeEventListener('telemetry', this._onTelemetry);
    this.session = null;
    this.drone.clearHeading();
    this.drone.clearPosition();
    this.drone.clearTrace();
    this.setView('attitude');
    for (const c of this.charts) c.setSource(null);
    this.reset();
  }

  setPaused(p) {
    for (const c of this.charts) c.setPaused(p);
  }

  reset() {
    $('stage-empty').hidden = false;
    for (const id of ['ro-roll', 'ro-pitch', 'ro-yaw', 'batt-v', 'link-q', 'height-v']) setText(id, '–');
    for (const id of ['batt-sub', 'link-sub']) delete $(id).dataset.slots;
    setText('batt-sub', 'Not connected');
    setText('link-sub', 'Not connected');
    setText('state-text', 'Offline');
    setText('state-sub', 'Connect a drone to see its state');
    setText('height-sub', '–');
    $('state-icon').className = 'status-icon';
    for (const m of ['batt-meter', 'link-meter']) this._meter(m, 0, 'neutral');
    delete $('tile-batt').dataset.health;
    for (const li of this.flagEls) li.classList.remove('on');
    for (const m of this.motorEls) {
      m.fill.style.height = '0';
      m.value.textContent = '–';
    }
    $('pos-kv').replaceChildren();
    $('pos-note').hidden = true;
    this.sensors = { range: null, positioning: false };
    this.showPosition = false;
    $('drone-kv').replaceChildren(el('dt', {}, 'Status'), el('dd', {}, 'Not connected'));
    $('deck-chips').replaceChildren();
    for (const c of this.charts) c.render(performance.now());
    this._drawTrail();
  }

  _renderDroneInfo() {
    const s = this.session;
    const info = s.cf.info;
    const rows = [
      ['Device', info.deviceType ?? 'unknown'],
      ['Firmware', info.firmware ?? 'unknown'],
      ['Radio', `${s.radio.productName} ${s.radio.versionString}`],
      ['URI', s.uri],
    ];
    if (s.cpuId) rows.push(['CPU id', s.cpuId]);
    if (s.stabilizer.estimator !== undefined) rows.push(['Estimator', ESTIMATORS[s.stabilizer.estimator] ?? String(s.stabilizer.estimator)]);
    if (s.stabilizer.controller !== undefined) rows.push(['Controller', CONTROLLERS[s.stabilizer.controller] ?? String(s.stabilizer.controller)]);
    const done = s.timings?.find(([k]) => k === 'connected');
    if (done) {
      const at = Object.fromEntries(s.timings);
      const span = (a, b) => ((at[b] - at[a]) / 1000).toFixed(1);
      rows.push(['Connected in', `${(done[1] / 1000).toFixed(1)} s (tables ${span('toc', 'params')} s, settings ${span('params', 'telemetry')} s, telemetry ${span('telemetry', 'connected')} s)`]);
    }
    $('drone-kv').replaceChildren(...rows.flatMap(([k, v]) => [el('dt', {}, k), el('dd', {}, v)]));
    const decks = startedDecks(s.decks).map((n) => el('span', { class: 'deck-chip' }, deckLabel(n)));
    $('deck-chips').replaceChildren(...(decks.length ? decks : [el('span', { class: 'muted' }, 'No decks detected')]));
  }

  _meter(id, fraction, cls) {
    const m = $(id);
    m.className = `meter ${cls}`;
    m.querySelector('.meter-fill').style.width = `${Math.round(Math.max(0, Math.min(1, fraction)) * 100)}%`;
    m.setAttribute('aria-valuenow', String(Math.round(fraction * 100)));
  }

  _loop(now) {
    requestAnimationFrame(this._loop);
    // Nothing to draw while the Overview is not on screen.
    if (now - this._lastFrame < FRAME_MS || document.hidden || $('tab-overview').hidden) return;
    const dt = (now - this._lastFrame) / 1000;
    this._lastFrame = now;
    const s = this.session;
    if (this.swarm) return; // swarm mode: the helper's poses drive the view (showSwarm)
    if (this.fleetSource) {
      // Multi mode: every drone side by side, each with its own attitude; the readouts are the followed one's.
      const { drones, focus } = this.fleetSource();
      this.drone.setLineup(drones, { focus: focus?.key ?? null });
      setText('stage-title', `Fleet · ${drones.length} drone${drones.length === 1 ? '' : 's'}${focus ? ` · readouts: ${focus.name}` : ''}`);
      setText('ro-roll', Number.isFinite(focus?.roll) ? focus.roll.toFixed(1) : '–');
      setText('ro-pitch', Number.isFinite(focus?.pitch) ? focus.pitch.toFixed(1) : '–');
      setText('ro-yaw', Number.isFinite(focus?.yaw) ? focus.yaw.toFixed(1) : '–');
      return;
    }
    if (!s) {
      if (this.external) return; // Aerostack2's pose drives the view (showExternal)
      // Idle: the drone turns slowly on its own, so the page is alive before connecting.
      if (!prefersReducedMotion()) {
        this._idleYaw = ((this._idleYaw + dt * 12 + 180) % 360) - 180;
        this.drone.setAttitude(0, 0, this._idleYaw);
      }
      return;
    }
    const t = s.telemetry;
    const get = (n) => t.get(n);
    const roll = get('stabilizer.roll');
    const pitch = get('stabilizer.pitch');
    const yaw = get('stabilizer.yaw');
    this.drone.setAttitude(roll, pitch, yaw);
    setText('ro-roll', Number.isFinite(roll) ? roll.toFixed(1) : '–');
    setText('ro-pitch', Number.isFinite(pitch) ? pitch.toFixed(1) : '–');
    setText('ro-yaw', Number.isFinite(yaw) ? yaw.toFixed(1) : '–');
    const motors = ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4'].map(get);
    this.drone.setMotors(motors);
    motors.forEach((v, i) => {
      const f = Number.isFinite(v) ? v / 65535 : 0;
      this.motorEls[i].fill.style.height = `${(f * 100).toFixed(1)}%`;
      this.motorEls[i].value.textContent = Number.isFinite(v) ? `${Math.round(f * 100)}%` : '–';
    });

    // Battery
    const v = get('pm.vbat');
    if (Number.isFinite(v)) {
      setText('batt-v', v.toFixed(2));
      const level = get('pm.batteryLevel');
      const frac = Number.isFinite(level) ? level / 100 : (v - 3.0) / 1.2;
      const cls = v >= THRESHOLDS.batteryPassV ? 'good' : v >= THRESHOLDS.batteryFailV ? 'warn' : 'fail';
      this._meter('batt-meter', frac, cls === 'good' ? '' : cls);
      $('tile-batt').dataset.health = cls; // colours the shining indicator (CSS)
      const st = get('pm.state');
      setSlots('batt-sub', [['state', 0], ' · ', ['level', 3], ' %'], {
        state: PM_STATES[st] ?? 'state unknown',
        level: Number.isFinite(level) ? String(level) : '–',
      });
    }

    // Link
    const stats = s.link.stats;
    if (now - this._rate.t > 1000) {
      this._rate.pps = this._rate.t ? (stats.packetsReceived - this._rate.n) / ((now - this._rate.t) / 1000) : 0;
      this._rate.t = now;
      this._rate.n = stats.packetsReceived;
    }
    const q = stats.linkQuality;
    setText('link-q', String(Math.round(q * 100)));
    this._meter('link-meter', q, q >= THRESHOLDS.linkWarn ? '' : q >= THRESHOLDS.linkFail ? 'warn' : 'fail');
    const rssi = get('radio.rssi');
    const delay = s.delay.p95();
    setSlots('link-sub', ['delay ', ['delay', 3], ' ms · RSSI −', ['rssi', 3], ' dBm · ', ['pps', 3], ' packets/s'], {
      delay: Number.isFinite(delay) ? String(Math.min(999, Math.round(delay))) : '–',
      rssi: Number.isFinite(rssi) ? String(rssi) : '–',
      pps: String(Math.round(this._rate.pps)),
    });

    // Flight state + flags
    const bits = get('supervisor.info');
    const st = flightState(bits);
    $('state-icon').className = `status-icon ${st.cls}`;
    setText('state-text', st.text);
    setText('state-sub', st.sub);
    if (bits !== undefined) this.flagEls.forEach((li, i) => li.classList.toggle('on', ((bits >> i) & 1) === 1));

    // Height: only from a range-sensor deck.
    const zr = get('range.zrange');
    const ez = get('stateEstimate.z');
    if (this.sensors.range && Number.isFinite(zr)) {
      setText('height-v', (zr / 10).toFixed(1));
      // (Math.max: a height estimate a hair below zero would print as -0.00 and change the width.)
      setText('height-sub', `${this.sensors.range} range sensor${this.sensors.positioning && Number.isFinite(ez) ? ` · estimate ${Math.max(0, ez).toFixed(2)} m` : ''}`);
    } else {
      setText('height-v', '–');
      setText('height-sub', this.setup?.id === 'optitrack'
        ? 'No range-sensor deck: normal for OptiTrack'
        : this.flowDeck?.code === 'absent' ? 'No Flow deck detected: this setup needs one' : 'Flow deck not working: see Preflight');
    }

    // Position: only meaningful with a positioning deck.
    const pos = ['x', 'y', 'z'].map((a) => get(`stateEstimate.${a}`));
    if (this.showPosition && pos.some(Number.isFinite)) {
      const kv = $('pos-kv');
      if (!kv.childElementCount) {
        kv.append(...['x', 'y', 'z'].flatMap((a) => [el('dt', {}, a), el('dd', { id: `pos-${a}` }, '–')]));
      }
      ['x', 'y', 'z'].forEach((a, i) => setText(`pos-${a}`, Number.isFinite(pos[i]) ? `${pos[i].toFixed(2)} m` : '–'));
    }
    this._drawTrail();

    for (const c of this.charts) c.render(now);
  }

  _drawTrail() {
    const c = this.trailCanvas;
    const r = c.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const W = Math.max(1, Math.round(r.width * dpr));
    const H = Math.max(1, Math.round(r.height * dpr));
    if (c.width !== W || c.height !== H) {
      c.width = W;
      c.height = H;
    }
    const ctx = c.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = W / dpr;
    const h = H / dpr;
    ctx.clearRect(0, 0, w, h);
    const { grid, base, ink, line, surface } = this.trailTheme;
    const t = this.showPosition ? this.session?.telemetry : null;
    const xs = t?.series.get('stateEstimate.x') ?? [];
    const ys = t?.series.get('stateEstimate.y') ?? [];
    const now = performance.now();
    const n = Math.min(xs.length, ys.length);
    const pts = [];
    for (let i = 0; i < n; i++) if (now - xs[i][0] < TRAIL_MS) pts.push([xs[i][1], ys[i][1]]);
    // Top view: x (forward) up the screen, y (left) to the left. Scale fits the trail, at least +-0.5 m.
    let ext = 0.5;
    const cx = pts.length ? pts[pts.length - 1][0] : 0;
    const cy = pts.length ? pts[pts.length - 1][1] : 0;
    for (const [x, y] of pts) ext = Math.max(ext, Math.abs(x - cx) * 1.2, Math.abs(y - cy) * 1.2);
    const s = (Math.min(w, h) / 2 - 12) / ext;
    const X = (y) => w / 2 - (y - cy) * s;
    const Y = (x) => h / 2 - (x - cx) * s;
    const step = ext > 2 ? 1 : ext > 1 ? 0.5 : 0.1;
    ctx.lineWidth = 1;
    ctx.strokeStyle = grid;
    for (let g = Math.ceil((cx - ext * 2) / step) * step; g <= cx + ext * 2; g += step) {
      ctx.beginPath();
      ctx.moveTo(0, Math.round(Y(g)) + 0.5);
      ctx.lineTo(w, Math.round(Y(g)) + 0.5);
      ctx.stroke();
    }
    for (let g = Math.ceil((cy - ext * 3) / step) * step; g <= cy + ext * 3; g += step) {
      ctx.beginPath();
      ctx.moveTo(Math.round(X(g)) + 0.5, 0);
      ctx.lineTo(Math.round(X(g)) + 0.5, h);
      ctx.stroke();
    }
    ctx.strokeStyle = base;
    ctx.beginPath();
    ctx.moveTo(X(0), 0);
    ctx.lineTo(X(0), h);
    ctx.moveTo(0, Y(0));
    ctx.lineTo(w, Y(0));
    ctx.stroke();
    ctx.fillStyle = ink;
    ctx.font = '500 11.5px Barlow, system-ui, sans-serif';
    ctx.fillText(`grid ${step} m`, 6, h - 6);
    ctx.fillText('x ↑', w - 30, 14);
    if (pts.length > 1) {
      ctx.strokeStyle = line;
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.beginPath();
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(X(y), Y(x)) : ctx.moveTo(X(y), Y(x))));
      ctx.stroke();
    }
    if (pts.length) {
      const [x, y] = pts[pts.length - 1];
      ctx.fillStyle = surface;
      ctx.beginPath();
      ctx.arc(X(y), Y(x), 6, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillStyle = line;
      ctx.beginPath();
      ctx.arc(X(y), Y(x), 4, 0, 2 * Math.PI);
      ctx.fill();
    } else {
      ctx.fillText(this.session ? 'No position estimate' : 'Not connected', 6, 14);
    }
  }
}
