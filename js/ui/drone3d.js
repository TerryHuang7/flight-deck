// Live 3D view of the drone, drawn with the 2D canvas API (no WebGL, no
// libraries): a small flat-shaded mesh, perspective projection, painter's
// algorithm, a ground grid and a soft shadow. Two modes:
//  - attitude: the drone close up at the centre, turning as it turns;
//  - path: the room. The drone at its estimated position (drawn 3x its size, or it
//    would be a dot), the path it has flown, its shadow and the path's shadow on
//    the floor, and a 0.5 m grid. The camera eases out to frame the whole path, so
//    switching modes reads as a zoom.
//
// Positions are the firmware's stateEstimate.x/y/z: metres, in the estimator's
// world frame, whose yaw is stabilizer.yaw. Scene units are centimetres.
//
// Frames follow the Crazyflie body frame: x forward, y left, z up. Motor layout
// (Bitcraze, X configuration): M1 front-right, M2 back-right, M3 back-left,
// M4 front-left.
//
// Attitude input is the firmware's stabilizer.roll / .pitch / .yaw in degrees.
// stabilizer.pitch uses the firmware's legacy sign (nose up = positive), the
// opposite of a right-handed rotation about +y, so it is negated here
// (estimator_kalman.c: "pitch is inverted in the legacy coordinate system").

const DEG = Math.PI / 180;
const ARM = 4.2; // motor distance from the centre along each axis (cm)
const PROP_R = 2.9;
const GROUND_Z = -4.5;
// Camera straight behind the drone (on -x, looking along +x), so a viewer standing
// behind the real drone sees the model the same way round.
const DEFAULT_VIEW = Object.freeze({ az: 180 * DEG, el: 27 * DEG, dist: 30 });
const SHADOW_SCALE = 6;
const CM_PER_M = 100;
const PATH_VIEW = Object.freeze({ az: 180 * DEG, el: 34 * DEG });
const PATH_MODEL_SCALE = 3;
const PATH_MIN_SPAN_M = 1.0; // the path view frames at least this much
const PATH_FRAME = 2.9; // camera distance per unit of framed span (margin for the take-off spot near the bottom edge)
const GRID_M = 0.5;
const TRACE_MIN_STEP_M = 0.005; // a new path point once the estimate moved this far
const TRACE_MAX = 6000; // then the older half is thinned out
const CAMERA_TAU = 0.45; // s: the zoom between the two modes
const POSITION_TAU = 0.05; // s: hides the 20 ms steps of 50 Hz position data
const FLEET_TAU = 0.12; // s: hides the 100 ms steps of the swarm's 10 Hz poses (from the Aerostack2 helper)
const FLEET_TRAIL_MAX = 1500; // per drone; then the older half is thinned out
const FLEET_MODEL_SCALE = 3; // swarm view: each drone as the model, enlarged as one alone is (PATH_MODEL_SCALE)
const FLEET_FRAME = 2.4; // camera distance per unit of the swarm's span (closer than one drone's path view)
const FLEET_RING_CM = 9; // the coloured ring under each swarm drone, before the model's scale
const PROP_SPIN = 45; // rad/s: a swarm drone's propellers in the air (no motor values from Aerostack2)
// The hand-over between the fleet's lineup and the swarm view (Multi mode's Take off all): the
// drones glide between their lineup places and their places in the room, at this pace, while
// the camera zooms between the two views (CAMERA_TAU), so the picture never jumps.
const MORPH_TAU = 0.5; // s
const MORPH_S = 2.5; // how long a drone moves at that pace before following its poses closely again
// Multi mode (setLineup): the drones side by side, each turning with its own attitude. These
// are display places only: over the radio the drones share no frame (a Flow-deck drone
// measures from where it started), so the row says nothing about where they stand.
const LINEUP_SPACING = 21; // cm between models (a Crazyflie with its propellers is about 14 cm across)
const LINEUP_COLS = 4; // per row; more drones make more rows, further back
const LINEUP_RING = 8.5; // cm: the coloured ring each one stands on

// ---------------------------------------------------------------- vectors
/**
 * The lineup's places in scene cm for n drones: rows of LINEUP_COLS, each row centred, later
 * rows further back. The camera looks along +x from behind, so +y is the left of the screen:
 * the first drone on the left.
 */
function lineupSlots(n) {
  const rows = Math.max(1, Math.ceil(n / LINEUP_COLS));
  return Array.from({ length: n }, (_, i) => {
    const row = Math.floor(i / LINEUP_COLS);
    const inRow = row === rows - 1 ? n - row * LINEUP_COLS : LINEUP_COLS;
    const col = i % LINEUP_COLS;
    return [row * LINEUP_SPACING, ((inRow - 1) / 2 - col) * LINEUP_SPACING, 0];
  });
}

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
/** Shortest signed angle from a to b, radians. */
const angleTo = (a, b) => ((((b - a) % (2 * Math.PI)) + 3 * Math.PI) % (2 * Math.PI)) - Math.PI;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => {
  const l = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / l, a[1] / l, a[2] / l];
};
const mul = (m, v) => [
  m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
  m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
  m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
];

/** Body-to-world rotation R = Rz(yaw) Ry(pitch) Rx(roll), angles in radians. */
export function rotation(roll, pitch, yaw) {
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(roll), Math.sin(roll), Math.cos(pitch), Math.sin(pitch), Math.cos(yaw), Math.sin(yaw)];
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

// ---------------------------------------------------------------- mesh

function box(cx, cy, cz, sx, sy, sz, role, rotZ = 0) {
  const [x, y, z] = [sx / 2, sy / 2, sz / 2];
  const local = [[-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z], [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z]];
  const c = Math.cos(rotZ);
  const s = Math.sin(rotZ);
  const p = local.map(([a, b, h]) => [cx + a * c - b * s, cy + a * s + b * c, cz + h]);
  // Outward-facing, counter-clockwise seen from outside.
  return [[0, 3, 2, 1], [4, 5, 6, 7], [1, 2, 6, 5], [0, 4, 7, 3], [0, 1, 5, 4], [3, 7, 6, 2]]
    .map((f) => ({ pts: f.map((i) => p[i]), role, solid: true }));
}

function cylinder(cx, cy, z0, z1, r, n, role) {
  const ring = (z) => Array.from({ length: n }, (_, i) => {
    const a = (i / n) * 2 * Math.PI;
    return [cx + r * Math.cos(a), cy + r * Math.sin(a), z];
  });
  const b = ring(z0);
  const t = ring(z1);
  const faces = [];
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    faces.push({ pts: [b[i], b[j], t[j], t[i]], role, solid: true });
  }
  faces.push({ pts: t, role, solid: true });
  faces.push({ pts: [...b].reverse(), role, solid: true });
  return faces;
}

function disc(cx, cy, z, r, n, role) {
  return {
    pts: Array.from({ length: n }, (_, i) => {
      const a = (i / n) * 2 * Math.PI;
      return [cx + r * Math.cos(a), cy + r * Math.sin(a), z];
    }),
    role,
    solid: false,
  };
}

/** Motor centres in the body frame, index 0 = M1. */
export const MOTORS = Object.freeze([[ARM, -ARM], [-ARM, -ARM], [-ARM, ARM], [ARM, ARM]]);

function buildMesh() {
  const faces = [];
  faces.push(...box(0, 0, 0, 4.6, 4.6, 0.35, 'pcb', 45 * DEG));
  faces.push(...box(-0.2, 0, 0.55, 3.2, 1.9, 0.75, 'battery'));
  faces.push(...box(1.55, 0, 0.32, 0.9, 0.9, 0.3, 'front'));
  for (const [mx, my] of MOTORS) {
    const len = Math.hypot(mx, my);
    faces.push(...box(mx / 2, my / 2, -0.05, len, 0.7, 0.32, 'arm', Math.atan2(my, mx)));
    faces.push(...cylinder(mx, my, -0.35, 0.75, 0.62, 12, 'motor'));
  }
  return faces;
}

function propFaces(motorIndex, angle) {
  const [mx, my] = MOTORS[motorIndex];
  const front = mx > 0;
  const role = front ? 'propFront' : 'prop';
  const faces = [disc(mx, my, 0.95, PROP_R, 28, front ? 'discFront' : 'disc')];
  for (const a of [angle, angle + Math.PI]) {
    const c = Math.cos(a);
    const s = Math.sin(a);
    const w = 0.32;
    const l = PROP_R * 0.95;
    faces.push({
      pts: [[mx + w * -s, my + w * c, 0.98], [mx + l * c + w * -s * 0.4, my + l * s + w * c * 0.4, 0.98],
        [mx + l * c - w * -s * 0.4, my + l * s - w * c * 0.4, 0.98], [mx - w * -s, my - w * c, 0.98]],
      role,
      solid: false,
    });
  }
  return faces;
}

// ---------------------------------------------------------------- renderer

function cssVar(el, name, fallback) {
  const v = getComputedStyle(el).getPropertyValue(name).trim();
  return v || fallback;
}

function parseColor(c) {
  const m = /^#([0-9a-f]{6})$/i.exec(c);
  if (m) {
    const n = parseInt(m[1], 16);
    return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
  }
  return [128, 128, 128];
}

const shade = ([r, g, b], k) => `rgb(${Math.round(r * k)}, ${Math.round(g * k)}, ${Math.round(b * k)})`;
/** a, a + GRID_M, ... up to b (grid lines). */
const range = (a, b) => Array.from({ length: Math.round((b - a) / GRID_M) + 1 }, (_, i) => a + i * GRID_M);

export class Drone3D {
  /**
   * @param {HTMLCanvasElement} canvas
   * @param {{onViewChange?:()=>void}} [opts]
   */
  constructor(canvas, opts = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.opts = opts;
    this.mesh = buildMesh();
    this.target = { roll: 0, pitch: 0, yaw: 0 };
    this.att = { roll: 0, pitch: 0, yaw: 0 };
    this.motors = [0, 0, 0, 0];
    this.propAngle = [0.3, 1.2, 2.1, 0.8];
    this.mode = 'attitude';
    this.views = { attitude: { ...DEFAULT_VIEW }, path: { ...PATH_VIEW } };
    this.view = this.views.attitude;
    /** The camera as drawn: eased towards what the mode asks for (_desired). */
    this.cam = { az: DEFAULT_VIEW.az, el: DEFAULT_VIEW.el, target: [0, 0, -0.8], dist: DEFAULT_VIEW.dist, modelScale: 1 };
    /** Position estimate in metres: eased (drawn) and latest. Null without one. */
    this.pos = null;
    this.posTarget = null;
    // Swarm mode (setFleet): every drone as a marker with its name and trail; the focused one
    // also as the model, driven by setPosition/setAttitude as usual.
    this.fleet = null; // Map name -> {color, pos, posTarget, yaw, state, stale, trail}
    this.fleetFocus = null;
    this.fleetClosest = null;
    // Multi mode (setLineup): every drone as the model, side by side, each with its own attitude.
    this.lineup = null; // Map key -> {name, color, state, dim, blinking, index, slot, target, att, headingOffset}
    this.lineupFocus = null;
    this._lineupBox = null;
    /** Where each lineup drone was drawn (canvas px), for picking one with a click. */
    this._lineupHits = [];
    /** Path flown, metres, thinned to one point per TRACE_MIN_STEP_M of movement. */
    this.trace = [];
    this._bbox = null;
    /** Shown in the path view when there is no position estimate to draw. */
    this.pathNote = '';
    /** What the path is: the drone's own estimate, or OptiTrack through Aerostack2. */
    this.pathLabel = 'Estimated path';
    this.showAxes = true;
    this.followYaw = false;
    // The firmware's yaw is relative to where the drone was switched on, which is
    // arbitrary. The view subtracts this offset so the heading at connect (or at the
    // last Reset view) points straight away from the viewer.
    this.headingOffset = 0;
    this._alignPending = false;
    this._drag = null;
    this._raf = null;
    this._last = performance.now();
    this._lastDraw = 0;
    this._shadow = document.createElement('canvas');
    this.readTheme();
    this._bindPointer();
    this._ro = new ResizeObserver(() => this._resize());
    this._ro.observe(canvas);
    this._resize();
  }

  readTheme() {
    const el = this.canvas;
    this.theme = {
      pcb: parseColor(cssVar(el, '--drone-pcb', '#2a3340')),
      battery: parseColor(cssVar(el, '--drone-battery', '#3b4554')),
      arm: parseColor(cssVar(el, '--drone-arm', '#323c4a')),
      motor: parseColor(cssVar(el, '--drone-motor', '#9aa6b5')),
      front: parseColor(cssVar(el, '--drone-front', '#ff7a45')),
      prop: cssVar(el, '--drone-prop', 'rgba(210, 222, 235, 0.85)'),
      propFront: cssVar(el, '--drone-prop-front', 'rgba(255, 140, 90, 0.95)'),
      disc: cssVar(el, '--drone-disc', 'rgba(170, 190, 210, 0.10)'),
      discFront: cssVar(el, '--drone-disc-front', 'rgba(255, 140, 90, 0.13)'),
      grid: cssVar(el, '--drone-grid', 'rgba(140, 160, 180, 0.22)'),
      shadowAlpha: Number(cssVar(el, '--drone-shadow-alpha', '0.3')) || 0.3,
      ink: cssVar(el, '--text-secondary', '#9aa6b5'),
      inkStrong: cssVar(el, '--text', '#eef2f6'),
      trace: cssVar(el, '--accent-text', '#d4ff3a'),
      surface: cssVar(el, '--surface', '#0b0f15'),
      warning: cssVar(el, '--warning', '#fbb315'),
      critical: cssVar(el, '--critical', '#dc3c3d'),
      axisX: cssVar(el, '--axis-x', '#eb6263'),
      axisY: cssVar(el, '--axis-y', '#0aac23'),
      axisZ: cssVar(el, '--axis-z', '#338ced'),
    };
    this.draw();
  }

  /** New attitude from telemetry (degrees, firmware conventions). */
  setAttitude(roll, pitch, yaw) {
    if (Number.isFinite(roll)) this.target.roll = roll;
    if (Number.isFinite(pitch)) this.target.pitch = pitch;
    if (Number.isFinite(yaw)) {
      this.target.yaw = yaw;
      if (this._alignPending) {
        this._alignPending = false;
        this.headingOffset = yaw;
        this.att.yaw = yaw;
      }
    }
    this._kick();
  }

  /** Use the drone's heading in the next attitude sample as "forward" (a new connection). */
  alignOnNextSample() {
    this._alignPending = true;
  }

  /** Back to the plain world frame (no drone, idle animation). */
  clearHeading() {
    this._alignPending = false;
    this.headingOffset = 0;
  }

  /** Motor outputs 0-65535 (motor.m1..m4); spins the propellers in the view. */
  setMotors(m) {
    this.motors = m.map((v) => (Number.isFinite(v) ? v : 0));
    this._kick();
  }

  /** Camera behind the drone again, and its current heading becomes "forward". */
  resetView() {
    this._drag = null;
    const fresh = this.mode === 'path' ? { ...PATH_VIEW } : { ...DEFAULT_VIEW };
    this.views[this.mode] = fresh;
    this.view = fresh;
    this.headingOffset = this.target.yaw;
    if (this.lineup) for (const d of this.lineup.values()) d.headingOffset = d.target.yaw;
    this._kick();
  }

  /**
   * 'attitude' or 'path'. What is on screen stays put at the switch (the camera is
   * re-expressed in the new mode's coordinates) and then eases to the new framing.
   */
  setMode(mode) {
    if (mode === this.mode || !(mode in this.views)) return;
    const p = this._posScene();
    const toPath = mode === 'path';
    // The drone sits at the origin in attitude mode, at its position in the path
    // view; its yaw is relative to headingOffset in one, the world yaw in the other.
    this.cam.target = toPath ? add(this.cam.target, p) : sub(this.cam.target, p);
    this.cam.az += (toPath ? 1 : -1) * this.headingOffset * DEG;
    this.mode = mode;
    this.view = this.views[mode];
    this._kick();
  }

  /** Latest position estimate (stateEstimate.x/y/z, metres). Extends the path. */
  setPosition(x, y, z) {
    if (![x, y, z].every(Number.isFinite)) return;
    this.posTarget = [x, y, z];
    if (!this.pos) this.pos = [x, y, z];
    const last = this.trace[this.trace.length - 1];
    if (last && Math.hypot(x - last[0], y - last[1], z - last[2]) < TRACE_MIN_STEP_M) return;
    this.trace.push([x, y, z]);
    if (this.trace.length > TRACE_MAX) {
      // Thin the older half: the shape stays, the cost of drawing stays bounded.
      const half = this.trace.length >> 1;
      this.trace = [...this.trace.slice(0, half).filter((_, i) => i % 2 === 0), ...this.trace.slice(half)];
      this._bbox = null;
    }
    this._grow([x, y, z]);
  }

  /** No position estimate any more (disconnected, or no positioning deck). */
  clearPosition() {
    this.pos = null;
    this.posTarget = null;
  }

  /** Start a new path from the drone's current position. */
  clearTrace() {
    this.trace = this.posTarget ? [[...this.posTarget]] : [];
    this._bbox = null;
    if (this.posTarget) this._grow(this.posTarget);
    this._kick();
  }

  _grow([x, y, z]) {
    const b = this._bbox;
    if (!b) {
      this._bbox = { x0: x, x1: x, y0: y, y1: y, z1: Math.max(0, z) };
      if (this.trace.length > 1) for (const q of this.trace) this._grow(q);
      return;
    }
    b.x0 = Math.min(b.x0, x);
    b.x1 = Math.max(b.x1, x);
    b.y0 = Math.min(b.y0, y);
    b.y1 = Math.max(b.y1, y);
    b.z1 = Math.max(b.z1, z);
  }

  /** The drone's eased position in scene units (the origin without an estimate). */
  _posScene() {
    return this.pos ? scale(this.pos, CM_PER_M) : [0, 0, 0];
  }

  /** What the camera should look at in the current mode. */
  _desired() {
    const headingRel = (this.att.yaw - this.headingOffset) * DEG;
    const follow = this.followYaw ? headingRel : 0;
    if (this.mode === 'attitude' && this.lineup?.size) return this._desiredLineup();
    if (this.mode === 'attitude') {
      return { az: this.view.az + follow, el: this.view.el, target: [0, 0, -0.8], dist: this.view.dist, modelScale: 1 };
    }
    if (this.fleet?.size) return this._desiredFleet(follow);
    // Frame the path, the drone and the floor under them.
    const b = this._bbox;
    const p = this.pos;
    let [x0, x1, y0, y1, z1] = b ? [b.x0, b.x1, b.y0, b.y1, b.z1] : [0, 0, 0, 0, 0];
    if (p) [x0, x1, y0, y1, z1] = [Math.min(x0, p[0]), Math.max(x1, p[0]), Math.min(y0, p[1]), Math.max(y1, p[1]), Math.max(z1, p[2])];
    if (!b && !p) [x0, x1, y0, y1] = [0, 0, 0, 0];
    const span = Math.max(PATH_MIN_SPAN_M, x1 - x0, y1 - y0, z1 * 1.25);
    return {
      az: this.view.az + this.headingOffset * DEG + follow,
      el: this.view.el,
      target: [((x0 + x1) / 2) * CM_PER_M, ((y0 + y1) / 2) * CM_PER_M, Math.max(0.15, z1 / 2) * CM_PER_M],
      dist: span * CM_PER_M * PATH_FRAME,
      modelScale: PATH_MODEL_SCALE,
    };
  }

  destroy() {
    cancelAnimationFrame(this._raf);
    this._ro.disconnect();
  }

  _resize() {
    const r = this.canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(r.width * dpr));
    const h = Math.max(1, Math.round(r.height * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
      this._shadow.width = Math.ceil(w / SHADOW_SCALE);
      this._shadow.height = Math.ceil(h / SHADOW_SCALE);
    }
    this.draw();
  }

  _bindPointer() {
    const c = this.canvas;
    c.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      e.preventDefault(); // no text selection or native drag starting from the canvas
      this._drag = { x: e.clientX, y: e.clientY, az: this.view.az, el: this.view.el };
      try {
        c.setPointerCapture(e.pointerId);
      } catch {
        // Orbiting still works without capture, while the pointer stays on the canvas.
      }
    });
    c.addEventListener('pointermove', (e) => {
      const drag = this._drag;
      if (!drag) return;
      // A release can be missed (button let go outside the window, a browser
      // gesture...). Only keep orbiting while the button is really held, or the
      // view would follow the mouse forever and undo Reset view.
      if (!(e.buttons & 1)) {
        this._drag = null;
        return;
      }
      this.view.az = drag.az - (e.clientX - drag.x) * 0.008;
      this.view.el = Math.max(-10 * DEG, Math.min(85 * DEG, drag.el + (e.clientY - drag.y) * 0.008));
      this._kick();
    });
    const end = () => { this._drag = null; };
    c.addEventListener('pointerup', (e) => {
      const drag = this._drag;
      this._drag = null;
      if (drag && (this.lineup?.size || this.fleet?.size) && Math.hypot(e.clientX - drag.x, e.clientY - drag.y) < 5) this._pick(e);
    });
    c.addEventListener('pointercancel', end);
    c.addEventListener('lostpointercapture', end);
    c.addEventListener('dblclick', () => this.resetView());
    c.addEventListener('keydown', (e) => {
      const step = 8 * DEG;
      if (e.key === 'ArrowLeft') this.view.az += step;
      else if (e.key === 'ArrowRight') this.view.az -= step;
      else if (e.key === 'ArrowUp') this.view.el = Math.min(85 * DEG, this.view.el + step);
      else if (e.key === 'ArrowDown') this.view.el = Math.max(-10 * DEG, this.view.el - step);
      else if (e.key === 'Home' || e.key === '0') this.resetView();
      else return;
      e.preventDefault();
      this._kick();
    });
  }

  _kick() {
    if (this._raf === null) this._raf = requestAnimationFrame((t) => this._frame(t));
  }

  _frame(t) {
    this._raf = null;
    // At most about 30 draws per second (more while dragging): the radio link
    // runs on the same thread, and a busy thread delays telemetry.
    if (t - this._lastDraw < 30 && !this._drag) {
      this._kick();
      return;
    }
    this._lastDraw = t;
    const dt = Math.min(0.1, (t - this._last) / 1000);
    this._last = t;
    // Ease towards the latest telemetry (time constant 30 ms): enough to hide the
    // 20 ms steps of 50 Hz attitude data without adding visible lag.
    // Yaw takes the short way round +-180.
    const k = 1 - Math.exp(-dt / 0.03);
    let moving = false;
    for (const key of ['roll', 'pitch', 'yaw']) {
      let d = this.target[key] - this.att[key];
      if (key === 'yaw') d = ((d + 540) % 360) - 180;
      if (Math.abs(d) > 0.01) moving = true;
      this.att[key] += d * k;
      if (key === 'yaw') this.att.yaw = ((this.att.yaw + 540) % 360) - 180;
    }
    if (this.lineup) {
      for (const d of this.lineup.values()) {
        for (const key of ['roll', 'pitch', 'yaw']) {
          let dd = d.target[key] - d.att[key];
          if (key === 'yaw') dd = ((dd + 540) % 360) - 180;
          if (Math.abs(dd) > 0.01) moving = true;
          d.att[key] += dd * k;
          if (key === 'yaw') d.att.yaw = ((d.att.yaw + 540) % 360) - 180;
        }
        if (d.blinking) moving = true;
        if (d.at && d.slot) {
          const km = 1 - Math.exp(-dt / MORPH_TAU);
          for (let i = 0; i < 3; i++) {
            const dd = d.slot[i] - d.at[i];
            if (Math.abs(dd) > 0.01) moving = true;
            d.at[i] += dd * km;
          }
        }
      }
    }
    if (this.pos && this.posTarget) {
      const kp = 1 - Math.exp(-dt / POSITION_TAU);
      for (let i = 0; i < 3; i++) {
        const d = this.posTarget[i] - this.pos[i];
        if (Math.abs(d) > 1e-4) moving = true;
        this.pos[i] += d * kp;
      }
    }
    if (this.fleet) {
      const kf = 1 - Math.exp(-dt / FLEET_TAU);
      for (const f of this.fleet.values()) {
        for (const key of ['roll', 'pitch', 'yaw']) {
          let dd = f.attTarget[key] - f.att[key];
          if (key === 'yaw') dd = ((dd + 540) % 360) - 180;
          if (Math.abs(dd) > 0.01) moving = true;
          f.att[key] += dd * kf;
          if (key === 'yaw') f.att.yaw = ((f.att.yaw + 540) % 360) - 180;
        }
        if (['TAKING_OFF', 'FLYING', 'LANDING'].includes(f.state)) {
          f.props = f.props.map((a, i) => a + (i % 2 ? -1 : 1) * dt * PROP_SPIN);
          moving = true;
        }
        if (!f.pos || !f.posTarget) continue;
        const kk = performance.now() < f.morphUntil ? 1 - Math.exp(-dt / MORPH_TAU) : kf;
        for (let i = 0; i < 3; i++) {
          const d = f.posTarget[i] - f.pos[i];
          if (Math.abs(d) > 1e-4) moving = true;
          f.pos[i] += d * kk;
        }
      }
    }
    // The camera eases to what the mode asks for; a drag moves it directly.
    const want = this._desired();
    const kc = 1 - Math.exp(-dt / CAMERA_TAU);
    const cam = this.cam;
    const dAz = angleTo(cam.az, want.az);
    const dEl = want.el - cam.el;
    if (this._drag) {
      cam.az = want.az;
      cam.el = want.el;
    } else {
      cam.az += dAz * kc;
      cam.el += dEl * kc;
    }
    const dT = sub(want.target, cam.target);
    cam.target = add(cam.target, scale(dT, kc));
    cam.dist += (want.dist - cam.dist) * kc;
    cam.modelScale += (want.modelScale - cam.modelScale) * kc;
    if (Math.abs(dAz) > 1e-3 || Math.abs(dEl) > 1e-3 || Math.hypot(...dT) > 0.05 || Math.abs(want.dist - cam.dist) > 0.05
      || Math.abs(want.modelScale - cam.modelScale) > 1e-3) moving = true;
    let spinning = false;
    for (let i = 0; i < 4; i++) {
      const w = this.motors[i] / 65535;
      if (w > 0.002) {
        spinning = true;
        // CW/CCW alternate: M1 and M3 turn one way, M2 and M4 the other.
        this.propAngle[i] += (i % 2 ? -1 : 1) * dt * (8 + 50 * w);
      }
    }
    this.draw();
    if (moving || spinning) this._kick();
  }

  draw() {
    const { ctx, canvas } = this;
    const W = canvas.width;
    const H = canvas.height;
    if (!this.theme || W < 2) return;
    ctx.clearRect(0, 0, W, H);

    const path = this.mode === 'path';
    const heading = path ? this.att.yaw * DEG : (this.att.yaw - this.headingOffset) * DEG;
    const { az, el, dist, target } = this.cam;
    const cam = add(target, [dist * Math.cos(el) * Math.cos(az), dist * Math.cos(el) * Math.sin(az), dist * Math.sin(el)]);
    const fwd = norm(sub(target, cam));
    const right = norm(cross(fwd, [0, 0, 1]));
    const up = cross(right, fwd);
    const focal = (Math.min(W, H * 1.25) * 0.5) / Math.tan(17 * DEG);
    const project = (p) => {
      const d = sub(p, cam);
      const z = Math.max(0.5, dot(d, fwd));
      return [W / 2 + (focal * dot(d, right)) / z, H * 0.52 - (focal * dot(d, up)) / z, z];
    };
    const groundZ = path ? 0 : GROUND_Z;

    if (path) {
      this._drawRoom(project, W);
      if (this.fleet) {
        this._drawFleet(project, W, cam);
        this._drawPathLabels(project, [0, 0, 0], W, H);
        if (this.opts.onDraw) this.opts.onDraw();
        return;
      }
    } else {
      // Ground grid, fading with distance from the centre (of the lineup, in Multi mode).
      const lb = this.lineup?.size ? this._lineupBox : null;
      const cx = lb ? ((lb.rows - 1) * LINEUP_SPACING) / 2 : 0;
      const half = lb ? Math.max(24, ((lb.cols - 1) * LINEUP_SPACING) / 2 + 24, ((lb.rows - 1) * LINEUP_SPACING) / 2 + 24) : 24;
      const step = lb ? 6 : 4;
      ctx.lineWidth = Math.max(1, W / 900);
      for (let j = -Math.floor(half / step); j <= Math.floor(half / step); j++) {
        const i = j * step;
        for (const [a, b] of [[[cx + i, -half, GROUND_Z], [cx + i, half, GROUND_Z]], [[cx - half, i, GROUND_Z], [cx + half, i, GROUND_Z]]]) {
          const pa = project(a);
          const pb = project(b);
          const grad = ctx.createLinearGradient(pa[0], pa[1], pb[0], pb[1]);
          const fade = 1 - Math.abs(i) / (half + step);
          grad.addColorStop(0, 'rgba(0,0,0,0)');
          grad.addColorStop(0.5, this.theme.grid);
          grad.addColorStop(1, 'rgba(0,0,0,0)');
          ctx.globalAlpha = fade;
          ctx.strokeStyle = grad;
          ctx.beginPath();
          ctx.moveTo(pa[0], pa[1]);
          ctx.lineTo(pb[0], pb[1]);
          ctx.stroke();
        }
      }
      ctx.globalAlpha = 1;
    }

    if (!path && this.lineup?.size) {
      this._drawLineup(project, cam, W, H);
      if (this.opts.onDraw) this.opts.onDraw();
      return;
    }

    const R = rotation(this.att.roll * DEG, -this.att.pitch * DEG, heading);
    const origin = path ? this._posScene() : [0, 0, 0];
    const k = this.cam.modelScale;
    const toWorld = (p) => add(origin, scale(mul(R, p), k));
    const faces = [...this.mesh];
    for (let i = 0; i < 4; i++) faces.push(...propFaces(i, this.propAngle[i]));
    const world = faces.map((f) => ({ ...f, w: f.pts.map(toWorld) }));
    this._drawShadow(world, project, groundZ);
    if (path && !this.fleet) this._drawTrace(project, W);
    this._drawFaces(world, project, cam, W);

    // Body axes (x forward, y left, z up) and motor labels, on top.
    const o = project(toWorld([0, 0, 0.9]));
    if (this.showAxes) {
      const axes = [[[7.5, 0, 0], this.theme.axisX, 'x'], [[0, 7.5, 0], this.theme.axisY, 'y'], [[0, 0, 6], this.theme.axisZ, 'z']];
      ctx.lineWidth = Math.max(2, W / 520);
      ctx.lineCap = 'round';
      ctx.font = `600 ${Math.round(Math.max(11, W / 70))}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
      for (const [v, color, label] of axes) {
        const p = project(toWorld([v[0], v[1], v[2] + 0.9]));
        ctx.strokeStyle = color;
        ctx.globalAlpha = 0.9;
        ctx.beginPath();
        ctx.moveTo(o[0], o[1]);
        ctx.lineTo(p[0], p[1]);
        ctx.stroke();
        ctx.globalAlpha = 1;
        ctx.fillStyle = this.theme.ink;
        ctx.fillText(label, p[0] + 4, p[1] - 4);
      }
    }
    ctx.font = `600 ${Math.round(Math.max(10, W / 85))}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
    ctx.fillStyle = this.theme.ink;
    if (path) {
      this._drawPathLabels(project, origin, W, H);
    } else {
      ctx.textAlign = 'center';
      MOTORS.forEach(([mx, my], i) => {
        const p = project(toWorld([mx * 1.38, my * 1.38, 1.0]));
        ctx.fillText(`M${i + 1}`, p[0], p[1]);
      });
      ctx.textAlign = 'start';
    }
    if (this.opts.onDraw) this.opts.onDraw();
  }

  /**
   * Shadow: every face flattened onto the ground, painted opaque offscreen (so overlaps
   * do not darken) at a fraction of the resolution, then scaled up: the scaling softens
   * it like a blur, without the cost of a canvas filter.
   */
  _drawShadow(world, project, groundZ) {
    const { ctx } = this;
    const sctx = this._shadow.getContext('2d');
    sctx.setTransform(1, 0, 0, 1, 0, 0);
    sctx.clearRect(0, 0, this._shadow.width, this._shadow.height);
    sctx.setTransform(1 / SHADOW_SCALE, 0, 0, 1 / SHADOW_SCALE, 0, 0);
    sctx.fillStyle = '#000';
    for (const f of world) {
      if (f.role === 'disc' || f.role === 'discFront') continue;
      sctx.beginPath();
      f.w.forEach((p, i) => {
        const q = project([p[0], p[1], groundZ]);
        if (i) sctx.lineTo(q[0], q[1]);
        else sctx.moveTo(q[0], q[1]);
      });
      sctx.closePath();
      sctx.fill();
    }
    ctx.save();
    ctx.globalAlpha = this.theme.shadowAlpha;
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(this._shadow, 0, 0, this._shadow.width * SHADOW_SCALE, this._shadow.height * SHADOW_SCALE);
    ctx.restore();
  }

  /** Faces: cull the back of closed solids, sort far to near, flat-shade. A face of a dimmed drone (f.d.dim) is faint. */
  _drawFaces(world, project, cam, W) {
    const { ctx } = this;
    const light = norm([-0.35, 0.45, 1]);
    const drawn = [];
    for (const f of world) {
      const n = norm(cross(sub(f.w[1], f.w[0]), sub(f.w[2], f.w[0])));
      const c = f.w.reduce((a, p) => [a[0] + p[0], a[1] + p[1], a[2] + p[2]], [0, 0, 0]).map((v) => v / f.w.length);
      if (f.solid && dot(n, sub(cam, c)) <= 0) continue;
      const proj = f.w.map(project);
      const depth = proj.reduce((a, p) => a + p[2], 0) / proj.length;
      drawn.push({ f, n, proj, depth });
    }
    drawn.sort((a, b) => b.depth - a.depth);
    for (const { f, n, proj } of drawn) {
      const alpha = f.d?.dim ? 0.35 : 1;
      ctx.globalAlpha = alpha;
      ctx.beginPath();
      proj.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
      ctx.closePath();
      const base = this.theme[f.role];
      if (Array.isArray(base)) {
        const k = 0.55 + 0.6 * Math.max(0, dot(n, light));
        ctx.fillStyle = shade(base, Math.min(1.25, k));
      } else {
        ctx.fillStyle = base;
      }
      ctx.fill();
      if (f.role === 'disc' || f.role === 'discFront') {
        ctx.strokeStyle = f.role === 'discFront' ? this.theme.propFront : this.theme.grid;
        ctx.globalAlpha = 0.5 * alpha;
        ctx.lineWidth = Math.max(1, W / 1100);
        ctx.stroke();
      }
    }
    ctx.globalAlpha = 1;
  }

  /**
   * Multi mode: several drones side by side, each drawn as the model with its own live
   * attitude, standing on a ring in its card's colour, its name above it. Display places
   * only (see LINEUP_SPACING). null leaves it.
   * @param {Array<{key: string, name: string, color: string, roll?: number, pitch?: number, yaw?: number,
   *   state: string, blinking?: boolean}>|null} drones attitude in degrees, firmware conventions
   * @param {{focus?: string|null}} [opts] the key of the drone followed (readouts, axes, a bolder ring)
   */
  setLineup(drones, { focus = null } = {}) {
    if (!drones) {
      this.lineup = null;
      this.lineupFocus = null;
      this._lineupBox = null;
      this._lineupHits = [];
      this._kick();
      return;
    }
    this.lineup ??= new Map();
    const seen = new Set();
    drones.forEach((d, index) => {
      seen.add(d.key);
      let e = this.lineup.get(d.key);
      if (!e) {
        e = { target: { roll: 0, pitch: 0, yaw: 0 }, att: { roll: 0, pitch: 0, yaw: 0 }, headingOffset: null };
        this.lineup.set(d.key, e);
      }
      Object.assign(e, { key: d.key, name: d.name, color: d.color, state: d.state, dim: d.state !== 'live', blinking: !!d.blinking, index });
      if (Number.isFinite(d.roll)) e.target.roll = d.roll;
      if (Number.isFinite(d.pitch)) e.target.pitch = d.pitch;
      if (Number.isFinite(d.yaw)) {
        e.target.yaw = d.yaw;
        // Its yaw counts from where it was switched on: its first heading is "forward".
        if (e.headingOffset === null) {
          e.headingOffset = d.yaw;
          e.att.yaw = d.yaw;
        }
      }
    });
    for (const key of [...this.lineup.keys()]) if (!seen.has(key)) this.lineup.delete(key);
    this._layoutLineup();
    for (const e of this.lineup.values()) {
      if (e.at) continue;
      // Just back from a swarm flight: it glides home from where it landed.
      const landed = performance.now() - (this._lastFleetAt ?? -Infinity) < 3000 ? this._lastFleet?.get(e.name) : null;
      e.at = landed ? [landed[0] * CM_PER_M, landed[1] * CM_PER_M, 0] : [...e.slot];
    }
    this._lastFleet = null;
    this.lineupFocus = focus;
    this._kick();
  }

  /** Display places in scene cm: rows of LINEUP_COLS, each row centred, later rows further back. */
  _layoutLineup() {
    const list = [...this.lineup.values()].sort((a, b) => a.index - b.index);
    const slots = lineupSlots(list.length);
    list.forEach((d, i) => {
      d.slot = slots[i];
    });
    this._lineupBox = { rows: Math.max(1, Math.ceil(list.length / LINEUP_COLS)), cols: Math.min(Math.max(list.length, 1), LINEUP_COLS) };
  }

  /** The camera for the lineup: everyone in view, whatever the canvas's shape. */
  _desiredLineup() {
    const { rows, cols } = this._lineupBox;
    const halfWidth = ((cols - 1) * LINEUP_SPACING) / 2 + LINEUP_RING + 4;
    const depth = (rows - 1) * LINEUP_SPACING;
    const W = Math.max(1, this.canvas.width);
    const H = Math.max(1, this.canvas.height);
    const focal = (Math.min(W, H * 1.25) * 0.5) / Math.tan(17 * DEG);
    // the row's half width within 90 % of the canvas's half width
    const fit = (halfWidth * focal) / (0.45 * W);
    return {
      az: this.view.az,
      el: this.view.el,
      target: [depth / 2, 0, -1],
      dist: Math.max(DEFAULT_VIEW.dist, fit + depth * 0.8),
      modelScale: 1,
    };
  }

  _drawLineup(project, cam, W, H) {
    const { ctx } = this;
    const th = this.theme;
    const list = [...this.lineup.values()].sort((a, b) => a.index - b.index);
    const blinkOn = Math.floor(performance.now() / 250) % 2 === 0;
    // The rings first, on the floor: the card's colour; bolder when followed, flashing while it blinks.
    const k = this.cam.modelScale;
    for (const d of list) {
      const focused = d.key === this.lineupFocus;
      const at = d.at ?? d.slot;
      ctx.beginPath();
      for (let i = 0; i <= 40; i++) {
        const a = (i / 40) * 2 * Math.PI;
        const q = project([at[0] + LINEUP_RING * k * Math.cos(a), at[1] + LINEUP_RING * k * Math.sin(a), GROUND_Z]);
        if (i) ctx.lineTo(q[0], q[1]);
        else ctx.moveTo(q[0], q[1]);
      }
      ctx.closePath();
      ctx.fillStyle = d.color;
      ctx.globalAlpha = d.blinking ? (blinkOn ? 0.55 : 0.1) : focused ? 0.3 : 0.12;
      ctx.fill();
      ctx.strokeStyle = d.color;
      ctx.globalAlpha = d.dim ? 0.45 : 0.95;
      ctx.lineWidth = Math.max(1, W / (focused ? 380 : 900));
      ctx.stroke();
      ctx.globalAlpha = 1;
    }
    const world = [];
    for (const d of list) {
      const R = rotation(d.att.roll * DEG, -d.att.pitch * DEG, (d.att.yaw - (d.headingOffset ?? d.att.yaw)) * DEG);
      const at = d.at ?? d.slot;
      d.toWorld = (p) => add(at, scale(mul(R, p), k));
      for (const f of this.mesh) world.push({ ...f, w: f.pts.map(d.toWorld), d });
      for (let i = 0; i < 4; i++) for (const f of propFaces(i, this.propAngle[i])) world.push({ ...f, w: f.pts.map(d.toWorld), d });
    }
    this._drawShadow(world, project, GROUND_Z);
    this._drawFaces(world, project, cam, W);
    // The followed drone's body axes.
    const f = list.find((d) => d.key === this.lineupFocus);
    if (f && this.showAxes && !f.dim) {
      const o = project(f.toWorld([0, 0, 0.9]));
      ctx.lineWidth = Math.max(2, W / 520);
      ctx.lineCap = 'round';
      for (const [v, color] of [[[7.5, 0, 0], th.axisX], [[0, 7.5, 0], th.axisY], [[0, 0, 6], th.axisZ]]) {
        const q = project(f.toWorld([v[0], v[1], v[2] + 0.9]));
        ctx.strokeStyle = color;
        ctx.globalAlpha = 0.9;
        ctx.beginPath();
        ctx.moveTo(o[0], o[1]);
        ctx.lineTo(q[0], q[1]);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
      ctx.lineCap = 'butt';
    }
    // Names above, each with its card's colour dot; and where each was drawn, for clicks.
    const size = Math.round(Math.max(11, W / 72));
    ctx.font = `600 ${size}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
    this._lineupHits = [];
    for (const d of list) {
      const note = d.state === 'lost' ? ' · lost' : d.state === 'failed' ? ' · not found'
        : d.state === 'connecting' || d.state === 'waiting' ? ' · connecting' : d.blinking ? ' · blinking' : '';
      const text = `${d.name}${note}`;
      const top = project(add(d.at ?? d.slot, [0, 0, 8.5 * k]));
      const w = ctx.measureText(text).width;
      const r = size * 0.3;
      const x0 = top[0] - (w + r * 2 + 6) / 2;
      ctx.fillStyle = d.color;
      ctx.globalAlpha = d.dim ? 0.5 : 1;
      ctx.beginPath();
      ctx.arc(x0 + r, top[1] - size * 0.33, r, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillStyle = d.key === this.lineupFocus ? th.inkStrong : th.ink;
      ctx.fillText(text, x0 + r * 2 + 6, top[1]);
      ctx.globalAlpha = 1;
      const c = project(d.at ?? d.slot);
      const edge = project(add(d.at ?? d.slot, [0, LINEUP_RING * k, 0]));
      this._lineupHits.push({ key: d.key, x: c[0], y: c[1], r: Math.max(24, 1.4 * Math.hypot(edge[0] - c[0], edge[1] - c[1])) });
    }
    const pad = Math.round(Math.max(10, W / 90));
    ctx.font = `600 ${Math.round(Math.max(10, W / 85))}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
    ctx.fillStyle = th.ink;
    ctx.fillText(`${list.length} drone${list.length === 1 ? '' : 's'}, side by side for display (not where they stand) · each turns as its drone does · click one to follow it`, pad, H - pad);
  }

  /** A click on the lineup: the drone nearest to it, if any is close enough. */
  _pick(e) {
    const r = this.canvas.getBoundingClientRect();
    const x = ((e.clientX - r.left) * this.canvas.width) / Math.max(1, r.width);
    const y = ((e.clientY - r.top) * this.canvas.height) / Math.max(1, r.height);
    let best = null;
    for (const h of this._lineupHits) {
      const d = Math.hypot(h.x - x, h.y - y);
      if (d <= h.r && (!best || d < best.d)) best = { key: h.key, kind: h.kind ?? 'fleet', d };
    }
    if (best) this.opts.onPick?.(best.key, best.kind);
  }

  /** Path view, under the drone: floor grid, take-off spot, the path and its shadow. */
  _drawRoom(project, W) {
    const { ctx } = this;
    const want = this._desired();
    const c = scale(want.target, 1 / CM_PER_M);
    const reach = want.dist / CM_PER_M / PATH_FRAME / 2 + 1;
    const g0x = Math.floor((c[0] - reach) / GRID_M) * GRID_M;
    const g1x = Math.ceil((c[0] + reach) / GRID_M) * GRID_M;
    const g0y = Math.floor((c[1] - reach) / GRID_M) * GRID_M;
    const g1y = Math.ceil((c[1] + reach) / GRID_M) * GRID_M;
    const P = (x, y, z = 0) => project([x * CM_PER_M, y * CM_PER_M, z * CM_PER_M]);
    ctx.lineWidth = Math.max(1, W / 900);
    ctx.strokeStyle = this.theme.grid;
    for (const [fixed, from, to, alongX] of [
      ...range(g0x, g1x).map((x) => [x, g0y, g1y, false]),
      ...range(g0y, g1y).map((y) => [y, g0x, g1x, true]),
    ]) {
      const a = alongX ? P(from, fixed) : P(fixed, from);
      const b = alongX ? P(to, fixed) : P(fixed, to);
      // Whole metres a little stronger than half metres; everything fades outwards.
      const whole = Math.abs(fixed - Math.round(fixed)) < 1e-6;
      ctx.globalAlpha = whole ? 0.95 : 0.5;
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();
    }
    ctx.globalAlpha = 1;

    const tr = this.trace;
    if (!tr.length) return;
    // Take-off spot: a ring on the floor where the path starts.
    const [sx, sy] = tr[0];
    ctx.strokeStyle = this.theme.ink;
    ctx.lineWidth = Math.max(1.5, W / 700);
    ctx.beginPath();
    for (let i = 0; i <= 32; i++) {
      const a = (i / 32) * 2 * Math.PI;
      const q = P(sx + 0.08 * Math.cos(a), sy + 0.08 * Math.sin(a));
      if (i) ctx.lineTo(q[0], q[1]);
      else ctx.moveTo(q[0], q[1]);
    }
    ctx.stroke();
    // The path's shadow on the floor: its shape seen from above.
    ctx.strokeStyle = this.theme.ink;
    ctx.globalAlpha = 0.35;
    ctx.lineWidth = Math.max(1.5, W / 650);
    ctx.lineJoin = 'round';
    ctx.beginPath();
    tr.forEach(([x, y], i) => {
      const q = P(x, y);
      if (i) ctx.lineTo(q[0], q[1]);
      else ctx.moveTo(q[0], q[1]);
    });
    if (this.pos) {
      const q = P(this.pos[0], this.pos[1]);
      ctx.lineTo(q[0], q[1]);
    }
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  /** Path view: the path in the air, older parts fainter (after the shadow, before the drone). */
  _drawTrace(project, W) {
    const { ctx } = this;
    const P = (x, y, z) => project([x * CM_PER_M, y * CM_PER_M, z * CM_PER_M]);
    // Drop line from the drone to the floor, under the path (a hover's path is vertical too).
    if (this.pos) {
      const top = P(...this.pos);
      const floor = P(this.pos[0], this.pos[1], 0);
      ctx.strokeStyle = this.theme.ink;
      ctx.lineWidth = Math.max(1, W / 900);
      ctx.setLineDash([4, 5]);
      ctx.beginPath();
      ctx.moveTo(top[0], top[1]);
      ctx.lineTo(floor[0], floor[1]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    const tr = this.trace;
    if (tr.length < 1) return;
    ctx.strokeStyle = this.theme.trace;
    ctx.lineWidth = Math.max(2.5, W / 380);
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    const pts = this.pos ? [...tr, this.pos] : tr;
    // Drawn in a few runs of equal opacity rather than one stroke per segment.
    const runs = 12;
    const per = Math.max(2, Math.ceil(pts.length / runs));
    for (let r = 0; r * per < pts.length - 1; r++) {
      const from = r * per;
      const to = Math.min(pts.length - 1, from + per);
      ctx.globalAlpha = 0.3 + 0.7 * (to / (pts.length - 1));
      ctx.beginPath();
      for (let i = from; i <= to; i++) {
        const q = P(...pts[i]);
        if (i > from) ctx.lineTo(q[0], q[1]);
        else ctx.moveTo(q[0], q[1]);
      }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
    ctx.lineCap = 'butt';
  }

  /**
   * Swarm mode (path view): every drone as a coloured marker with its name, drop line and trail;
   * the focused one is also drawn as the model (setPosition/setAttitude). null leaves swarm mode.
   * @param {Array<{name: string, color: string, pos: number[]|null, yaw: number, state: string, stale: boolean}>|null} drones
   *   positions in metres, yaw in degrees
   * @param {{focus?: string|null, closest?: {a: string, b: string, d: number, level: string}|null}} [opts]
   */
  setFleet(drones, { focus = null, closest = null } = {}) {
    if (!drones) {
      // Back to the lineup (the fleet reconnected): each drone glides from where it landed.
      if (this.fleet && this.lineup) {
        for (const l of this.lineup.values()) {
          const f = this.fleet.get(l.name);
          if (f?.pos) l.at = [f.pos[0] * CM_PER_M, f.pos[1] * CM_PER_M, 0];
        }
      }
      this._lastFleet = this.fleet ? new Map([...this.fleet].filter(([, f]) => f.pos).map(([n, f]) => [n, [...f.pos]])) : null;
      this._lastFleetAt = performance.now();
      this.fleet = null;
      this.fleetFocus = null;
      this.fleetClosest = null;
      this._kick();
      return;
    }
    this.fleet ??= new Map();
    const seen = new Set();
    const now = performance.now();
    const homes = lineupSlots(drones.length);
    drones.forEach((d, index) => {
      seen.add(d.name);
      let f = this.fleet.get(d.name);
      if (!f) {
        f = { trail: [], pos: null, posTarget: null, home: null, fromLineup: false, att: { roll: 0, pitch: 0, yaw: d.yaw ?? 0 },
          attTarget: { roll: 0, pitch: 0, yaw: d.yaw ?? 0 }, props: [0.3, 1.2, 2.1, 0.8], morphUntil: 0, waiting: false };
        const l = this._lineupEntry(d.name);
        if (l) {
          // It stood in the lineup (Take off all): it starts where it was drawn, and glides on
          // from there; its home is its lineup place at the swarm view's scale.
          f.pos = [l.at[0] / CM_PER_M, l.at[1] / CM_PER_M, 0];
          f.posTarget = [...f.pos];
          f.home = [(l.slot[0] * FLEET_MODEL_SCALE) / CM_PER_M, (l.slot[1] * FLEET_MODEL_SCALE) / CM_PER_M, 0];
          f.fromLineup = true;
          f.morphUntil = now + MORPH_S * 1000;
        }
        this.fleet.set(d.name, f);
      }
      // Without a lineup place: side by side in the order given (used only for own-frame drones).
      if (!f.fromLineup) f.home = [(homes[index][0] * FLEET_MODEL_SCALE) / CM_PER_M, (homes[index][1] * FLEET_MODEL_SCALE) / CM_PER_M, 0];
      Object.assign(f, { color: d.color, yaw: d.yaw, state: d.state, stale: d.stale, connecting: !!d.waiting, ownFrame: !!d.ownFrame });
      for (const k of ['roll', 'pitch', 'yaw']) if (Number.isFinite(d[k])) f.attTarget[k] = d[k];
      const known = !!d.pos && d.pos.every(Number.isFinite);
      if (known && f.waiting) f.morphUntil = now + MORPH_S * 1000; // its first pose: it glides there
      f.waiting = !known;
      if (!known) {
        // Not reported yet (Aerostack2 still connecting to it): it waits at its place in the lineup.
        if (f.fromLineup) f.posTarget = [...f.home];
        return;
      }
      // Flow-deck drones each measure from where they started, not in one shared frame: drawn
      // from their own spot, side by side, instead of all at the origin.
      const at = d.ownFrame ? add(f.home, d.pos) : [...d.pos];
      f.posTarget = at;
      f.pos ??= [...at];
      const last = f.trail[f.trail.length - 1];
      if (!last || Math.hypot(at[0] - last[0], at[1] - last[1], at[2] - last[2]) >= TRACE_MIN_STEP_M) {
        f.trail.push([...at]);
        if (f.trail.length > FLEET_TRAIL_MAX) {
          const half = f.trail.length >> 1;
          f.trail = [...f.trail.slice(0, half).filter((_, i) => i % 2 === 0), ...f.trail.slice(half)];
        }
      }
    });
    for (const name of [...this.fleet.keys()]) if (!seen.has(name)) this.fleet.delete(name);
    this.fleetFocus = focus;
    this.fleetClosest = closest;
    this._kick();
  }

  /** `name`'s lineup entry, drawn and placed (the lineup and the swarm view share their origin and cm), or null. */
  _lineupEntry(name) {
    if (!this.lineup) return null;
    for (const l of this.lineup.values()) if (l.name === name && l.at && l.slot) return l;
    return null;
  }

  /** Swarm framing: everyone and their trails, from their middle (the drone followed is marked, not centred). */
  _desiredFleet(follow) {
    const pts = [];
    for (const f of this.fleet.values()) {
      if (f.pos) pts.push(f.pos);
      for (let i = 0; i < f.trail.length; i += 8) pts.push(f.trail[i]);
    }
    if (!pts.length) pts.push([0, 0, 0]);
    let [x0, x1, y0, y1, z1] = [Infinity, -Infinity, Infinity, -Infinity, 0];
    for (const p of pts) {
      x0 = Math.min(x0, p[0]);
      x1 = Math.max(x1, p[0]);
      y0 = Math.min(y0, p[1]);
      y1 = Math.max(y1, p[1]);
      z1 = Math.max(z1, p[2]);
    }
    const span = Math.max(PATH_MIN_SPAN_M, x1 - x0, y1 - y0, z1 * 1.25);
    return {
      az: this.view.az + this.headingOffset * DEG + follow,
      el: this.view.el,
      // aimed low: the nearest drone's ring on the floor stays in the picture
      target: [((x0 + x1) / 2) * CM_PER_M, ((y0 + y1) / 2) * CM_PER_M, Math.max(0.05, z1 * 0.25) * CM_PER_M],
      dist: span * CM_PER_M * FLEET_FRAME,
      modelScale: FLEET_MODEL_SCALE,
    };
  }

  /** Swarm mode: trails, the closest pair, and every drone as the model with its ring, drop line and name. */
  _drawFleet(project, W, cam) {
    const { ctx } = this;
    const th = this.theme;
    const P = (p) => project([p[0] * CM_PER_M, p[1] * CM_PER_M, p[2] * CM_PER_M]);
    const lw = Math.max(2, W / 520);
    const k = this.cam.modelScale;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    const now = performance.now();
    for (const f of this.fleet.values()) {
      if (f.waiting) continue;
      // Not joined to the model while it glides between the views: that is no flight.
      const pts = f.pos && now >= f.morphUntil ? [...f.trail, f.pos] : f.trail;
      if (pts.length < 2) continue;
      ctx.strokeStyle = f.color;
      ctx.lineWidth = lw;
      ctx.globalAlpha = 0.7;
      ctx.beginPath();
      pts.forEach((p, i) => {
        const q = P(p);
        if (i) ctx.lineTo(q[0], q[1]);
        else ctx.moveTo(q[0], q[1]);
      });
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
    // the closest pair: a line between them with the distance, in the warning colours
    const c = this.fleetClosest;
    const ca = c && this.fleet.get(c.a)?.pos;
    const cb = c && this.fleet.get(c.b)?.pos;
    if (ca && cb) {
      const a = P(ca);
      const b = P(cb);
      ctx.strokeStyle = c.level === 'danger' ? th.critical : c.level === 'warn' ? th.warning : th.ink;
      ctx.lineWidth = c.level === 'ok' ? Math.max(1, W / 900) : lw;
      ctx.setLineDash(c.level === 'ok' ? [3, 5] : []);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();
      ctx.setLineDash([]);
      this._pairLabel = { a, b, text: `${Math.round(c.d * 100)} cm`, color: ctx.strokeStyle };
    } else {
      this._pairLabel = null;
    }
    // each drone's ring on the floor (its card's colour; red when stopped) and its drop line
    const drones = [...this.fleet.entries()].filter(([, f]) => f.pos);
    for (const [name, f] of drones) {
      const focused = name === this.fleetFocus;
      const r = (FLEET_RING_CM * k) / CM_PER_M;
      ctx.beginPath();
      for (let i = 0; i <= 40; i++) {
        const a = (i / 40) * 2 * Math.PI;
        const q = P([f.pos[0] + r * Math.cos(a), f.pos[1] + r * Math.sin(a), 0]);
        if (i) ctx.lineTo(q[0], q[1]);
        else ctx.moveTo(q[0], q[1]);
      }
      ctx.closePath();
      const color = f.state === 'EMERGENCY' ? th.critical : f.color;
      ctx.fillStyle = color;
      ctx.globalAlpha = focused ? 0.3 : 0.14;
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.globalAlpha = f.stale ? 0.45 : 0.95;
      ctx.lineWidth = Math.max(1, W / (focused ? 380 : 900));
      ctx.stroke();
      ctx.globalAlpha = 1;
      const top = P(f.pos);
      const floor = P([f.pos[0], f.pos[1], 0]);
      ctx.strokeStyle = th.ink;
      ctx.lineWidth = Math.max(1, W / 900);
      ctx.setLineDash([4, 5]);
      ctx.beginPath();
      ctx.moveTo(top[0], top[1]);
      ctx.lineTo(floor[0], floor[1]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    // every drone as the model, with its own attitude and spinning propellers
    const world = [];
    for (const [, f] of drones) {
      f.dim = f.stale || f.connecting || f.state === 'EMERGENCY';
      const R = rotation(f.att.roll * DEG, -f.att.pitch * DEG, f.att.yaw * DEG);
      const origin = scale(f.pos, CM_PER_M);
      f.toWorld = (p) => add(origin, scale(mul(R, p), k));
      for (const face of this.mesh) world.push({ ...face, w: face.pts.map(f.toWorld), d: f });
      for (let i = 0; i < 4; i++) for (const face of propFaces(i, f.props[i])) world.push({ ...face, w: face.pts.map(f.toWorld), d: f });
    }
    this._drawShadow(world, project, 0);
    this._drawFaces(world, project, cam, W);
    // the followed drone's body axes
    const ff = this.fleetFocus && this.fleet.get(this.fleetFocus);
    if (ff?.pos && this.showAxes && !ff.dim) {
      const o = project(ff.toWorld([0, 0, 0.9]));
      ctx.lineWidth = Math.max(2, W / 520);
      for (const [v, color] of [[[7.5, 0, 0], th.axisX], [[0, 7.5, 0], th.axisY], [[0, 0, 6], th.axisZ]]) {
        const q = project(ff.toWorld([v[0], v[1], v[2] + 0.9]));
        ctx.strokeStyle = color;
        ctx.globalAlpha = 0.9;
        ctx.beginPath();
        ctx.moveTo(o[0], o[1]);
        ctx.lineTo(q[0], q[1]);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
    }
    // names above the models; where each was drawn, for clicks
    ctx.font = `600 ${Math.round(Math.max(11, W / 78))}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
    const labels = [];
    this._lineupHits = [];
    for (const [name, f] of drones) {
      const head = P([f.pos[0], f.pos[1], f.pos[2] + (8 * k) / CM_PER_M]);
      const note = f.state === 'EMERGENCY' ? ' · STOPPED' : f.connecting ? ' · connecting' : f.stale ? ' · no pose' : '';
      labels.push({ x: head[0] + 6, y: head[1] - 4, text: `${name}${note}`, color: name === this.fleetFocus ? th.inkStrong : th.ink });
      const cpt = P(f.pos);
      const edge = P([f.pos[0] + (FLEET_RING_CM * k) / CM_PER_M, f.pos[1], f.pos[2]]);
      this._lineupHits.push({ key: name, kind: 'swarm', x: cpt[0], y: cpt[1], r: Math.max(24, 1.4 * Math.hypot(edge[0] - cpt[0], edge[1] - cpt[1])) });
    }
    ctx.lineCap = 'butt';
    this._placeLabels(labels, W);
  }

  /** Labels nudged down until none overlaps another; the pair's distance beside its line, backed. */
  _placeLabels(labels, W) {
    const { ctx } = this;
    const th = this.theme;
    const lineH = Math.round(Math.max(11, W / 78)) + 4;
    const placed = [];
    const pl = this._pairLabel;
    if (pl) {
      // perpendicular to the pair's line, away from its middle
      const [mx, my] = [(pl.a[0] + pl.b[0]) / 2, (pl.a[1] + pl.b[1]) / 2];
      const len = Math.hypot(pl.b[0] - pl.a[0], pl.b[1] - pl.a[1]) || 1;
      const [nx, ny] = [-(pl.b[1] - pl.a[1]) / len, (pl.b[0] - pl.a[0]) / len];
      const x = mx + nx * 22;
      const y = my + ny * 22;
      const w = ctx.measureText(pl.text).width + 10;
      ctx.fillStyle = th.surface;
      ctx.globalAlpha = 0.85;
      ctx.fillRect(x - 5, y - lineH + 3, w, lineH);
      ctx.globalAlpha = 1;
      ctx.strokeStyle = pl.color;
      ctx.lineWidth = 1;
      ctx.strokeRect(x - 5, y - lineH + 3, w, lineH);
      ctx.fillStyle = th.inkStrong;
      ctx.fillText(pl.text, x, y);
      placed.push({ x0: x - 5, x1: x - 5 + w, y });
    }
    for (const l of labels.sort((p, q) => p.y - q.y)) {
      const w = ctx.measureText(l.text).width;
      let y = l.y;
      while (placed.some((p) => Math.abs(p.y - y) < lineH && l.x < p.x1 + 4 && l.x + w > p.x0 - 4)) y += lineH;
      ctx.fillStyle = l.color;
      ctx.fillText(l.text, l.x, y);
      placed.push({ x0: l.x, x1: l.x + w, y });
    }
  }

  /** Path view, on top: the drop line to the floor, the height, the legend. */
  _drawPathLabels(project, origin, W, H) {
    const { ctx } = this;
    const pad = Math.round(Math.max(10, W / 90));
    if (this.fleet) {
      ctx.fillStyle = this.theme.ink;
      ctx.font = `600 ${Math.round(Math.max(10, W / 85))}px 'Barlow Semi Condensed', Barlow, system-ui, sans-serif`;
      ctx.fillText(`Swarm: ${this.fleet.size} drone${this.fleet.size === 1 ? '' : 's'} · click a drone or its card to follow it · grid ${GRID_M} m`, pad, H - pad);
      if ([...this.fleet.values()].some((f) => f.ownFrame)) {
        ctx.fillText('Flow deck: each drone measures from where it started, so they are drawn side by side, each from its own spot', pad, H - pad - Math.round(Math.max(10, W / 85)) - 6);
      }
      return;
    }
    if (!this.pos) {
      ctx.textAlign = 'center';
      ctx.fillText(this.pathNote || 'No position estimate yet.', W / 2, H * 0.2);
      ctx.textAlign = 'start';
      return;
    }
    const top = project(origin);
    const floor = project([origin[0], origin[1], 0]);
    ctx.fillStyle = this.theme.inkStrong;
    ctx.fillText(`${this.pos[2].toFixed(2)} m`, (top[0] + floor[0]) / 2 + pad * 0.6, (top[1] + floor[1]) / 2);
    ctx.fillStyle = this.theme.ink;
    const what = this.fleet ? `Swarm${this.fleetFocus ? `: ${this.fleetFocus} drawn ${PATH_MODEL_SCALE}× size` : ''}`
      : `${this.pathLabel} · drone drawn ${PATH_MODEL_SCALE}× size`;
    ctx.fillText(`${what} · grid ${GRID_M} m`, pad, H - pad);
  }
}
