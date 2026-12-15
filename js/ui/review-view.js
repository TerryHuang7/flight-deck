// The Review tab: one recorded flight as a 3D trajectory (drag to turn it, scroll to zoom;
// Top and Side views too) coloured by a measure (speed, height or setpoint error), a height
// strip, a few numbers and short findings. The path's shadow on the floor keeps its footprint
// readable from any side; a hover, which is a dot from above, is a column in 3D.
//
// A swarm (logs flown together, review.js swarmGroups) is one entry: every drone's path in the
// same view, the one chosen coloured by the measure with its numbers and findings, the others
// faint in their swarm colours (click one, or its chip, to choose it).
//
// Colour: one hue (blue) for magnitude, light->dark on the light surface and dark->light on
// the dark one, so that more is always further from the surface. The path's low end still
// clears 2:1 against the surface (step 250 on white 2.06:1, step 600 on #0b0f15 2.74:1).

import { $, el } from './dom.js';
import { analyseFlight, checkLog, fmtTime, indexAt, pathMetric, swarmGroups } from '../review.js';
import { SwarmColors } from '../swarm.js';

// The reference sequential blue ramp, steps 100..700.
const RAMP = ['#cce3fd', '#b6d5f8', '#9dc8f7', '#84b9f3', '#6aabf1', '#519ced', '#338ced',
  '#257de0', '#2370cd', '#1b64be', '#1757ac', '#0f4a96', '#0e3d7e'];
const LIGHT_STOPS = RAMP.slice(3); // 250 -> 700: low near the white surface, still 2:1
const DARK_STOPS = RAMP.slice(0, 11).reverse(); // 600 -> 100: low near the dark surface, still 2:1

const METRICS = [['speed', 'Speed'], ['height', 'Height'], ['error', 'Setpoint error']];
const GRID_M = 0.5;
// The camera's preset views: azimuth and elevation (rad). 3D looks across the flight from
// a corner; Top is the old map (x to the right, y up); Side shows the heights along x.
const VIEWS = Object.freeze({
  '3d': { az: (-135 * Math.PI) / 180, el: (26 * Math.PI) / 180, label: '3D' },
  top: { az: -Math.PI / 2, el: (89 * Math.PI) / 180, label: 'Top' },
  side: { az: -Math.PI / 2, el: (2 * Math.PI) / 180, label: 'Side' },
});
const FOV = (20 * Math.PI) / 180;
// Flow-deck swarms: each drone measures from where it started, so in one view they are drawn
// side by side this far apart (as the Overview's swarm view does), not all from the origin.
const FLOW_SPACING_M = 0.6;

/** Smallest and largest finite value of an array (no spread: a swarm's paths are long). */
function bounds(values) {
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of values) {
    if (!finite(v)) continue;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return [lo, hi];
}

const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm3 = (a) => {
  const l = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / l, a[1] / l, a[2] / l];
};

function hexToRgb(h) {
  const n = parseInt(h.slice(1), 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}

function rampColor(stops, f) {
  const x = Math.max(0, Math.min(1, f)) * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(x));
  const a = hexToRgb(stops[i]);
  const b = hexToRgb(stops[i + 1]);
  const k = x - i;
  return `rgb(${a.map((v, j) => Math.round(v + (b[j] - v) * k)).join(',')})`;
}

const cm = (m) => `${Math.round(m * 100)} cm`;
const finite = (v) => typeof v === 'number' && Number.isFinite(v);

function css(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

/** A canvas drawn at the device's pixel density; returns its 2D context in CSS pixels. */
function fit(canvas) {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(r.width * dpr));
  const h = Math.max(1, Math.round(r.height * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: r.width, h: r.height };
}

export class ReviewView {
  /** @param {(id: string) => void} want  ask for a saved flight's log (from the Aerostack2 helper) */
  constructor(want) {
    this.want = want;
    this.flights = new Map(); // id -> {summary, log?, a?}
    this.current = null;
    this.metric = 'speed';
    this.hover = null; // index into the current path
    this.viewName = '3d';
    this.cam = { ...VIEWS['3d'], zoom: 1 }; // the trajectory's camera
    this.groups = []; // flights flown together: arrays of ids (swarmGroups)
    this._inGroup = new Map(); // id -> its group
    this.showOthers = true; // a swarm's other drones, faint
    this.colors = new SwarmColors(); // the Overview's colours: a drone keeps its colour
    this._drag = null;
    this._buildControls();
    for (const id of ['rv-map', 'rv-height']) {
      const c = $(id);
      c.addEventListener('pointermove', (e) => this._onPointer(id, e));
      c.addEventListener('pointerleave', () => this._setHover(null));
    }
    this._bindOrbit($('rv-map'));
    new ResizeObserver(() => this.draw()).observe($('rv-map'));
  }

  _buildControls() {
    const seg = $('rv-metric');
    for (const [id, label] of METRICS) {
      const b = el('button', { class: 'chip-btn', type: 'button', 'data-metric': id, 'aria-pressed': String(id === this.metric) }, label);
      b.addEventListener('click', () => {
        this.metric = id;
        this.render();
      });
      seg.append(b);
    }
    const views = $('rv-view');
    for (const [id, v] of Object.entries(VIEWS)) {
      const b = el('button', { class: 'chip-btn', type: 'button', 'data-view': id, 'aria-pressed': String(id === this.viewName) }, v.label);
      b.addEventListener('click', () => this.setView(id));
      views.append(b);
    }
    $('rv-pick').addEventListener('change', (e) => this.show(e.target.value));
    $('rv-download').addEventListener('click', () => this._download());
    $('rv-open').addEventListener('change', (e) => this._open(e.target.files?.[0]));
  }

  /** A recorded flight (a log). Returns its id. */
  add(log, { select = false } = {}) {
    checkLog(log);
    const f = this.flights.get(log.id) ?? {};
    f.log = log;
    f.a = analyseFlight(log);
    f.summary = { id: log.id, drone: log.drone, setup: log.setup, started: log.started, how: log.how, seconds: f.a.airborneS };
    this.flights.set(log.id, f);
    this._fillPicker();
    // One more drone of the swarm on screen: drawn with the others, the chosen one stays.
    if (this.current && this.current !== log.id && this._inGroup.get(this.current)?.includes(log.id)) this.render();
    else if (select || !this.current) this.show(log.id);
    return log.id;
  }

  /** Saved flights the helper knows (summaries only: their logs are fetched when chosen). */
  addSaved(list) {
    for (const s of list) if (!this.flights.has(s.id)) this.flights.set(s.id, { summary: s });
    this._fillPicker();
  }

  /** The log of a saved flight, as the helper sent it. */
  loaded(id, log) {
    if (log) this.add(log, { select: this.current === id });
  }

  /** A flight by its id, or a swarm by its picker value ('swarm:' and its first flight's id). */
  show(id) {
    if (String(id).startsWith('swarm:')) {
      const g = this.groups.find((x) => x[0] === id.slice(6));
      if (!g) return;
      id = g.includes(this.current) ? this.current : g[0]; // the drone chosen before, else the first
    }
    const f = this.flights.get(id);
    if (!f) return;
    this.current = id;
    this._syncPicker();
    // a swarm: the other drones' logs too, to draw them
    for (const m of this._inGroup.get(id) ?? []) if (m !== id && !this.flights.get(m)?.log) this.want(m);
    if (!f.log) {
      this.want(id);
      this._message('Loading the flight…');
      return;
    }
    this.hover = null;
    this.render();
  }

  _fillPicker() {
    const pick = $('rv-pick');
    const summaries = [...this.flights.values()].map((f) => f.summary);
    this.groups = swarmGroups(summaries);
    this._inGroup = new Map(this.groups.flatMap((g) => g.map((id) => [id, g])));
    const items = [];
    for (const s of summaries) {
      const g = this._inGroup.get(s.id);
      if (g && g[0] !== s.id) continue; // a swarm is listed once
      items.push({ s, g });
    }
    items.sort((a, b) => String(b.s.started).localeCompare(String(a.s.started)));
    pick.replaceChildren(...items.map(({ s, g }) => {
      const t = s.started ? new Date(s.started) : null;
      const when = t && !Number.isNaN(t.getTime()) ? t.toLocaleString([], { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' }) : s.id;
      if (!g) return el('option', { value: s.id }, `${when} · ${s.drone ?? 'drone'} · ${fmtTime(s.seconds)} · ${s.how ?? ''}`);
      const ss = g.map((id) => this.flights.get(id).summary);
      return el('option', { value: `swarm:${g[0]}` },
        `${when} · swarm of ${g.length}: ${ss.map((x) => x.drone).join(', ')} · ${fmtTime(Math.max(...ss.map((x) => x.seconds ?? 0)))} · ${s.how ?? ''}`);
    }));
    this._syncPicker();
  }

  _syncPicker() {
    if (!this.current) return;
    const g = this._inGroup.get(this.current);
    $('rv-pick').value = g ? `swarm:${g[0]}` : this.current;
  }

  _message(text) {
    $('rv-title').textContent = 'Flight review';
    $('rv-sub').textContent = text;
  }

  render() {
    const f = this.flights.get(this.current);
    if (!f?.log) return;
    const { log, a } = f;
    const hasError = !!f.a.setpoint; // setpoints held still at (a move's setpoint is only its goal)
    if (this.metric === 'error' && !hasError) this.metric = 'speed';
    for (const b of $('rv-metric').querySelectorAll('[data-metric]')) {
      b.setAttribute('aria-pressed', String(b.dataset.metric === this.metric));
      b.disabled = b.dataset.metric === 'error' && !hasError;
      b.title = b.disabled ? 'No setpoint was held still at in this flight (Flight Deck\'s hover and keyboard driving have none; Aerostack2\'s take-off and go-to setpoints are their goals)' : 'Distance from the setpoint while holding still at it';
    }
    const t = new Date(log.started);
    const when = Number.isNaN(t.getTime()) ? '' : `${t.toLocaleDateString([], { day: 'numeric', month: 'short' })}, ${t.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' })}`;
    const group = this._inGroup.get(this.current) ?? null;
    const setup = `${log.setup === 'optitrack' ? 'OptiTrack' : log.setup === 'flow' ? 'Flow deck' : ''}${log.source === 'demo' ? ' (demo)' : ''}`;
    if (group) {
      $('rv-title').textContent = `Swarm flight at ${when} · ${group.length} drones`;
      $('rv-sub').textContent = `${setup} · ${log.how} · shown: ${log.drone} (its path in colour, its numbers, findings and height) · path: ${log.path}`;
    } else {
      $('rv-title').textContent = `Flight at ${when} · ${log.drone}`;
      $('rv-sub').textContent = `${setup} · ${log.how} · path: ${log.path}`;
    }
    this._drones(group);
    this._tiles(log, a);
    this._findings(a);
    this.draw();
  }

  /** A swarm: one chip per drone (the one chosen pressed), and Others to hide the rest. */
  _drones(group) {
    const box = $('rv-drones');
    box.hidden = !group;
    if (!group) {
      box.replaceChildren();
      return;
    }
    const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
    const chips = group.map((id) => {
      const f = this.flights.get(id);
      const name = f.log?.drone ?? f.summary.drone ?? id;
      return el('button', {
        class: 'chip-btn rv-drone', type: 'button', 'data-flight': id, 'aria-pressed': String(id === this.current),
        title: id === this.current ? `${name}: shown` : `Show ${name}: its path in colour, its numbers, findings and height`,
        onclick: () => this.show(id),
      }, el('span', { class: 'rv-dot', style: `background: ${this.colors.color(name, theme)}`, 'aria-hidden': 'true' }), name);
    });
    const others = el('button', {
      class: 'chip-btn rv-others', type: 'button', 'aria-pressed': String(this.showOthers),
      title: this.showOthers ? 'Hide the other drones\' paths' : 'Show the other drones\' paths, faint',
      onclick: () => {
        this.showOthers = !this.showOthers;
        this.render();
      },
    }, 'Others');
    box.replaceChildren(el('span', { class: 'rv-drones-label' }, 'Drone'), ...chips, others);
  }

  _tiles(log, a) {
    const tiles = [
      ['Flight time', fmtTime(a.airborneS), a.ending === 'stop' ? 'ended by STOP' : 'take-off to landing'],
      ['Distance', `${a.distance.toFixed(1)} m`, 'flown in the air'],
      ['Max height', `${a.maxHeight.toFixed(2)} m`, log.target?.z ? `target ${log.target.z.toFixed(2)} m` : 'above the floor'],
      ['Max speed', `${a.maxSpeed.toFixed(2)} m/s`, a.maxSpeedAt >= 0 ? `at ${fmtTime(log.pose.t[a.maxSpeedAt])}` : ''],
      ['Held within', a.hold ? cm(a.hold.radius) : '–', a.hold ? `95 % of ${Math.round(a.hold.seconds)} s holding still` : 'never asked to hold 3 s'],
      a.setpoint
        ? ['Off its setpoint', cm(a.setpoint.mean), `holding still; at most ${cm(a.setpoint.max)}`]
        : ['Height error', a.heightError ? cm(a.heightError.mean) : '–', a.heightError ? `holding; at most ${cm(a.heightError.max)}` : 'no setpoint held'],
      ['Battery', a.battery ? `${a.battery.start.toFixed(2)} → ${a.battery.end.toFixed(2)} V` : '–', a.battery ? `lowest ${a.battery.min.toFixed(2)} V` : 'not recorded'],
      ['Touchdown', finite(a.touchdown) ? `${a.touchdown.toFixed(2)} m/s` : a.ending === 'stop' ? 'STOP' : '–', finite(a.touchdown) ? 'down, at the floor' : 'motors cut in the air'],
    ];
    $('rv-tiles').replaceChildren(...tiles.map(([k, v, s]) => el('div', { class: 'rv-tile' },
      el('dt', {}, k), el('dd', {}, v), el('small', {}, s))));
  }

  _findings(a) {
    const icon = { ok: '✓', warn: '!', stop: '✕', info: 'i' };
    const word = { ok: 'OK', warn: 'Check', stop: 'STOP', info: 'Note' };
    $('rv-findings').replaceChildren(...a.findings.map((f) => el('li', { class: `rv-f ${f.level}` },
      el('span', { class: 'rv-f-icon', 'aria-hidden': 'true' }, icon[f.level]),
      el('span', { class: 'rv-f-word' }, word[f.level]),
      el('span', { class: 'rv-f-text' }, f.text))));
  }

  // ------------------------------------------------------------------ the 3D camera

  /** A preset view: 3D, Top or Side (zoom back to the whole flight). */
  setView(name) {
    this.viewName = name;
    this.cam = { ...VIEWS[name], zoom: 1 };
    for (const b of $('rv-view').querySelectorAll('[data-view]')) b.setAttribute('aria-pressed', String(b.dataset.view === name));
    this.draw();
  }

  _bindOrbit(c) {
    c.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      this._drag = { x: e.clientX, y: e.clientY, az: this.cam.az, el: this.cam.el, moved: false };
      c.style.cursor = '';
      try {
        c.setPointerCapture(e.pointerId);
      } catch {
        // turning still works while the pointer stays on the canvas
      }
      c.classList.add('dragging');
    });
    c.addEventListener('pointermove', (e) => {
      const d = this._drag;
      if (!d) return;
      if (!(e.buttons & 1)) {
        this._endDrag(c);
        return;
      }
      const dx = e.clientX - d.x;
      const dy = e.clientY - d.y;
      if (Math.hypot(dx, dy) > 3) d.moved = true;
      if (!d.moved) return;
      this.cam.az = d.az - dx * 0.008;
      this.cam.el = Math.max(0, Math.min((89 * Math.PI) / 180, d.el + dy * 0.008));
      this._customView();
      this._setHover(null);
    });
    c.addEventListener('pointerup', (e) => {
      const d = this._drag;
      this._endDrag(c);
      if (d && !d.moved) {
        // a click, not a turn: on another drone's path, that drone is shown
        const r = c.getBoundingClientRect();
        const o = this._otherAt(e.clientX - r.left, e.clientY - r.top);
        if (o) this.show(o.id);
      }
    });
    for (const type of ['pointercancel', 'lostpointercapture']) c.addEventListener(type, () => this._endDrag(c));
    c.addEventListener('wheel', (e) => {
      e.preventDefault(); // the page does not scroll while the pointer zooms the flight
      this.cam.zoom = Math.max(0.4, Math.min(6, this.cam.zoom * Math.exp(-e.deltaY * 0.0012)));
      this.draw();
    }, { passive: false });
    c.addEventListener('dblclick', () => this.setView(this.viewName === 'custom' ? '3d' : this.viewName));
  }

  _endDrag(c) {
    this._drag = null;
    c.classList.remove('dragging');
  }

  /** Turned by hand: no preset is pressed any more. */
  _customView() {
    if (this.viewName !== 'custom') {
      this.viewName = 'custom';
      for (const b of $('rv-view').querySelectorAll('[data-view]')) b.setAttribute('aria-pressed', 'false');
    }
    this.draw();
  }

  // ------------------------------------------------------------------ drawing

  draw() {
    const f = this.flights.get(this.current);
    if (!f?.log || $('tab-review')?.hidden !== false) return;
    const offs = this._offsets();
    this._drawMap(f.log, f.a, this._others(offs), offs.get(this.current) ?? [0, 0]);
    this._drawStrip(f.log, f.a);
  }

  /** A swarm's other drones with their logs, drawn faint (none for a flight alone, or with Others off). */
  _others(offs) {
    const g = this._inGroup.get(this.current);
    if (!g || !this.showOthers) return [];
    const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
    return g.filter((id) => id !== this.current && this.flights.get(id)?.log).map((id) => {
      const { log, a } = this.flights.get(id);
      return { id, name: log.drone, log, a, color: this.colors.color(log.drone, theme), off: offs.get(id) ?? [0, 0] };
    });
  }

  /** Where each drone of the swarm is drawn from: as measured, or (Flow deck) side by side from its own spot. */
  _offsets() {
    const out = new Map();
    const g = this._inGroup.get(this.current);
    if (!g) return out;
    const flow = this.flights.get(this.current)?.log?.setup === 'flow';
    g.forEach((id, i) => out.set(id, flow ? [0, ((g.length - 1) / 2 - i) * FLOW_SPACING_M] : [0, 0]));
    return out;
  }

  /** The other drone whose path passes within 10 px of (x, y) on the trajectory, or null. */
  _otherAt(x, y) {
    let best = null;
    let d2 = 10 * 10;
    for (const o of this._othersProj ?? []) {
      for (const [px, py] of o.pts) {
        const d = (px - x) ** 2 + (py - y) ** 2;
        if (d < d2) {
          d2 = d;
          best = o;
        }
      }
    }
    return best;
  }

  _theme() {
    const dark = document.documentElement.dataset.theme !== 'light';
    return {
      stops: dark ? DARK_STOPS : LIGHT_STOPS,
      surface: css('--surface') || (dark ? '#0b0f15' : '#ffffff'),
      grid: css('--border') || '#19212c',
      text: css('--text'),
      text2: css('--text-secondary'),
      text3: css('--text-tertiary'),
      critical: css('--critical') || '#dc3c3d',
    };
  }

  /**
   * @param others a swarm's other drones, drawn faint: [{id, name, log, a, color, off}]
   * @param off where this drone is drawn from ([0, 0]: as measured; see _offsets)
   */
  _drawMap(log, a, others = [], off = [0, 0]) {
    const { ctx, w, h } = fit($('rv-map'));
    const th = this._theme();
    const p = log.pose;
    const g = a.phases.ground;
    const [ox, oy] = off;
    const px = p.x.map((v) => v + ox);
    const py = p.y.map((v) => v + oy);
    ctx.clearRect(0, 0, w, h);
    // what to frame: the paths, the setpoints and the fence (heights above the floor), at least 1 m
    const xs = [...px];
    const ys = [...py];
    const zs = p.z.map((z) => z - g);
    if (log.ref?.x) {
      xs.push(...log.ref.x.map((v) => v + ox));
      ys.push(...log.ref.y.map((v) => v + oy));
      zs.push(...log.ref.z.map((z) => z - g));
    }
    for (const o of others) {
      const q = o.log.pose;
      for (let i = 0; i < q.t.length; i++) {
        xs.push(q.x[i] + o.off[0]);
        ys.push(q.y[i] + o.off[1]);
        zs.push(q.z[i] - o.a.phases.ground);
      }
    }
    if (log.fence) {
      xs.push(log.fence.x + ox - log.fence.half, log.fence.x + ox + log.fence.half);
      ys.push(log.fence.y + oy - log.fence.half, log.fence.y + oy + log.fence.half);
      zs.push(log.fence.zmax ?? 0);
    }
    const [x0, x1] = bounds(xs);
    const [y0, y1] = bounds(ys);
    const zTop = Math.max(0.3, bounds(zs)[1]);
    const span = Math.max(1, x1 - x0, y1 - y0, zTop);
    const target = [(x0 + x1) / 2, (y0 + y1) / 2, zTop / 2];
    const { az, el: elev, zoom } = this.cam;
    const dist = (span * 2.4) / zoom;
    const eye = [target[0] + dist * Math.cos(elev) * Math.cos(az), target[1] + dist * Math.cos(elev) * Math.sin(az),
      target[2] + dist * Math.sin(elev)];
    const fwd = norm3(sub3(target, eye));
    const right = norm3(cross3(fwd, [0, 0, 1]));
    const up = cross3(right, fwd);
    const focal = (Math.min(w, h * 1.3) * 0.5) / Math.tan(FOV);
    const P = (x, y, z) => {
      const d = sub3([x, y, z], eye);
      const depth = Math.max(0.05, dot3(d, fwd));
      return [w / 2 + (focal * dot3(d, right)) / depth, h * 0.52 - (focal * dot3(d, up)) / depth];
    };
    const line = (pts, color, width, dash = []) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.setLineDash(dash);
      ctx.beginPath();
      pts.forEach(([px, py], i) => (i ? ctx.lineTo(px, py) : ctx.moveTo(px, py)));
      ctx.stroke();
      ctx.setLineDash([]);
    };
    // the floor: a 0.5 m grid around the flight
    const gx0 = Math.floor((x0 - 0.5) / GRID_M) * GRID_M;
    const gx1 = Math.ceil((x1 + 0.5) / GRID_M) * GRID_M;
    const gy0 = Math.floor((y0 - 0.5) / GRID_M) * GRID_M;
    const gy1 = Math.ceil((y1 + 0.5) / GRID_M) * GRID_M;
    ctx.lineCap = 'round';
    for (let x = gx0; x <= gx1 + 1e-9; x += GRID_M) line([P(x, gy0, 0), P(x, gy1, 0)], th.grid, 1);
    for (let y = gy0; y <= gy1 + 1e-9; y += GRID_M) line([P(gx0, y, 0), P(gx1, y, 0)], th.grid, 1);
    // the path's shadow on the floor: its footprint, from any side
    const t0 = a.phases.takeoff ?? p.t[0];
    const t1 = a.phases.landed ?? p.t[p.t.length - 1];
    const air = (i) => p.t[i] >= t0 && p.t[i] <= t1;
    const shadow = [];
    for (let i = 0; i < p.t.length; i++) if (air(i)) shadow.push(P(px[i], py[i], 0));
    ctx.globalAlpha = 0.55;
    if (shadow.length > 1) line(shadow, th.text3, 1.5);
    ctx.globalAlpha = 1;
    // a swarm's other drones: faint, each in its colour with its faint shadow, named at its
    // highest point (a click on one shows it)
    this._othersProj = [];
    const otherNames = [];
    for (const o of others) {
      const q = o.log.pose;
      const og = o.a.phases.ground;
      const qt0 = o.a.phases.takeoff ?? q.t[0];
      const qt1 = o.a.phases.landed ?? q.t[q.t.length - 1];
      const pts = [];
      const floor = [];
      let top = 0;
      let topZ = -Infinity;
      for (let i = 0; i < q.t.length; i++) {
        if (q.t[i] < qt0 || q.t[i] > qt1) continue;
        const [X, Y, Z] = [q.x[i] + o.off[0], q.y[i] + o.off[1], q.z[i] - og];
        pts.push(P(X, Y, Z));
        floor.push(P(X, Y, 0));
        if (Z > topZ) {
          topZ = Z;
          top = pts.length - 1;
        }
      }
      if (pts.length < 2) continue;
      ctx.globalAlpha = 0.25;
      line(floor, th.text3, 1);
      ctx.globalAlpha = 0.55;
      line(pts, o.color, 1.6);
      ctx.globalAlpha = 1;
      this._othersProj.push({ id: o.id, name: o.name, pts });
      otherNames.push({ x: pts[top][0], y: pts[top][1], text: o.name, color: o.color });
    }
    // a height ruler at the take-off spot, just above the highest point, ticks every 0.25 or 0.5 m
    const ti = Math.max(0, indexAt(p.t, a.phases.takeoff ?? p.t[0]));
    const rx = px[ti];
    const ry = py[ti];
    const top = zTop * 1.08;
    const tick = zTop < 0.8 ? 0.25 : GRID_M;
    line([P(rx, ry, 0), P(rx, ry, top)], th.text3, 1);
    ctx.fillStyle = th.text3;
    ctx.font = '10px system-ui, sans-serif';
    for (let z = tick; z <= top + 1e-9; z += tick) {
      const [qx, qy] = P(rx, ry, z);
      line([[qx - 4, qy], [qx + 4, qy]], th.text3, 1);
      ctx.fillText(`${tick < GRID_M ? z.toFixed(2) : z.toFixed(1)} m`, qx + 6, qy + 3);
    }
    // the fence (keyboard driving): its box, from its lowest to its highest height
    if (log.fence) {
      const fe = { ...log.fence, x: log.fence.x + ox, y: log.fence.y + oy };
      const [lo, hi] = [fe.zmin ?? 0, fe.zmax ?? zTop];
      const c = [[fe.x - fe.half, fe.y - fe.half], [fe.x + fe.half, fe.y - fe.half], [fe.x + fe.half, fe.y + fe.half], [fe.x - fe.half, fe.y + fe.half]];
      for (const z of [lo, hi]) line([...c, c[0]].map(([cx, cy]) => P(cx, cy, z)), th.text3, 1, [5, 4]);
      for (const [cx, cy] of c) line([P(cx, cy, lo), P(cx, cy, hi)], th.text3, 1, [5, 4]);
      const [lx, ly] = P(fe.x - fe.half, fe.y + fe.half, hi);
      ctx.fillStyle = th.text3;
      ctx.font = '11px system-ui, sans-serif';
      ctx.fillText(`${fe.half} m fence`, lx + 4, ly - 5);
    }
    // the setpoints: dashed
    if (log.ref?.t?.length > 1) {
      line(log.ref.x.map((x, i) => P(x + ox, log.ref.y[i] + oy, log.ref.z[i] - g)), th.text3, 1.5, [4, 4]);
    }
    // the path, coloured by the measure (in the air only: before and after it sits on the floor)
    const m = pathMetric(log, this.metric);
    const vals = m.values.filter((v, i) => finite(v) && air(i));
    const lo = Math.min(0, ...vals);
    const hi = Math.max(lo + 1e-6, ...vals);
    this._legend(m, lo, hi, th);
    const proj = p.t.map((_, i) => P(px[i], py[i], p.z[i] - g));
    this._proj = proj;
    ctx.lineWidth = 2.5;
    ctx.lineJoin = 'round';
    for (let i = 1; i < p.t.length; i++) {
      if (!air(i) || !air(i - 1)) continue;
      const v = m.values[i];
      ctx.strokeStyle = finite(v) ? rampColor(th.stops, (v - lo) / (hi - lo)) : th.text3;
      ctx.beginPath();
      ctx.moveTo(proj[i - 1][0], proj[i - 1][1]);
      ctx.lineTo(proj[i][0], proj[i][1]);
      ctx.stroke();
    }
    // markers: >= 8 px, a 2 px ring in the surface colour, labelled, each with its drop line to the floor
    const at = (t) => Math.max(0, indexAt(p.t, t));
    const marks = [];
    if (a.phases.takeoff !== undefined) marks.push({ i: at(a.phases.takeoff), shape: 'ring', label: 'Take-off' });
    if (a.ending === 'stop') marks.push({ i: at(a.stopAt - 1e-6), shape: 'x', label: 'STOP', color: th.critical });
    else if (a.phases.landed !== undefined) marks.push({ i: at(a.phases.landed), shape: 'square', label: 'Landed' });
    if (a.maxSpeedAt >= 0) marks.push({ i: a.maxSpeedAt, shape: 'tri', label: `${a.maxSpeed.toFixed(2)} m/s` });
    if (a.setpoint && a.setpoint.max > 0.05) marks.push({ i: a.setpoint.maxAt, shape: 'diamond', label: `${cm(a.setpoint.max)} off` });
    for (const mk of marks) {
      if (p.z[mk.i] - g > 0.02) line([proj[mk.i], P(px[mk.i], py[mk.i], 0)], th.text3, 1, [3, 3]);
    }
    for (const mk of marks) this._marker(ctx, proj[mk.i][0], proj[mk.i][1], mk.shape, mk.color ?? th.text, th.surface);
    this._labels(ctx, marks.map((mk) => ({ x: proj[mk.i][0], y: proj[mk.i][1], text: mk.label })), th.text2, w);
    ctx.font = '600 11px system-ui, sans-serif';
    for (const n of otherNames) {
      ctx.fillStyle = n.color;
      ctx.fillText(n.text, n.x + 6, n.y - 6);
    }
    if (this.hover !== null) {
      line([proj[this.hover], P(px[this.hover], py[this.hover], 0)], th.text2, 1, [2, 3]);
      this._marker(ctx, proj[this.hover][0], proj[this.hover][1], 'dot', th.text, th.surface);
    }
    ctx.lineCap = 'butt';
    ctx.fillStyle = th.text3;
    ctx.font = '11px system-ui, sans-serif';
    const notes = [`grid ${GRID_M} m`];
    if (others.length) notes.push('faint: the other drones, click one to show it');
    if (others.length && log.setup === 'flow') notes.push('Flow deck: side by side, each from its own start');
    ctx.fillText([...notes, 'drag to turn · scroll to zoom · double-click: back to the view'].join(' · '), 8, h - 8);
  }

  _marker(ctx, x, y, shape, color, ring) {
    ctx.save();
    ctx.lineWidth = 2;
    const r = shape === 'dot' ? 5 : 6;
    const path = () => {
      ctx.beginPath();
      if (shape === 'square') ctx.rect(x - r + 1, y - r + 1, 2 * r - 2, 2 * r - 2);
      else if (shape === 'tri') { ctx.moveTo(x, y - r); ctx.lineTo(x + r, y + r * 0.8); ctx.lineTo(x - r, y + r * 0.8); ctx.closePath(); }
      else if (shape === 'diamond') { ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath(); }
      else ctx.arc(x, y, r, 0, 2 * Math.PI);
    };
    if (shape === 'x') {
      ctx.strokeStyle = ring;
      ctx.lineWidth = 6;
      ctx.beginPath(); ctx.moveTo(x - r, y - r); ctx.lineTo(x + r, y + r); ctx.moveTo(x + r, y - r); ctx.lineTo(x - r, y + r); ctx.stroke();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.5;
      ctx.stroke();
    } else {
      path();
      ctx.strokeStyle = ring;
      ctx.lineWidth = 4; // the 2 px surface ring around the mark
      ctx.stroke();
      if (shape === 'ring') {
        ctx.fillStyle = ring;
        ctx.fill();
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.stroke();
      } else {
        ctx.fillStyle = color;
        ctx.fill();
      }
    }
    ctx.restore();
  }

  /** Marker labels to the right (left near the edge), nudged apart vertically. */
  _labels(ctx, items, color, w) {
    ctx.font = '11px system-ui, sans-serif';
    ctx.fillStyle = color;
    const placed = [];
    for (const it of items.sort((a, b) => a.y - b.y)) {
      let y = it.y + 4;
      while (placed.some((p) => Math.abs(p.y - y) < 13 && Math.abs(p.x - it.x) < 110)) y += 13;
      const width = ctx.measureText(it.text).width;
      const x = it.x + 10 + width > w - 4 ? it.x - 10 - width : it.x + 10;
      ctx.fillText(it.text, x, y);
      placed.push({ x: it.x, y });
    }
  }

  _legend(m, lo, hi, th) {
    const stops = th.stops.map((c, i) => `${c} ${Math.round((100 * i) / (th.stops.length - 1))}%`).join(', ');
    $('rv-legend-bar').style.background = `linear-gradient(90deg, ${stops})`;
    const unit = m.unit;
    const fmt = (v) => (unit === 'm' && hi < 1 ? cm(v) : `${v.toFixed(2)} ${unit}`);
    $('rv-legend-lo').textContent = fmt(lo);
    $('rv-legend-hi').textContent = fmt(hi);
    $('rv-legend-label').textContent = `Path colour: ${m.label.toLowerCase()}`;
  }

  _drawStrip(log, a) {
    const { ctx, w, h } = fit($('rv-height'));
    const th = this._theme();
    const p = log.pose;
    ctx.clearRect(0, 0, w, h);
    const g = a.phases.ground;
    const tMin = p.t[0];
    const tMax = p.t[p.t.length - 1];
    const zMax = Math.max(0.5, a.maxHeight, log.target?.z ?? 0) * 1.15;
    const left = 36;
    const right = 8;
    const top = 16;
    const bottom = 18;
    const T = (t) => left + ((t - tMin) / Math.max(1e-6, tMax - tMin)) * (w - left - right);
    const Z = (z) => h - bottom - (z / zMax) * (h - top - bottom);
    this._strip = { T, tMin, tMax, left, right, w };
    // axis: floor line and two height marks
    ctx.strokeStyle = th.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const z of [0, Math.round((zMax / 2) * 10) / 10]) { ctx.moveTo(left, Math.round(Z(z)) + 0.5); ctx.lineTo(w - right, Math.round(Z(z)) + 0.5); }
    ctx.stroke();
    ctx.fillStyle = th.text3;
    ctx.font = '10px system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText('0 m', left - 5, Z(0) + 3);
    ctx.fillText(`${(Math.round((zMax / 2) * 10) / 10).toFixed(1)} m`, left - 5, Z(Math.round((zMax / 2) * 10) / 10) + 3);
    ctx.textAlign = 'left';
    // target height: dashed
    if (finite(log.target?.z)) {
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = th.text3;
      ctx.beginPath(); ctx.moveTo(left, Z(log.target.z)); ctx.lineTo(w - right, Z(log.target.z)); ctx.stroke();
      ctx.setLineDash([]);
    }
    // events: ticks with names
    const ev = log.events.filter((e) => ['takeoff', 'landed', 'stop'].includes(e.kind));
    for (const e of ev) {
      const x = Math.round(T(e.t)) + 0.5;
      ctx.strokeStyle = e.kind === 'stop' ? th.critical : th.text3;
      ctx.beginPath(); ctx.moveTo(x, top - 4); ctx.lineTo(x, h - bottom); ctx.stroke();
      ctx.fillStyle = e.kind === 'stop' ? th.critical : th.text3;
      ctx.fillText({ takeoff: 'take-off', landed: 'landed', stop: 'STOP' }[e.kind], x + 3, top - 4);
    }
    // the height: one series, 2 px
    ctx.strokeStyle = th.stops[Math.round(th.stops.length * 0.6)];
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    p.t.forEach((t, i) => (i ? ctx.lineTo(T(t), Z(p.z[i] - g)) : ctx.moveTo(T(t), Z(p.z[i] - g))));
    ctx.stroke();
    // time axis
    ctx.fillStyle = th.text3;
    ctx.fillText(fmtTime(tMin), left, h - 4);
    ctx.textAlign = 'right';
    ctx.fillText(fmtTime(tMax), w - right, h - 4);
    ctx.textAlign = 'left';
    if (this.hover !== null) {
      const x = T(p.t[this.hover]);
      ctx.strokeStyle = th.text2;
      ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, h - bottom); ctx.stroke();
      this._marker(ctx, x, Z(p.z[this.hover] - g), 'dot', th.text, th.surface);
    }
  }

  // ------------------------------------------------------------------ hover

  _onPointer(which, e) {
    const f = this.flights.get(this.current);
    if (!f?.log) return;
    const p = f.log.pose;
    const r = e.currentTarget.getBoundingClientRect();
    const mx = e.clientX - r.left;
    const my = e.clientY - r.top;
    let best = null;
    if (which === 'rv-map' && this._proj) {
      if (this._drag) return; // turning the view, not pointing at it
      let d2 = 18 * 18; // the hit area is wider than the 2 px line
      for (let i = 0; i < p.t.length; i++) {
        const dx = this._proj[i][0] - mx;
        const dy = this._proj[i][1] - my;
        if (dx * dx + dy * dy < d2) { d2 = dx * dx + dy * dy; best = i; }
      }
      // over another drone's path: say whose, and that a click shows it
      const o = best === null ? this._otherAt(mx, my) : null;
      e.currentTarget.style.cursor = o ? 'pointer' : '';
      if (o) {
        this._setHover(null);
        const tip = $('rv-tip');
        tip.replaceChildren(el('b', {}, o.name), el('span', {}, 'click to show it'));
        tip.style.left = `${Math.min(e.currentTarget.getBoundingClientRect().width - 170, mx + 14)}px`;
        tip.style.top = `${Math.max(4, my - 10)}px`;
        tip.hidden = false;
        return;
      }
    } else if (which === 'rv-height' && this._strip) {
      const s = this._strip;
      if (mx >= s.left && mx <= s.w - s.right) {
        const t = s.tMin + ((mx - s.left) / (s.w - s.left - s.right)) * (s.tMax - s.tMin);
        best = Math.max(0, indexAt(p.t, t));
      }
    }
    this._setHover(best, e);
  }

  _setHover(i, e) {
    this.hover = i;
    const tip = $('rv-tip');
    const f = this.flights.get(this.current);
    if (i === null || !f?.log) {
      tip.hidden = true;
      this.draw();
      return;
    }
    const { log, a } = f;
    const p = log.pose;
    const sp = pathMetric(log, 'speed').values[i];
    const err = log.ref?.t?.length ? pathMetric(log, 'error').values[i] : NaN;
    tip.replaceChildren(
      el('b', {}, fmtTime(p.t[i])),
      el('span', {}, `height ${(p.z[i] - a.phases.ground).toFixed(2)} m`),
      el('span', {}, `speed ${finite(sp) ? sp.toFixed(2) : '–'} m/s`),
      ...(finite(err) ? [el('span', {}, `setpoint ${cm(err)} off`)] : []),
      el('span', {}, `x ${p.x[i].toFixed(2)}  y ${p.y[i].toFixed(2)} m`),
    );
    const wrap = $('rv-map').parentElement.getBoundingClientRect();
    const [x, y] = this._proj?.[i] ?? [0, 0]; // where the last drawing put it
    tip.style.left = `${Math.min(wrap.width - 170, x + 14)}px`;
    tip.style.top = `${Math.max(4, y - 10)}px`;
    tip.hidden = false;
    this.draw();
  }

  // ------------------------------------------------------------------ files

  _download() {
    const f = this.flights.get(this.current);
    if (!f?.log) return;
    const a = el('a', { href: URL.createObjectURL(new Blob([JSON.stringify(f.log)], { type: 'application/json' })), download: `${f.log.id}.json` });
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }

  async _open(file) {
    if (!file) return;
    try {
      this.add(JSON.parse(await file.text()), { select: true });
    } catch (e) {
      this._message(`Could not open ${file.name}: ${e.message}`);
    }
    $('rv-open').value = '';
  }
}
