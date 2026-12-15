// Flight review: a recorded flight in a few precise numbers and findings.
//
// Two recorders write the same log format:
//   - the page (js/flightlog.js), for flights it sees over the radio: the Flow-deck setup
//     and the demo. The path is the drone's own estimate (drift does not show in it).
//   - the Aerostack2 helper (dev/as2_helper.py), for every armed Aerostack2 flight of
//     crazy01 or cf_brushless, whoever flies it (Flight Deck or a script). The path is
//     Aerostack2's pose: OptiTrack for crazy01.
//
// Log (JSON): {
//   format: 'flightdeck-log', version: 1, id, drone, setup ('optitrack' | 'flow'),
//   source ('aerostack2' | 'page' | 'demo'), started (ISO time), how (who flew it),
//   path (what the pose is), target: {z}?, fence: {x, y, half, zmin, zmax}?,
//   pose:    {t, x, y, z, yaw}   seconds from the log start, metres, radians
//   ref:     {t, x, y, z}?       position setpoints (Aerostack2 motion_reference/pose)
//   battery: {t, v}?             volts
//   motors:  {t, m1, m2, m3, m4}? percent of full thrust (page flights)
//   events:  [{t, kind, text?}]  armed, takeoff, flying, landing, landed, disarmed, stop,
//                                keys (text: which), drive (keyboard driving on), note
// }

export const LOG_FORMAT = 'flightdeck-log';
export const LOG_VERSION = 1;

/** The limits behind the findings. */
export const REVIEW = Object.freeze({
  airborneZ: 0.05, // m above the floor counts as in the air (logs without events)
  holdMinS: 3, // a stretch of holding still must last this long to be measured
  holdSettleS: 1, // ...and starts this long after the last move
  refFreshS: 0.25, // a setpoint this close in time counts for the error
  speedWindowS: 0.2, // speed from positions this far apart (OptiTrack jitter)
  pathStepS: 0.1, // the distance flown, from positions this far apart
  touchdownWindowS: 0.4, // vertical speed over the last moment before landing
  hardTouchdown: 0.5, // m/s down at touchdown: harder than this is a hard landing
  climbDriftWarn: 0.15, // m sideways while climbing straight up
  holdWarn: 0.1, // m: wandering further than this while holding still
  errorWarn: 0.2, // m: further than this from the setpoint
  batteryLow: 3.5, // V at the end: charge before flying again (1-cell LiPo)
  motorSaturation: 95, // % of full thrust: a motor at its limit cannot correct any more
  motorSaturationWarn: 0.05, // share of the flight with a motor at its limit
  motorImbalanceWarn: 0.1, // one motor working this much harder than the average
  swarmSlackS: 2, // s: logs starting within their flights (plus this) were flown together
});

const finite = (v) => typeof v === 'number' && Number.isFinite(v);

function median(values) {
  const v = values.filter(finite).sort((a, b) => a - b);
  if (!v.length) return NaN;
  const m = v.length >> 1;
  return v.length % 2 ? v[m] : (v[m - 1] + v[m]) / 2;
}

function percentile(values, p) {
  const v = values.filter(finite).sort((a, b) => a - b);
  if (!v.length) return NaN;
  return v[Math.min(v.length - 1, Math.max(0, Math.ceil(p * v.length) - 1))];
}

/** Index of the last sample at or before t (-1 if none). Times ascend. */
export function indexAt(times, t) {
  let lo = 0;
  let hi = times.length - 1;
  if (hi < 0 || times[0] > t) return -1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

/** A recorded log, checked: throws on anything that is not a Flight Deck log. */
export function checkLog(log) {
  if (!log || log.format !== LOG_FORMAT) throw new Error('Not a Flight Deck flight log.');
  if (log.version > LOG_VERSION) throw new Error(`Flight log version ${log.version} is newer than this page (${LOG_VERSION}).`);
  const p = log.pose;
  if (!p || !Array.isArray(p.t) || p.t.length < 2) throw new Error('The flight log has no path.');
  for (const k of ['x', 'y', 'z']) {
    if (!Array.isArray(p[k]) || p[k].length !== p.t.length) throw new Error(`The flight log's path is incomplete (${k}).`);
  }
  log.events = Array.isArray(log.events) ? log.events : [];
  return log;
}

function firstEvent(log, kind) {
  return log.events.find((e) => e.kind === kind);
}

function lastEvent(log, kind) {
  for (let i = log.events.length - 1; i >= 0; i--) if (log.events[i].kind === kind) return log.events[i];
  return undefined;
}

/** The floor height: the median z before take-off (or of the first second). */
export function groundZ(log) {
  const p = log.pose;
  const until = firstEvent(log, 'takeoff')?.t ?? p.t[0] + 1;
  const z = [];
  for (let i = 0; i < p.t.length && p.t[i] <= until; i++) z.push(p.z[i]);
  return finite(median(z)) ? median(z) : p.z[0];
}

/**
 * The flight's phases, from its events or, without them, from its height:
 * {takeoff, flying, landing, landed} in seconds (flying/landing may be undefined).
 */
export function phases(log) {
  const ground = groundZ(log);
  const p = log.pose;
  let takeoff = firstEvent(log, 'takeoff')?.t;
  let landed = lastEvent(log, 'landed')?.t;
  if (takeoff === undefined || landed === undefined) {
    const up = p.t.filter((_, i) => p.z[i] - ground > REVIEW.airborneZ);
    takeoff ??= up[0];
    landed ??= up[up.length - 1];
  }
  const flying = log.events.find((e) => e.kind === 'flying' && e.t >= (takeoff ?? -Infinity))?.t;
  const landing = log.events.find((e) => e.kind === 'landing' && e.t >= (flying ?? takeoff ?? -Infinity))?.t;
  // Aerostack2 may report "landed" only with the disarm, a second or two after the drone
  // reached the floor: the flight ends at the touchdown, read from the height.
  if (landed !== undefined && landing !== undefined) {
    for (let i = Math.max(0, indexAt(p.t, landing)); i < p.t.length && p.t[i] <= landed; i++) {
      if (p.z[i] - ground <= 0.03) {
        landed = p.t[i];
        break;
      }
    }
  }
  return { ground, takeoff, flying, landing, landed };
}

/** Speed (m/s) at every path sample, from positions REVIEW.speedWindowS apart. */
export function speeds(log) {
  const p = log.pose;
  const n = p.t.length;
  const half = REVIEW.speedWindowS / 2;
  const out = new Array(n).fill(NaN);
  let a = 0;
  let b = 0;
  for (let i = 0; i < n; i++) {
    while (a < i && p.t[a] < p.t[i] - half) a++;
    while (b < n - 1 && p.t[b + 1] <= p.t[i] + half) b++;
    // sparser than the window (10 Hz and slower): the neighbouring samples instead
    const lo = b - a >= 1 ? a : Math.max(0, i - 1);
    const hi = b - a >= 1 ? b : Math.min(n - 1, i + 1);
    const dt = p.t[hi] - p.t[lo];
    if (hi > lo && dt > 0) out[i] = Math.hypot(p.x[hi] - p.x[lo], p.y[hi] - p.y[lo], p.z[hi] - p.z[lo]) / dt;
  }
  return out;
}

/** Distance from every path sample to the setpoint at that time (NaN where there is none). */
export function setpointErrors(log) {
  const p = log.pose;
  const r = log.ref;
  const out = new Array(p.t.length).fill(NaN);
  if (!r?.t?.length) return out;
  for (let i = 0; i < p.t.length; i++) {
    const j = indexAt(r.t, p.t[i]);
    if (j >= 0 && p.t[i] - r.t[j] <= REVIEW.refFreshS) {
      out[i] = Math.hypot(p.x[i] - r.x[j], p.y[i] - r.y[j], p.z[i] - r.z[j]);
    }
  }
  return out;
}

/** Distance flown between t0 and t1, from positions REVIEW.pathStepS apart. */
export function pathLength(log, t0, t1) {
  const p = log.pose;
  const step = (a, b) => Math.hypot(p.x[b] - p.x[a], p.y[b] - p.y[a], p.z[b] - p.z[a]);
  let total = 0;
  let last = -1;
  let lastIn = -1;
  for (let i = 0; i < p.t.length; i++) {
    if (p.t[i] < t0 || p.t[i] > t1) continue;
    lastIn = i;
    if (last >= 0 && p.t[i] - p.t[last] < REVIEW.pathStepS) continue;
    if (last >= 0) total += step(last, i);
    last = i;
  }
  if (lastIn > last && last >= 0) total += step(last, lastIn); // the stretch after the last full step
  return total;
}

/**
 * The stretches when nothing asked the drone to move: from REVIEW.holdSettleS after the
 * last move until the next one. Moves are keys held (keyboard driving), a setpoint
 * moving, or the climb and the landing.
 */
export function stillStretches(log, ph = phases(log)) {
  let start = ph.flying ?? (ph.takeoff !== undefined ? ph.takeoff + 2 : undefined);
  const end = ph.landing ?? ph.landed;
  if (start === undefined || end === undefined || end <= start) return [];
  // The climb is a move too: Aerostack2 may call it flying before the target height (0.34 of
  // 0.5 m in a simulated flight). Holding starts once there, and settled.
  const p = log.pose;
  if (finite(log.target?.z)) {
    for (let i = Math.max(0, indexAt(p.t, start)); i < p.t.length && p.t[i] < end; i++) {
      if (Math.abs(p.z[i] - ph.ground - log.target.z) <= 0.03) {
        start = Math.max(start, p.t[i]);
        break;
      }
    }
  }
  start += REVIEW.holdSettleS;
  if (end <= start) return [];
  const moves = []; // [from, to]
  // keyboard: from a key press until all keys are up
  let pressed;
  for (const e of log.events) {
    if (e.kind !== 'keys') continue;
    const none = !e.text || e.text === 'none';
    if (!none && pressed === undefined) pressed = e.t;
    if (none && pressed !== undefined) {
      moves.push([pressed, e.t]);
      pressed = undefined;
    }
  }
  if (pressed !== undefined) moves.push([pressed, end]);
  // setpoints: while they move faster than 1 cm/s
  const r = log.ref;
  if (r?.t?.length > 1) {
    let from;
    for (let j = 1; j < r.t.length; j++) {
      const dt = r.t[j] - r.t[j - 1];
      const moving = dt > 0 && Math.hypot(r.x[j] - r.x[j - 1], r.y[j] - r.y[j - 1], r.z[j] - r.z[j - 1]) / dt > 0.01;
      if (moving && from === undefined) from = r.t[j - 1];
      if (!moving && from !== undefined) {
        moves.push([from, r.t[j]]);
        from = undefined;
      }
    }
    if (from !== undefined) moves.push([from, end]);
  }
  // the recorders: 'move' (the demo route's legs) until 'hold' (Flight Deck's hover, the demo's
  // pauses; 'drive' = keyboard driving on, holding until a key)
  let leg;
  for (const e of log.events) {
    if (e.kind === 'move' && leg === undefined) leg = e.t;
    if ((e.kind === 'hold' || e.kind === 'drive') && leg !== undefined) {
      moves.push([leg, e.t]);
      leg = undefined;
    }
  }
  if (leg !== undefined) moves.push([leg, end]);
  // Nothing says when it was asked to keep still: no measure, rather than a wrong one.
  const told = log.events.some((e) => ['keys', 'move', 'hold', 'drive'].includes(e.kind)) || r?.t?.length > 1;
  if (!told) return [];
  moves.sort((a, b) => a[0] - b[0]);
  const out = [];
  let t = start;
  for (const [a, b] of moves) {
    if (a > t) out.push([t, Math.min(a, end)]);
    t = Math.max(t, b + REVIEW.holdSettleS);
  }
  if (t < end) out.push([t, end]);
  return out.filter(([a, b]) => b - a >= REVIEW.holdMinS);
}

/** How still it held: the longest still stretch, its 95 % sideways radius and length. */
export function holdSteadiness(log, ph) {
  const p = log.pose;
  let best = null;
  for (const [a, b] of stillStretches(log, ph)) {
    const idx = [];
    for (let i = 0; i < p.t.length; i++) if (p.t[i] >= a && p.t[i] <= b) idx.push(i);
    if (idx.length < 5) continue;
    const mx = idx.reduce((s, i) => s + p.x[i], 0) / idx.length;
    const my = idx.reduce((s, i) => s + p.y[i], 0) / idx.length;
    const r95 = percentile(idx.map((i) => Math.hypot(p.x[i] - mx, p.y[i] - my)), 0.95);
    if (!best || b - a > best.seconds) best = { from: a, to: b, seconds: b - a, radius: r95 };
  }
  return best;
}

/** Sideways drift while climbing, in the drone's own directions at take-off. */
export function climbDrift(log, ph) {
  const p = log.pose;
  if (ph.takeoff === undefined) return null;
  const end = ph.flying ?? ph.takeoff + 3;
  const i0 = Math.max(0, indexAt(p.t, ph.takeoff - 1e-6)); // on the floor, just before the climb
  const i1 = Math.max(0, indexAt(p.t, end));
  if (i1 <= i0) return null;
  const dx = p.x[i1] - p.x[i0];
  const dy = p.y[i1] - p.y[i0];
  const yaw = finite(p.yaw?.[i0]) ? p.yaw[i0] : 0;
  const fwd = dx * Math.cos(yaw) + dy * Math.sin(yaw);
  const left = -dx * Math.sin(yaw) + dy * Math.cos(yaw);
  const side = Math.abs(fwd) >= Math.abs(left) ? (fwd >= 0 ? 'forward' : 'back') : (left >= 0 ? 'left' : 'right');
  return { distance: Math.hypot(dx, dy), forward: fwd, left, direction: side, seconds: end - ph.takeoff };
}

/** Vertical speed (m/s, positive = down) over the last moment before landing. */
export function touchdownSpeed(log, ph) {
  const p = log.pose;
  if (ph.landed === undefined) return NaN;
  // the moment it reaches the floor: the first sample after the last one 3 cm up
  let at = indexAt(p.t, ph.landed);
  for (let i = at; i > 0; i--) {
    if (p.z[i] - ph.ground > 0.03) {
      at = Math.min(p.t.length - 1, i + 1);
      break;
    }
  }
  const b = at;
  const a = Math.max(0, indexAt(p.t, p.t[b] - REVIEW.touchdownWindowS));
  const dt = p.t[b] - p.t[a];
  return dt > 0 ? (p.z[a] - p.z[b]) / dt : NaN;
}

/** Battery at the start, the end and its lowest (volts), or null. */
export function batteryUse(log) {
  const b = log.battery;
  if (!b?.v?.length) return null;
  const v = b.v.filter(finite);
  if (!v.length) return null;
  return { start: v[0], end: v[v.length - 1], min: Math.min(...v) };
}

/** Motor load in the air: each motor's average (%), the hardest-working one, time at the limit. */
export function motorLoad(log, ph) {
  const m = log.motors;
  if (!m?.t?.length || ph.takeoff === undefined) return null;
  const from = ph.flying ?? ph.takeoff;
  const to = ph.landing ?? ph.landed ?? Infinity;
  const keys = ['m1', 'm2', 'm3', 'm4'];
  const sums = [0, 0, 0, 0];
  let n = 0;
  let limit = 0;
  for (let i = 0; i < m.t.length; i++) {
    if (m.t[i] < from || m.t[i] > to) continue;
    const vals = keys.map((k) => m[k][i]);
    if (!vals.every(finite)) continue;
    vals.forEach((v, k) => { sums[k] += v; });
    if (vals.some((v) => v >= REVIEW.motorSaturation)) limit++;
    n++;
  }
  if (!n) return null;
  const avg = sums.map((s) => s / n);
  const mean = avg.reduce((a, b) => a + b, 0) / 4;
  const hardest = avg.indexOf(Math.max(...avg));
  return { average: avg, hardest: hardest + 1, imbalance: mean > 0 ? avg[hardest] / mean - 1 : 0, atLimit: limit / n };
}

/**
 * Flights flown together (a swarm): logs whose flights overlap in time, one per drone, in the
 * same setup. Each drone's log is recorded on its own (as2_helper.py records every Aerostack2
 * drone, whoever flies it), so this is how a swarm's logs find each other, Flight Deck's Take
 * off all and a script's alike.
 * @param {Array<{id, drone, setup, started, seconds}>} flights summaries; `started` local ISO
 *   time (to the second), `seconds` how long the log runs
 * @returns {string[][]} the ids of each group of two or more, sorted by drone name
 */
export function swarmGroups(flights, slackS = REVIEW.swarmSlackS) {
  const items = flights
    .map((f) => ({ f, t0: Date.parse(f.started) }))
    .filter((x) => Number.isFinite(x.t0) && x.f.drone)
    .map((x) => ({ ...x, t1: x.t0 + 1000 * ((finite(x.f.seconds) ? x.f.seconds : 0) + slackS) }))
    .sort((a, b) => a.t0 - b.t0 || String(a.f.drone).localeCompare(String(b.f.drone)));
  const groups = [];
  let open = null;
  for (const x of items) {
    // in the air at the same time, in one setup, and not the same drone twice (two flights of it in a row)
    if (open && x.t0 <= open.t1 && x.f.setup === open.setup && !open.drones.has(x.f.drone)) {
      open.members.push(x.f);
      open.drones.add(x.f.drone);
      open.t1 = Math.max(open.t1, x.t1);
    } else {
      open = { members: [x.f], drones: new Set([x.f.drone]), setup: x.f.setup, t1: x.t1 };
      groups.push(open);
    }
  }
  const byName = (a, b) => String(a.drone).localeCompare(String(b.drone), undefined, { numeric: true }) || String(a.id).localeCompare(String(b.id));
  return groups.filter((g) => g.members.length > 1).map((g) => g.members.sort(byName).map((f) => f.id));
}

export function fmtTime(s) {
  if (!finite(s)) return '–';
  const t = Math.max(0, Math.round(s));
  return `${Math.floor(t / 60)}:${String(t % 60).padStart(2, '0')}`;
}

const cm = (m) => `${Math.round(m * 100)} cm`;

/**
 * Everything the Review tab shows that is not a picture:
 * {phases, airborneS, distance, maxHeight, maxSpeed, maxSpeedAt, hold, climb, setpoint,
 *  touchdown, battery, motors, ending, findings: [{level: 'ok'|'warn'|'stop'|'info', text}]}
 */
export function analyseFlight(log) {
  checkLog(log);
  const p = log.pose;
  const ph = phases(log);
  const t0 = ph.takeoff ?? p.t[0];
  const t1 = ph.landed ?? p.t[p.t.length - 1];
  const inAir = (t) => t >= t0 && t <= t1;
  const sp = speeds(log);
  let maxSpeed = 0;
  let maxSpeedAt = -1;
  let maxHeight = 0;
  for (let i = 0; i < p.t.length; i++) {
    if (!inAir(p.t[i])) continue;
    if (finite(sp[i]) && sp[i] > maxSpeed) {
      maxSpeed = sp[i];
      maxSpeedAt = i;
    }
    maxHeight = Math.max(maxHeight, p.z[i] - ph.ground);
  }
  // Setpoint error only while holding still at a setpoint: Aerostack2's take-off and go-to
  // send their goal as the setpoint, not a path, so during a move the distance to it is only
  // how far there is still to go.
  const still = stillStretches(log, ph);
  const holding = (t) => still.some(([s0, s1]) => t >= s0 && t <= s1);
  const err = setpointErrors(log);
  const to = ph.landing ?? t1;
  let errSum = 0;
  let errN = 0;
  let errMax = 0;
  let errMaxAt = -1;
  for (let i = 0; i < p.t.length; i++) {
    if (!holding(p.t[i]) || !finite(err[i])) continue;
    errSum += err[i];
    errN++;
    if (err[i] > errMax) {
      errMax = err[i];
      errMaxAt = i;
    }
  }
  const setpoint = errN ? { mean: errSum / errN, max: errMax, maxAt: errMaxAt, samples: errN } : null;
  // without setpoints, the take-off height (Flight Deck's hover) gives a height error, while
  // holding still and never after R/F keys (they change the height on purpose)
  let heightError = null;
  const keys = log.events.some((e) => e.kind === 'keys');
  if (!setpoint && finite(log.target?.z) && !keys) {
    const e = [];
    for (let i = 0; i < p.t.length; i++) {
      if (holding(p.t[i]) && p.t[i] <= to) e.push(Math.abs(p.z[i] - ph.ground - log.target.z));
    }
    if (e.length) heightError = { mean: e.reduce((a, b) => a + b, 0) / e.length, max: Math.max(...e) };
  }
  const stop = firstEvent(log, 'stop');
  const ending = stop ? 'stop' : lastEvent(log, 'landed') ? 'landed' : 'unknown';
  const out = {
    phases: ph,
    airborneS: t1 - t0,
    distance: pathLength(log, t0, t1),
    maxHeight,
    maxSpeed,
    maxSpeedAt,
    hold: holdSteadiness(log, ph),
    climb: climbDrift(log, ph),
    setpoint,
    heightError,
    touchdown: ending === 'landed' ? touchdownSpeed(log, ph) : NaN,
    battery: batteryUse(log),
    motors: motorLoad(log, ph),
    ending,
    stopAt: stop?.t,
  };
  out.findings = findings(log, out);
  return out;
}

/** 3 to 5 one-line findings, the most important first. */
function findings(log, a) {
  const f = [];
  const estimate = log.source !== 'aerostack2'; // the drone's own estimate: drift does not show
  if (a.ending === 'stop') {
    const i = indexAt(log.pose.t, a.stopAt - 1e-6); // where it was when STOP was pressed
    const h = i >= 0 ? log.pose.z[i] - a.phases.ground : NaN;
    f.push({ level: 'stop', text: `STOP at ${fmtTime(a.stopAt)}${finite(h) && h > 0.05 ? `, ${cm(h)} up` : ''}: the motors were cut. Switch the drone off and on before the next flight.` });
  } else if (a.ending === 'unknown') {
    f.push({ level: 'warn', text: 'The log ends without a landing (link or recording lost).' });
  }
  if (a.climb && !estimate) {
    const c = a.climb;
    if (c.distance >= REVIEW.climbDriftWarn) {
      f.push({ level: 'warn', text: `Drifted ${cm(c.distance)} (mostly ${c.direction}) while climbing. A straight climb drifts a few cm; check the rigid body's axes (imu_optitrack_check.py).` });
    } else {
      f.push({ level: 'ok', text: `Climbed straight: ${cm(c.distance)} sideways over ${c.seconds.toFixed(1)} s.` });
    }
  }
  if (a.hold) {
    const h = a.hold;
    const what = estimate ? ' (its own estimate)' : '';
    f.push(h.radius > REVIEW.holdWarn
      ? { level: 'warn', text: `Wandered up to ${cm(h.radius)}${what} while holding still for ${Math.round(h.seconds)} s (95 % of the time).` }
      : { level: 'ok', text: `Held within ${cm(h.radius)}${what} for ${Math.round(h.seconds)} s (95 % of the time).` });
  }
  if (a.setpoint) {
    const s = a.setpoint;
    const at = fmtTime(log.pose.t[s.maxAt]);
    f.push(s.max > REVIEW.errorWarn
      ? { level: 'warn', text: `Holding, it sat up to ${cm(s.max)} from its setpoint (at ${at}); ${cm(s.mean)} on average.` }
      : { level: 'ok', text: `Held ${cm(s.mean)} from its setpoint on average (at most ${cm(s.max)}, at ${at}).` });
  } else if (a.heightError) {
    const h = a.heightError;
    f.push({ level: h.max > REVIEW.errorWarn ? 'warn' : 'ok', text: `Height ${cm(h.mean)} from the ${log.target.z.toFixed(1)} m target on average (at most ${cm(h.max)}).` });
  }
  if (finite(a.touchdown)) {
    f.push(a.touchdown > REVIEW.hardTouchdown
      ? { level: 'warn', text: `Hard landing: ${a.touchdown.toFixed(2)} m/s down at touchdown.` }
      : { level: 'ok', text: `Soft landing: ${a.touchdown.toFixed(2)} m/s down at touchdown.` });
  }
  if (a.motors) {
    const m = a.motors;
    if (m.atLimit > REVIEW.motorSaturationWarn) {
      f.push({ level: 'warn', text: `A motor was at full thrust ${Math.round(m.atLimit * 100)} % of the flight: no margin left to correct.` });
    } else if (m.imbalance > REVIEW.motorImbalanceWarn) {
      f.push({ level: 'warn', text: `Motor ${m.hardest} worked ${Math.round(m.imbalance * 100)} % harder than the average: check its propeller and motor, or the balance.` });
    }
  }
  if (a.battery && a.battery.end < REVIEW.batteryLow) {
    f.push({ level: 'warn', text: `Battery ended at ${a.battery.end.toFixed(2)} V: charge it before the next flight.` });
  }
  if (estimate) {
    f.push({ level: 'info', text: 'The path is the drone\'s own estimate: drift of the real drone does not show in it.' });
  }
  const rank = { stop: 0, warn: 1, ok: 2, info: 3 };
  return f.sort((x, y) => rank[x.level] - rank[y.level]).slice(0, 5);
}

/** The colour metric along the path: values per sample, its unit and label. */
export function pathMetric(log, which) {
  const ph = phases(log);
  if (which === 'height') return { values: log.pose.z.map((z) => z - ph.ground), unit: 'm', label: 'Height' };
  if (which === 'error') {
    // only where it held still at a setpoint (see analyseFlight); elsewhere grey
    const still = stillStretches(log, ph);
    const t = log.pose.t;
    const values = setpointErrors(log).map((e, i) => (still.some(([a, b]) => t[i] >= a && t[i] <= b) ? e : NaN));
    return { values, unit: 'm', label: 'Setpoint error, holding' };
  }
  return { values: speeds(log), unit: 'm/s', label: 'Speed' };
}
