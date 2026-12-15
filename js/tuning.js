// Controller tuning model: the PID cascade the Tuning tab shows, the bounds a
// student may set, and tune files (export / import). No DOM, no radio.
//
// Structure and loop rates are from crazyflie-firmware src/modules/src/controller:
// controller_pid.c runs position_controller_pid.c (position + velocity loops) at
// POSITION_RATE = 100 Hz and attitude_pid_controller.c (attitude + rate loops) at
// ATTITUDE_RATE = 500 Hz (stabilizer_types.h). Aerostack2's Crazyflie platform in
// speed mode sends sendVelocityWorldSetpoint(), so its commands enter at the
// velocity loop (as2_platform_crazyflie/src/crazyflie_platform.cpp).

const gains = (group, axes, names) => axes.map(([axis, prefix]) => ({
  axis,
  kp: `${group}.${prefix}${names[0]}`,
  ki: `${group}.${prefix}${names[1]}`,
  kd: `${group}.${prefix}${names[2]}`,
  kff: `${group}.${prefix}${names[3]}`,
}));

export const CASCADE = Object.freeze([
  {
    id: 'position', title: 'Position', rateHz: 100,
    input: 'Position error (m)', output: 'Velocity setpoint (m/s)',
    note: 'Used by position setpoints (cfclient, cflib, the high-level commander). Aerostack2\'s speed mode bypasses this loop.',
    axes: gains('posCtlPid', [['x', 'x'], ['y', 'y'], ['z', 'z']], ['Kp', 'Ki', 'Kd', 'Kff']),
    extras: [
      { name: 'posCtlPid.xVelMax', label: 'Max speed x', unit: 'm/s', min: 0.1, max: 2 },
      { name: 'posCtlPid.yVelMax', label: 'Max speed y', unit: 'm/s', min: 0.1, max: 2 },
      { name: 'posCtlPid.zVelMax', label: 'Max speed z', unit: 'm/s', min: 0.1, max: 2 },
    ],
  },
  {
    id: 'velocity', title: 'Velocity', rateHz: 100, entry: 'Aerostack2 speed commands enter here',
    input: 'Velocity error (m/s)', output: 'Roll and pitch angles (°), thrust',
    note: 'Aerostack2 flies the Crazyflie in speed mode, so this is the outermost loop on the drone during your missions.',
    axes: gains('velCtlPid', [['vx', 'vx'], ['vy', 'vy'], ['vz', 'vz']], ['Kp', 'Ki', 'Kd', 'KFF']),
    extras: [
      { name: 'posCtlPid.thrustBase', label: 'Hover thrust base', unit: '', rel: [0.75, 1.25], why: 'Thrust at zero velocity error. Too high and the drone jumps up on take-off.' },
      { name: 'posCtlPid.thrustMin', label: 'Minimum thrust', unit: '', rel: [0.75, 1.25] },
      { name: 'posCtlPid.rLimit', label: 'Roll limit', unit: '°', min: 5, max: 30 },
      { name: 'posCtlPid.pLimit', label: 'Pitch limit', unit: '°', min: 5, max: 30 },
    ],
  },
  {
    id: 'attitude', title: 'Attitude', rateHz: 500,
    input: 'Angle error (°)', output: 'Angular-rate setpoint (°/s)',
    note: 'Turns an angle error into a rate command. Roll and pitch are usually tuned together: the drone is symmetric.',
    axes: gains('pid_attitude', [['roll', 'roll_'], ['pitch', 'pitch_'], ['yaw', 'yaw_']], ['kp', 'ki', 'kd', 'kff']),
    extras: [
      { name: 'pid_attitude.yawMaxDelta', label: 'Yaw max delta', unit: '°', min: 0, max: 90 },
      { name: 'pid_attitude.attFiltEn', label: 'Angle low-pass filter', unit: '', toggle: true },
      { name: 'pid_attitude.attFiltCut', label: 'Angle filter cut-off', unit: 'Hz', min: 1, max: 100 },
    ],
  },
  {
    id: 'rate', title: 'Rate', rateHz: 500,
    input: 'Angular-rate error (°/s)', output: 'Motor commands, mixed into M1–M4',
    note: 'The innermost loop. Too much P or D here shows up as fast oscillation and hot motors.',
    axes: gains('pid_rate', [['roll', 'roll_'], ['pitch', 'pitch_'], ['yaw', 'yaw_']], ['kp', 'ki', 'kd', 'kff']),
    extras: [
      { name: 'pid_rate.rateFiltEn', label: 'Rate low-pass filter', unit: '', toggle: true },
      { name: 'pid_rate.omxFiltCut', label: 'Roll-rate filter cut-off', unit: 'Hz', min: 1, max: 250 },
      { name: 'pid_rate.omyFiltCut', label: 'Pitch-rate filter cut-off', unit: 'Hz', min: 1, max: 250 },
      { name: 'pid_rate.omzFiltCut', label: 'Yaw-rate filter cut-off', unit: 'Hz', min: 1, max: 250 },
    ],
  },
]);

export const GAIN_KEYS = ['kp', 'ki', 'kd', 'kff'];
export const GAIN_LABEL = { kp: 'P', ki: 'I', kd: 'D', kff: 'FF' };

/** Every parameter name the Tuning tab can show. */
export function tunedNames() {
  const names = [];
  for (const stage of CASCADE) {
    for (const ax of stage.axes) for (const k of GAIN_KEYS) names.push(ax[k]);
    for (const x of stage.extras) names.push(x.name);
  }
  return names;
}

/** The stage, axis and gain (or extra) a tuned parameter belongs to. */
export function describe(name) {
  for (const stage of CASCADE) {
    for (const ax of stage.axes) {
      for (const k of GAIN_KEYS) if (ax[k] === name) return { stage, axis: ax, gain: k };
    }
    const extra = stage.extras.find((x) => x.name === name);
    if (extra) return { stage, extra };
  }
  return null;
}

/**
 * Allowed range for a tuned parameter.
 * Gains: 0 to 3x the firmware default. A gain whose default is 0 (e.g. most
 * D and FF terms) gets 0 to 1x the same axis's P default instead: no firmware
 * platform default sets a D or FF term above 0.6x its P (platform_defaults_*.h),
 * so this leaves room to experiment without allowing a typo like 250 for 2.5.
 * @param {string} name
 * @param {(name:string)=>number|undefined} ref reference value per parameter
 *        (the firmware default, or the value read at connect if the firmware
 *        cannot report defaults)
 */
export function bounds(name, ref) {
  const d = describe(name);
  if (!d) return null;
  const r = ref(name);
  if (d.extra) {
    const x = d.extra;
    if (x.toggle) return { min: 0, max: 1, step: 1, toggle: true };
    if (x.rel) {
      if (!Number.isFinite(r) || r <= 0) return null;
      return { min: Math.round(r * x.rel[0]), max: Math.round(r * x.rel[1]), step: 100 };
    }
    return { min: x.min, max: x.max, step: niceStep(x.max - x.min) };
  }
  if (Number.isFinite(r) && r > 0) return { min: 0, max: 3 * r, step: niceStep(3 * r) };
  const kp = ref(d.axis.kp);
  if (Number.isFinite(kp) && kp > 0) return { min: 0, max: kp, step: niceStep(kp) };
  return null;
}

function niceStep(span) {
  const raw = span / 200;
  const pow = 10 ** Math.floor(Math.log10(raw));
  const n = raw / pow;
  return (n < 2 ? 1 : n < 5 ? 2 : 5) * pow;
}

/** Equal within float32 precision (values come back from the drone as float32). */
export function sameValue(a, b) {
  if (a === b) return true;
  if (!Number.isFinite(a) || !Number.isFinite(b)) return false;
  return Math.abs(a - b) <= 1e-6 * Math.max(1, Math.abs(a), Math.abs(b));
}

// ---------------------------------------------------------------- tune files

export const TUNE_FORMAT = 'flightdeck-tune/1';

export function exportTune(values, meta) {
  return JSON.stringify({
    format: TUNE_FORMAT,
    created: new Date().toISOString(),
    drone: { deviceType: meta.deviceType ?? null, firmware: meta.firmware ?? null },
    params: Object.fromEntries(values),
  }, null, 2);
}

/**
 * Parse a tune file. Returns {params: [[name, value]], problems: [string]}.
 * Unknown keys, non-numbers and parameters outside the tuning set are reported,
 * not applied; the caller still checks bounds and the safety policy.
 */
export function parseTune(text) {
  let doc;
  try {
    doc = JSON.parse(text);
  } catch (e) {
    return { params: [], problems: [`Not a JSON file (${e.message})`] };
  }
  if (!doc || doc.format !== TUNE_FORMAT || typeof doc.params !== 'object' || doc.params === null) {
    return { params: [], problems: [`Not a Flight Deck tune file (expected "format": "${TUNE_FORMAT}")`] };
  }
  const known = new Set(tunedNames());
  const params = [];
  const problems = [];
  for (const [name, value] of Object.entries(doc.params)) {
    if (!known.has(name)) problems.push(`${name}: not a tuning parameter, skipped`);
    else if (typeof value !== 'number' || !Number.isFinite(value)) problems.push(`${name}: not a number, skipped`);
    else params.push([name, value]);
  }
  return { params, problems, drone: doc.drone ?? {} };
}
