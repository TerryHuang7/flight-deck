// Safety policy: what this page may send to a Crazyflie.
//
// The page is a ground tool that can also take off, hover, be driven slowly by the
// keyboard near the take-off point, and land, with an emergency stop. Two independent layers
// enforce what leaves the page:
//
//  1. assertPacketAllowed() checks every outgoing CRTP packet (Crazyflie.send is
//     the only way out). Table-of-contents queries, parameter and log commands,
//     the platform's version queries and memory READS (the decks' identity chips
//     and the deck memory) pass; memory writes never do. Of the flight packets,
//     only these:
//       - emergency stop and disarm, at any time: they can only stop the motors;
//       - the stop setpoint (zero thrust), at any time;
//       - arm, and hover setpoints with no horizontal or yaw motion and a height
//         of 0 to MAX_HOVER_Z_M, and only while a flight started by Take off is
//         open (FlightControl opens it after its checks pass);
//       - hover setpoints that move, only while it hovers (flight.drive) and within
//         DRIVE_LIMITS. The 1 m fence needs the position, so FlightControl holds that.
//     The old commander port, the high-level commander, every other localization
//     packet (external pose, the emergency-stop watchdog), memory, supervisor and
//     other platform commands are refused.
//  2. paramWriteRule() decides whether one parameter may be written. LOCKED
//     parameters can never be written from this page, in any mode; the reasons
//     below cite the firmware source (bitcraze/crazyflie-firmware).
//
// Writes are volatile: the page never stores parameters in the drone's EEPROM, so
// switching the drone off restores everything.

import {
  Port, LOC_GENERIC_CHANNEL, LOC_EMERGENCY_STOP, PLATFORM_COMMAND_CHANNEL, PLATFORM_ARM_SYSTEM,
  GENERIC_SETPOINT_CHANNEL, SetpointType, decodeHoverSetpoint, MemChannel, MemCmd, MEM_READ_MAX,
} from './crtp.js';

/** Highest hover setpoint the page may send, m. Take off offers 0.5 to 1.0 m. */
export const MAX_HOVER_Z_M = 1.0;

/** Keyboard driving: the most a setpoint may ask for (mission_autofly.py DRIVE_*, dev/usb_bridge.py). */
export const DRIVE_LIMITS = Object.freeze({ speed: 0.3, yawDps: 45, minZ: 0.3 });
const EPS = 1e-3; // float32 rounding

export class SafetyError extends Error {
  constructor(message) {
    super(message);
    this.name = 'SafetyError';
  }
}

// Parameter port channels and the misc-channel commands that may be sent.
const PARAM_CH = Object.freeze({ TOC: 0, READ: 1, WRITE: 2, MISC: 3 });
const MISC_ALLOWED = new Set([
  6, // MISC_GET_DEFAULT_VALUE: read the firmware default of a parameter
  8, // MISC_GET_DEFAULT_VALUE_V2 (CRTP protocol 11+)
]);
// Log port: TOC (0) and block settings (1: create, append, start, stop, delete, reset).
const LOG_CH_ALLOWED = new Set([0, 1]);
// Platform port: channel 1 = version queries. Channel 0 carries the arming request
// (allowed above, see assertPacketAllowed), crash recovery and the continuous-wave
// radio test (refused); channel 2 is the app channel (refused).
const PLATFORM_CH_VERSION = 1;

/**
 * Throw a SafetyError unless this outgoing packet is one the page may send.
 * @param {number} port CRTP port
 * @param {number} channel CRTP channel
 * @param {ArrayLike<number>} payload bytes after the header
 * @param {{flight?:boolean, drive?:boolean}} [ctx] flight: a flight started by Take off is open;
 *   drive: it is hovering, so the keys may move it
 */
export function assertPacketAllowed(port, channel, payload, { flight = false, drive = false } = {}) {
  if (port === Port.LOGGING && LOG_CH_ALLOWED.has(channel)) return;
  if (port === Port.PLATFORM && channel === PLATFORM_CH_VERSION) return;
  if (port === Port.PARAM) {
    if (channel === PARAM_CH.TOC || channel === PARAM_CH.READ || channel === PARAM_CH.WRITE) return;
    if (channel === PARAM_CH.MISC && MISC_ALLOWED.has(payload[0])) return;
    throw new SafetyError(
      `Refused parameter command ${payload[0]} on channel ${channel}: this page does not write by name or to EEPROM.`,
    );
  }
  // Memory: the list of memories, their details, and reads of at most MEM_READ_MAX
  // bytes. Never a write: the I2C EEPROM holds the radio settings.
  if (port === Port.MEM) {
    if (channel === MemChannel.INFO && payload.length <= 2 && (payload[0] === MemCmd.NBR || payload[0] === MemCmd.DETAILS)) return;
    if (channel === MemChannel.READ && payload.length === 6 && payload[5] >= 1 && payload[5] <= MEM_READ_MAX) return;
    throw new SafetyError(`Refused memory command on channel ${channel}: this page only reads memories.`);
  }
  // Emergency stop: always. It can only cut the motors.
  if (port === Port.LOCALIZATION && channel === LOC_GENERIC_CHANNEL && payload.length === 1 && payload[0] === LOC_EMERGENCY_STOP) return;
  if (port === Port.PLATFORM && channel === PLATFORM_COMMAND_CHANNEL && payload.length === 2 && payload[0] === PLATFORM_ARM_SYSTEM) {
    if (payload[1] === 0) return; // disarm: always
    if (payload[1] === 1 && flight) return;
    throw new SafetyError('Refused to arm: only Take off arms the drone, after its checks pass.');
  }
  if (port === Port.COMMANDER_GENERIC && channel === GENERIC_SETPOINT_CHANNEL) {
    if (payload.length === 1 && payload[0] === SetpointType.STOP) return; // zero thrust: always
    const hover = decodeHoverSetpoint(payload);
    if (hover) {
      if (!flight) throw new SafetyError('Refused a hover setpoint: no flight was started with Take off.');
      if (hover.vx !== 0 || hover.vy !== 0 || hover.yawrate !== 0) {
        if (!drive) throw new SafetyError('Refused a hover setpoint that moves: the keys only count while it hovers.');
        if (!(Math.hypot(hover.vx, hover.vy) <= DRIVE_LIMITS.speed + EPS && Math.abs(hover.yawrate) <= DRIVE_LIMITS.yawDps + EPS
          && hover.z >= DRIVE_LIMITS.minZ - EPS)) {
          throw new SafetyError('Refused a hover setpoint that moves too fast, turns too fast or is too low.');
        }
      }
      if (!(hover.z >= 0 && hover.z <= MAX_HOVER_Z_M)) {
        throw new SafetyError(`Refused a hover height of ${hover.z} m: the page flies between 0 and ${MAX_HOVER_Z_M} m.`);
      }
      return;
    }
  }
  throw new SafetyError(`Refused to send on CRTP port ${port} channel ${channel}: not a packet this page sends.`);
}

// Parameters that are never written from this page. Matched against "group.name".
export const LOCKED = Object.freeze([
  { re: /^motorPowerSet\./, why: 'Overrides the controller and drives the motors directly (drivers/src/motors.c).' },
  { re: /^health\./, why: 'Starts the propeller or battery test, which spins the motors, or sets their power (modules/src/health.c).' },
  { re: /^powerDist\./, why: 'Motor power while armed and idle (modules/src/power_distribution_quadrotor.c).' },
  { re: /^supervisor\./, why: 'Safety supervisor: tumble and crash detection, arming timeouts (modules/src/supervisor.c).' },
  { re: /^stabilizer\.stop$/, why: 'Emergency-stop latch of the supervisor (modules/src/supervisor.c).' },
  { re: /^pm\./, why: 'Battery low and critical voltage limits that protect the battery (hal/src/pm_stm32f4.c).' },
  { re: /^(BigQuadTest|servo|flapper|deckTest|radiotest|imu_tests|memTst|amarkUartTest|loadcell)\./, why: 'Hardware test or actuator driver: can move outputs or disturb the radio.' },
  { re: /^(cppm|syslink|usec|crtpsrv|system|cpu|firmware|deck)\./, why: 'System internals: not something to change from a web page.' },
]);

// Harmless settings the deck tests change, open to everyone (never in flight: the
// session refuses writes then). Each one says why it is harmless.
export const HARMLESS = Object.freeze([
  { re: /^kalman\.resetEstimation$/, why: 'Restarts the position estimate from zero, as flow_test.py and cflib MotionCommander do before a flight.' },
  { re: /^ring\.effect$/, why: 'Which pattern the LED ring shows (the LED test runs effect 8, then puts the old one back).' },
  { re: /^led\.bitmask$/, why: 'Overrides the onboard LEDs: Identify blinks them for a few seconds, then puts the old value back (drivers/src/led.c).' },
]);

// The parameters a student may tune: controller gains. Everything else needs
// instructor mode, and LOCKED stays locked even then. (stabilizer.controller and
// .estimator are deliberately not here: Aerostack2's Crazyflie platform writes
// both when it connects, so a change made here would silently not apply.)
export const TUNABLE = [
  /^pid_rate\./, /^pid_attitude\./, /^velCtlPid\./, /^posCtlPid\./,
  /^ctrlMel\./, /^ctrlINDI\./, /^ctrlLee\./, /^ctrlAtt\./, /^posCtrlIndi\./,
];

/**
 * May `fullName` be written? Returns {ok, why}. `why` explains a refusal in a
 * sentence a student can act on.
 * @param {{fullName:string, readOnly:boolean}} el param TOC element
 * @param {{instructor?:boolean}} mode
 */
export function paramWriteRule(el, { instructor = false } = {}) {
  if (!el) return { ok: false, why: 'Not in this firmware.' };
  if (el.readOnly) return { ok: false, why: 'Read-only in the firmware.' };
  const locked = LOCKED.find((l) => l.re.test(el.fullName));
  if (locked) return { ok: false, locked: true, why: `Locked: ${locked.why}` };
  if (TUNABLE.some((re) => re.test(el.fullName))) return { ok: true, why: '' };
  if (HARMLESS.some((h) => h.re.test(el.fullName))) return { ok: true, why: '' };
  if (instructor) return { ok: true, why: '' };
  return { ok: false, why: 'Only controller gains are editable by default. Turn on instructor mode to edit other parameters.' };
}

/**
 * Reject a value outside the C type's range before it reaches the drone, where
 * it would silently wrap (e.g. 300 written to a uint8_t becomes 44).
 */
export function checkValueForType(ctype, value) {
  if (typeof value !== 'number' || !Number.isFinite(value)) throw new SafetyError('Value must be a finite number.');
  const ranges = {
    uint8_t: [0, 255], int8_t: [-128, 127],
    uint16_t: [0, 65535], int16_t: [-32768, 32767],
    uint32_t: [0, 4294967295], int32_t: [-2147483648, 2147483647],
  };
  if (ctype in ranges) {
    const [lo, hi] = ranges[ctype];
    if (!Number.isInteger(value)) throw new SafetyError(`${ctype} needs a whole number.`);
    if (value < lo || value > hi) throw new SafetyError(`${ctype} must be between ${lo} and ${hi}.`);
  } else if (ctype === 'float' && Math.abs(value) > 3.4e38) {
    throw new SafetyError('Value is outside the float range.');
  } else if (!['float', 'double', 'FP16'].includes(ctype)) {
    throw new SafetyError(`Writing ${ctype} parameters is not supported.`);
  }
}
