// CRTP (Crazy RealTime Protocol) primitives shared by every layer.
//
// Source of truth for every constant in this file: cflib 0.1.34
// (cflib/crtp/crtpstack.py, cflib/crazyflie/log.py, cflib/crazyflie/param.py).
// Byte-exact agreement with cflib matters because the firmware is the same for
// both clients: any deviation here shows up as silently ignored packets, not errors.

/** CRTP port numbers (cflib CRTPPort). The 4-bit port routes a packet to a firmware subsystem. */
export const Port = Object.freeze({
  CONSOLE: 0x00,
  PARAM: 0x02,
  COMMANDER: 0x03,
  MEM: 0x04,
  LOGGING: 0x05,
  LOCALIZATION: 0x06,
  COMMANDER_GENERIC: 0x07,
  SETPOINT_HL: 0x08,
  SUPERVISOR: 0x09,
  PLATFORM: 0x0D,
  LINKCTRL: 0x0F,
});

/**
 * One radio packet is at most 32 bytes: 1 header byte + up to 31 bytes, of which
 * cflib allows 30 for CRTP payload (CRTPPacket.MAX_DATA_SIZE).
 */
export const MAX_PAYLOAD = 30;

/** Parameter port channels (cflib param.py; firmware modules/interface/param.h). */
export const ParamChannel = Object.freeze({ TOC: 0, READ: 1, WRITE: 2, MISC: 3 });

/** Parameter misc-channel commands (firmware param.h MISC_*). */
export const ParamMisc = Object.freeze({
  VALUE_UPDATED: 1, // drone -> host: the firmware changed a parameter itself
  GET_DEFAULT_VALUE: 6, // reply [6, id u16, value]; ambiguous for a u8 default of 2
  GET_DEFAULT_VALUE_V2: 8, // CRTP protocol 11+: reply [8, id u16, status, value]
});

/** Console port channel carrying plain text (firmware console.c CONSOLE_CHANNEL_LOCAL). */
export const CONSOLE_CHANNEL_TEXT = 0;

/**
 * Header byte: [port:4][link:2][channel:2].
 * cflib sets both link bits to 1 ("needed for legacy support of the bootloader");
 * when safelink is active the radio layer overwrites them with sequence bits.
 */
export function makeHeader(port, channel) {
  return ((port & 0x0f) << 4) | (0x3 << 2) | (channel & 0x03);
}

export function parseHeader(header) {
  return { port: (header & 0xf0) >> 4, channel: header & 0x03 };
}

/** Build the raw bytes of a CRTP packet (header + payload) as sent over the radio. */
export function encodePacket(port, channel, payload = []) {
  if (payload.length > MAX_PAYLOAD) {
    throw new Error(`CRTP payload of ${payload.length} bytes exceeds ${MAX_PAYLOAD}`);
  }
  const out = new Uint8Array(1 + payload.length);
  out[0] = makeHeader(port, channel);
  out.set(payload, 1);
  return out;
}

/** Split raw downlink bytes into { port, channel, data }. */
export function decodePacket(bytes) {
  const { port, channel } = parseHeader(bytes[0]);
  return { port, channel, header: bytes[0], data: bytes.subarray(1) };
}

/**
 * The link-layer "null" packet (port 15, channel 3). The host sends it to poll for
 * downlink data, because the Crazyflie can only talk inside radio ACK payloads.
 */
export function isNullPacket(header) {
  return (header & 0xf3) === 0xf3;
}

// ---------------------------------------------------------------------------
// Variable types. Log and param TOCs use DIFFERENT numeric codes for the same
// C types, so they are kept as two tables (cflib LogTocElement.types and
// ParamTocElement.types).

/** Log TOC type codes -> C type (cflib log.py). */
export const LOG_TYPES = Object.freeze({
  0x01: 'uint8_t',
  0x02: 'uint16_t',
  0x03: 'uint32_t',
  0x04: 'int8_t',
  0x05: 'int16_t',
  0x06: 'int32_t',
  0x07: 'float',
  0x08: 'FP16',
});

/** Param TOC type codes (low nibble of the metadata byte) -> C type (cflib param.py). */
export const PARAM_TYPES = Object.freeze({
  0x08: 'uint8_t',
  0x09: 'uint16_t',
  0x0a: 'uint32_t',
  0x0b: 'uint64_t',
  0x00: 'int8_t',
  0x01: 'int16_t',
  0x02: 'int32_t',
  0x03: 'int64_t',
  0x05: 'FP16',
  0x06: 'float',
  0x07: 'double',
});

/** Param metadata flag bits (cflib param.py): 0x10 extended type info present, 0x40 read-only. */
export const PARAM_FLAG_EXTENDED = 0x10;
export const PARAM_FLAG_READ_ONLY = 0x40;

export const TYPE_SIZE = Object.freeze({
  uint8_t: 1, int8_t: 1,
  uint16_t: 2, int16_t: 2, FP16: 2,
  uint32_t: 4, int32_t: 4, float: 4,
  uint64_t: 8, int64_t: 8, double: 8,
});

/** IEEE-754 half precision -> JS number (the firmware's FP16 log/param type). */
export function halfToFloat(h) {
  const sign = h & 0x8000 ? -1 : 1;
  const exp = (h >> 10) & 0x1f;
  const frac = h & 0x3ff;
  if (exp === 0) return sign * 2 ** -14 * (frac / 1024);
  if (exp === 31) return frac ? NaN : sign * Infinity;
  return sign * 2 ** (exp - 15) * (1 + frac / 1024);
}

/** Decode one little-endian value of `ctype` at `offset`. All CRTP values are little-endian. */
export function readValue(bytes, offset, ctype) {
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  switch (ctype) {
    case 'uint8_t': return dv.getUint8(offset);
    case 'int8_t': return dv.getInt8(offset);
    case 'uint16_t': return dv.getUint16(offset, true);
    case 'int16_t': return dv.getInt16(offset, true);
    case 'uint32_t': return dv.getUint32(offset, true);
    case 'int32_t': return dv.getInt32(offset, true);
    case 'float': return dv.getFloat32(offset, true);
    case 'double': return dv.getFloat64(offset, true);
    case 'FP16': return halfToFloat(dv.getUint16(offset, true));
    // 64-bit integers exceed Number's exact range in general; params of this
    // type are counters/IDs, so a lossy Number is acceptable for display.
    case 'uint64_t': return Number(dv.getBigUint64(offset, true));
    case 'int64_t': return Number(dv.getBigInt64(offset, true));
    default: throw new Error(`Unknown C type ${ctype}`);
  }
}

/** JS number -> IEEE-754 half precision bits (round to nearest even). */
export function floatToHalf(value) {
  const f32 = new Float32Array(1);
  const u32 = new Uint32Array(f32.buffer);
  f32[0] = value;
  const x = u32[0];
  const sign = (x >>> 16) & 0x8000;
  const exp = (x >>> 23) & 0xff;
  let mant = x & 0x7fffff;
  if (exp === 0xff) return sign | 0x7c00 | (mant ? 0x200 : 0); // Inf / NaN
  let e = exp - 127 + 15;
  if (e >= 0x1f) return sign | 0x7c00; // overflow -> Inf
  if (e <= 0) {
    if (e < -10) return sign; // underflow -> 0
    mant |= 0x800000;
    const shift = 14 - e;
    let half = mant >> shift;
    const rem = mant & ((1 << shift) - 1);
    const mid = 1 << (shift - 1);
    if (rem > mid || (rem === mid && (half & 1))) half += 1;
    return sign | half;
  }
  let half = (e << 10) | (mant >> 13);
  const rem = mant & 0x1fff;
  if (rem > 0x1000 || (rem === 0x1000 && (half & 1))) half += 1;
  return sign | half;
}

/** Encode `value` as little-endian `ctype` (parameter writes and the simulator). */
export function writeValue(ctype, value) {
  const buf = new Uint8Array(TYPE_SIZE[ctype]);
  const dv = new DataView(buf.buffer);
  switch (ctype) {
    case 'uint8_t': dv.setUint8(0, value); break;
    case 'int8_t': dv.setInt8(0, value); break;
    case 'uint16_t': dv.setUint16(0, value, true); break;
    case 'int16_t': dv.setInt16(0, value, true); break;
    case 'uint32_t': dv.setUint32(0, value, true); break;
    case 'int32_t': dv.setInt32(0, value, true); break;
    case 'float': dv.setFloat32(0, value, true); break;
    case 'double': dv.setFloat64(0, value, true); break;
    case 'uint64_t': dv.setBigUint64(0, BigInt(value), true); break;
    case 'int64_t': dv.setBigInt64(0, BigInt(value), true); break;
    case 'FP16': dv.setUint16(0, floatToHalf(value), true); break;
    default: throw new Error(`Unknown C type ${ctype}`);
  }
  return buf;
}

export function readU16(bytes, offset) {
  return bytes[offset] | (bytes[offset + 1] << 8);
}

export function readU32(bytes, offset) {
  return (bytes[offset] | (bytes[offset + 1] << 8) | (bytes[offset + 2] << 16) | (bytes[offset + 3] << 24)) >>> 0;
}

/** Bytes -> string, stopping at the first NUL. The firmware sends plain ASCII. */
export function bytesToString(bytes) {
  let s = '';
  for (const b of bytes) {
    if (b === 0) break;
    s += String.fromCharCode(b);
  }
  return s;
}

/**
 * Parse a TOC v2 item payload as it follows the command byte:
 * [id u16 LE][type/metadata u8][group\0][name\0] (Bitcraze crtp_log / crtp_parameters docs).
 */
export function parseTocItem(payload) {
  const id = readU16(payload, 0);
  const meta = payload[2];
  const names = [];
  let cur = '';
  for (let i = 3; i < payload.length; i++) {
    if (payload[i] === 0) {
      names.push(cur);
      cur = '';
    } else {
      cur += String.fromCharCode(payload[i]);
    }
  }
  return { id, meta, group: names[0] ?? '', name: names[1] ?? '' };
}

/**
 * Parse a radio URI as used by cfclient/cflib/Aerostack2:
 *   radio://<dongle>/<channel>/<250K|1M|2M>[/<address hex>]
 * Defaults follow cflib radiodriver.parse_uri: 2M, address E7E7E7E7E7.
 */
export function parseRadioUri(uri) {
  const m = /^radio:\/\/(\d+)\/(\d+)(?:\/(250K|1M|2M))?(?:\/([0-9A-Fa-f]{10}))?\/?$/.exec(uri.trim());
  if (!m) {
    throw new Error('Expected radio://0/<channel>/<250K|1M|2M>[/<10-hex-digit address>]');
  }
  const channel = Number(m[2]);
  if (channel < 0 || channel > 125) throw new Error('Radio channel must be 0-125');
  const datarate = m[3] ?? '2M';
  const addrHex = (m[4] ?? 'E7E7E7E7E7').toUpperCase();
  const address = [];
  for (let i = 0; i < 10; i += 2) address.push(parseInt(addrHex.slice(i, i + 2), 16));
  return { dongle: Number(m[1]), channel, datarate, address, addressHex: addrHex };
}

// --------------------------------------------------------------------------- flight
// The only packets that make a drone fly or stop, byte-exact with cflib 0.1.31
// (localization.py, commander.py, platformservice.py) and firmware 2024.10.2.

/** Localization port, generic channel: emergency stop (firmware crtp_localization_service.c). */
export const LOC_GENERIC_CHANNEL = 1;
/**
 * Latches the supervisor's emergency stop: motors off at once, then the state
 * "Locked" until the drone is restarted (supervisor_state_machine.c). Type 4, the
 * emergency-stop *watchdog*, is deliberately not offered: once the drone has seen
 * one it locks itself 1 s after the last one, until reboot (supervisor.c
 * checkEmergencyStopWatchdog), so even a normal disconnect would lock it.
 */
export const LOC_EMERGENCY_STOP = 3;

/** Platform port channel 0 commands (firmware platformservice.c platformCommandProcess). */
export const PLATFORM_COMMAND_CHANNEL = 0;
/** [1, 1] arm, [1, 0] disarm. Reply [1, success]. Arming is accepted only when the supervisor can arm. */
export const PLATFORM_ARM_SYSTEM = 1;

/** Generic commander (port 7) channel 0 setpoint types (firmware crtp_commander_generic.c). */
export const GENERIC_SETPOINT_CHANNEL = 0;
export const SetpointType = Object.freeze({ STOP: 0, HOVER: 5 });
/** Hover setpoint payload: type byte + vx, vy (m/s, body), yaw rate (deg/s), height (m), float32 LE. */
export const HOVER_PAYLOAD_BYTES = 17;

/** cflib Commander.send_hover_setpoint(vx, vy, yawrate, zdistance). */
export function hoverSetpoint(z, { vx = 0, vy = 0, yawrate = 0 } = {}) {
  const out = new Uint8Array(HOVER_PAYLOAD_BYTES);
  const dv = new DataView(out.buffer);
  out[0] = SetpointType.HOVER;
  [vx, vy, yawrate, z].forEach((v, i) => dv.setFloat32(1 + 4 * i, v, true));
  return out;
}

/** Inverse of hoverSetpoint, or null if the payload is not a hover setpoint. */
export function decodeHoverSetpoint(payload) {
  if (payload.length !== HOVER_PAYLOAD_BYTES || payload[0] !== SetpointType.HOVER) return null;
  const bytes = Uint8Array.from(payload);
  const dv = new DataView(bytes.buffer);
  const [vx, vy, yawrate, z] = [0, 1, 2, 3].map((i) => dv.getFloat32(1 + 4 * i, true));
  return { vx, vy, yawrate, z };
}

// --------------------------------------------------------------------------- memory
// Memory port (4): read-only use. Firmware crtp_mem.c (identical in 2024.10.2 and
// 2026.08) and cflib mem/__init__.py.
export const MemChannel = Object.freeze({ INFO: 0, READ: 1, WRITE: 2 });
export const MemCmd = Object.freeze({ NBR: 1, DETAILS: 2 });
/** Memory types (firmware mem.h). */
export const MemType = Object.freeze({ EEPROM: 0x00, OW: 0x01, DECK_MEM: 0x19 });
/** Bytes per read request (cflib _ReadRequest.MAX_DATA_LENGTH; firmware MEM_MAX_LEN 30 minus 6 header bytes). */
export const MEM_READ_MAX = 24;

let crcTable = null;
/** CRC-32 (IEEE 802.3), as the firmware's crc32CalculateBuffer and Python's zlib.crc32. */
export function crc32(bytes) {
  if (!crcTable) {
    crcTable = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
      let c = n;
      for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
      crcTable[n] = c >>> 0;
    }
  }
  let crc = 0xffffffff;
  for (const b of bytes) crc = crcTable[(crc ^ b) & 0xff] ^ (crc >>> 8);
  return (crc ^ 0xffffffff) >>> 0;
}
