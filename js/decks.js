// What is physically on the drone's deck connectors, and whether it started.
//
// Every Crazyflie 2.x deck carries a small 1-wire memory with its identity. The
// firmware reads them at power-up to choose the deck drivers (docs/functional-areas/
// deck_memory_format.md in crazyflie-firmware). The format, unchanged from
// 2024.10.2 to 2026.08:
//   0xEB | UsedPins u32 | VID | PID | CRC32[0] of the 7 bytes before
//   version (0) | length | key/value elements | CRC32[0] of version, length, elements
// Elements: 1 = board name ("bcFlow2"), 2 = revision, 3 = driver data.
// UsedPins: for each expansion-port pin, bit i = the deck drives it low, bit 16+i =
// drives it high (push-pull drives both, I2C only low). Many decks leave it at 0.
//
// Decks with their own processors (the AI deck) also report through the "deck
// memory" (deck_memory.c, version 3): per processor, whether its firmware started
// and whether it is stuck in its bootloader.

import { MemType } from './crtp.js';
import { crc32 } from './crtp.js';

/** Bitcraze deck product ids (VID 0xBC), from the deck drivers of firmware 2024.10.2 and 2026.08. */
export const DECK_PIDS = Object.freeze({
  0x01: 'bcLedRing', 0x04: 'bcBuzzer', 0x05: 'bcBigQuad', 0x06: 'bcLoco', 0x07: 'bcGTGPS', 0x08: 'bcUSD',
  0x09: 'bcZRanger', // the Flapper deck shares this id: its board name decides
  0x0a: 'bcFlow', 0x0b: 'bcOA', 0x0c: 'bcMultiranger', 0x0e: 'bcZRanger2', 0x0f: 'bcFlow2',
  0x10: 'bcLighthouse4', 0x11: 'bcActiveM', 0x12: 'bcAI',
  0x13: 'bcColorLedBot', 0x14: 'bcColorLedTop', 0x15: 'bcCam', // firmware 2025 and later
});

/** Expansion-port pins in UsedPins bit order. */
export const DECK_PINS = Object.freeze([
  'RX1 (PC11)', 'TX1 (PC10)', 'SDA (PB7)', 'SCL (PB6)', 'IO1 (PB8)', 'IO2 (PB5)', 'IO3 (PB4)', 'IO4 (PC12)',
  'TX2 (PA2)', 'RX2 (PA3)', 'SCK (PA5)', 'MISO (PA6)', 'MOSI (PA7)', 'P0.11', 'P0.12', 'P0.08',
]);

/** Bytes of a deck's 1-wire memory worth reading (header + key/value area). */
export const DECK_OW_BYTES = 112;
// Deck memory info section: version byte, then per deck two 32-byte blocks.
const DM_INFO = 0x20;
const DM_DECKS = 4;
const DM_FLAGS = Object.freeze({ valid: 1, started: 2, upgradeRequired: 32, bootloader: 64 });

const ascii = (bytes) => String.fromCharCode(...bytes);

/** A deck's 1-wire memory: {ok, problem?, vid, pid, usedPins, name, revision}. */
export function parseDeckOw(bytes) {
  if (bytes.length < 11 || bytes[0] !== 0xeb) return { ok: false, problem: 'no deck header (first byte is not 0xEB)' };
  const usedPins = (bytes[1] | (bytes[2] << 8) | (bytes[3] << 16) | (bytes[4] << 24)) >>> 0;
  const vid = bytes[5];
  const pid = bytes[6];
  const known = { vid, pid, usedPins, name: vid === 0xbc ? DECK_PIDS[pid] ?? null : null, revision: null };
  if ((crc32(bytes.subarray(0, 7)) & 0xff) !== bytes[7]) return { ok: false, problem: 'header checksum wrong', ...known };
  const version = bytes[8];
  const len = bytes[9];
  if (version !== 0 || 10 + len >= bytes.length) return { ok: false, problem: `unknown key/value area (version ${version})`, ...known };
  if ((crc32(bytes.subarray(8, 10 + len)) & 0xff) !== bytes[10 + len]) return { ok: false, problem: 'key/value checksum wrong', ...known };
  const out = { ok: true, ...known };
  for (let i = 10; i + 1 < 10 + len;) {
    const id = bytes[i];
    const n = bytes[i + 1];
    if (id === 1) out.name = ascii(bytes.subarray(i + 2, i + 2 + n));
    else if (id === 2) out.revision = ascii(bytes.subarray(i + 2, i + 2 + n));
    i += 2 + n;
  }
  return out;
}

/** Pins a deck drives: [{index, pin, low, high}]. */
export function pinsDriven(usedPins) {
  return DECK_PINS.map((pin, i) => ({ index: i, pin, low: ((usedPins >>> i) & 1) === 1, high: ((usedPins >>> (16 + i)) & 1) === 1 }))
    .filter((p) => p.low || p.high);
}

/**
 * Pins two or more decks drive where one drives high: two outputs fighting.
 * Sharing a pin that everyone only pulls low (an I2C bus) is fine.
 */
export function pinConflicts(decks) {
  const out = [];
  DECK_PINS.forEach((pin, i) => {
    const users = decks.filter((d) => d.ok && pinsDriven(d.usedPins).some((p) => p.index === i));
    const pushPull = users.filter((d) => ((d.usedPins >>> (16 + i)) & 1) === 1);
    if (users.length >= 2 && pushPull.length) out.push({ pin, decks: users.map((d) => d.name ?? `0x${d.vid.toString(16)}:0x${d.pid.toString(16)}`) });
  });
  return out;
}

/** The deck memory's info section: [{deck, name, started, bootloader, upgradeRequired}]. */
export function parseDeckMemory(bytes) {
  const memories = [];
  for (let d = 0; d < DM_DECKS; d++) {
    for (let s = 0; s < 2; s++) {
      const o = 1 + (d * 2 + s) * DM_INFO;
      if (o + DM_INFO > bytes.length) break;
      const flags = bytes[o];
      if (!(flags & DM_FLAGS.valid)) continue;
      const raw = bytes.subarray(o + 0x0e, o + DM_INFO);
      const end = raw.indexOf(0);
      memories.push({
        deck: d, name: ascii(raw.subarray(0, end < 0 ? raw.length : end)),
        started: !!(flags & DM_FLAGS.started), bootloader: !!(flags & DM_FLAGS.bootloader), upgradeRequired: !!(flags & DM_FLAGS.upgradeRequired),
      });
    }
  }
  return { version: bytes[0], memories };
}

/**
 * Read every deck's identity memory and the deck memory. Never throws: a deck
 * whose memory cannot be read is listed with the problem.
 * @param {import('./crazyflie.js').Crazyflie} cf
 */
export async function readDeckInventory(cf) {
  const mems = await cf.listMemories();
  const decks = [];
  for (const m of mems.filter((x) => x.type === MemType.OW)) {
    try {
      decks.push({ serial: m.serial, ...parseDeckOw(await cf.readMemory(m.id, 0, Math.min(m.size || DECK_OW_BYTES, DECK_OW_BYTES))) });
    } catch (e) {
      decks.push({ serial: m.serial, ok: false, problem: `memory could not be read (${e.message})` });
    }
  }
  let deckMemory = null;
  const dm = mems.find((x) => x.type === MemType.DECK_MEM);
  if (dm) {
    try {
      deckMemory = parseDeckMemory(await cf.readMemory(dm.id, 0, 1 + DM_DECKS * 2 * DM_INFO));
    } catch (e) {
      deckMemory = { error: e.message, memories: [] };
    }
  }
  return { decks, deckMemory };
}
