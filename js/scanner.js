// Find Crazyflies in radio range: which channel, data rate and address answer.
//
// The method is cflib's scan_interface (crtp/radiodriver.py): for one address and
// data rate, tune each channel 0-125 and send one null packet (0xFF, the link
// layer's no-op). A drone listening there ACKs it. cflib does this from the PC
// rather than with the dongle's built-in scan command, which it disables for a
// firmware bug (drivers/crazyradio.py, _has_fw_scan). Nothing but null packets is
// sent, so a scan cannot command a drone; a drone that another program is flying
// loses at most one packet per pass, as with cfclient's Scan button.
//
// A drone's 40-bit address cannot be guessed, so the scan tries the default
// E7E7E7E7E7 and the course's conventions, seen in its configs:
//   numbered addresses   radio://0/85/2M/E7E7E7E701, ...02, ...03
//   channel in address   radio://0/56/2M/E7E7E7E756, radio://0/30/2M/E7E7E7E730
// plus any address typed in. A drone with another address is found by USB in
// cfclient (Connect > Configure 2.x shows and resets its radio settings).

import { Crazyradio, DataRate } from './crazyradio.js';

export const DEFAULT_ADDRESS = 'E7E7E7E7E7';
const NULL_PACKET = Uint8Array.of(0xff);
const ALL_CHANNELS = Array.from({ length: 126 }, (_, i) => i);
const NUMBERED = 10;

const withLastByte = (byte) => `E7E7E7E7${byte.toString(16).toUpperCase().padStart(2, '0')}`;
const addressBytes = (hex) => [0, 2, 4, 6, 8].map((i) => parseInt(hex.slice(i, i + 2), 16));

/**
 * The scan, most likely first: a list of {address, rate, channels, kind}.
 * @param {{address?:string}} [opts] an extra address to try on every channel and rate
 */
export function scanPlan({ address = null } = {}) {
  const plan = [];
  if (address && address !== DEFAULT_ADDRESS) {
    for (const rate of ['2M', '1M', '250K']) plan.push({ address, rate, channels: ALL_CHANNELS, kind: 'your address' });
  }
  plan.push({ address: DEFAULT_ADDRESS, rate: '2M', channels: ALL_CHANNELS, kind: 'default address' });
  // The channel written into the last byte: channel 56 -> ...56.
  for (let c = 0; c < 100; c++) {
    plan.push({ address: withLastByte(parseInt(String(c).padStart(2, '0'), 16)), rate: '2M', channels: [c], kind: 'channel in address' });
  }
  for (let n = 1; n <= NUMBERED; n++) {
    plan.push({ address: withLastByte(n), rate: '2M', channels: ALL_CHANNELS, kind: 'numbered address' });
  }
  plan.push({ address: DEFAULT_ADDRESS, rate: '1M', channels: ALL_CHANNELS, kind: 'default address' });
  plan.push({ address: DEFAULT_ADDRESS, rate: '250K', channels: ALL_CHANNELS, kind: 'default address' });
  return plan;
}

export function uriOf({ channel, rate, address }) {
  return `radio://0/${channel}/${rate}/${address}`;
}

/** One probe, confirmed: a hit must be ACKed again in one of two retries (a stray ACK is not a drone). */
async function probe(radio) {
  const r = await radio.sendPacket(NULL_PACKET);
  if (!r?.ack) return false;
  for (let i = 0; i < 2; i++) {
    if ((await radio.sendPacket(NULL_PACKET))?.ack) return true;
  }
  return false;
}

/**
 * Scan with a Crazyradio (WebUSB device, the dev bridge, or the simulator).
 * Opens the dongle, runs `plan`, closes it again.
 * @returns {Promise<{found:object[], skippedRates:string[], probes:number, ms:number}>}
 */
export async function scan(device, plan, { onFound = () => {}, onProgress = () => {}, isCancelled = () => false } = {}) {
  const t0 = performance.now();
  const radio = new Crazyradio(device);
  await radio.open();
  await radio.setArc(1); // as cflib's scan: one retry is enough to hear a drone
  const total = plan.reduce((n, s) => n + s.channels.length, 0);
  const probed = new Set();
  const found = [];
  const skippedRates = new Set();
  let done = 0;
  let probes = 0;
  let rate = null;
  let address = null;
  try {
    for (const step of plan) {
      if (isCancelled()) break;
      if (skippedRates.has(step.rate)) {
        done += step.channels.length;
        continue;
      }
      if (step.rate !== rate) {
        try {
          await radio.setDataRate(DataRate[step.rate]);
          rate = step.rate;
        } catch {
          // e.g. a dongle without 250K support: leave that rate out.
          skippedRates.add(step.rate);
          done += step.channels.length;
          continue;
        }
      }
      if (step.address !== address) {
        await radio.setAddress(addressBytes(step.address));
        address = step.address;
      }
      for (const channel of step.channels) {
        if (isCancelled()) break;
        done += 1;
        const key = `${channel}/${step.rate}/${step.address}`;
        if (probed.has(key)) continue;
        probed.add(key);
        await radio.setChannel(channel);
        probes += 1;
        if (await probe(radio)) {
          const hit = { channel, rate: step.rate, address: step.address, kind: step.kind };
          hit.uri = uriOf(hit);
          found.push(hit);
          onFound(hit);
        }
        if (probes % 16 === 0) onProgress(done / total, step);
      }
    }
    onProgress(1, null);
  } finally {
    await radio.close();
  }
  return { found, skippedRates: [...skippedRates], probes, ms: Math.round(performance.now() - t0) };
}
