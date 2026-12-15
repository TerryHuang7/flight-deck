// Radio link layer: turns the Crazyradio's one-shot "send + read ACK" into a
// continuous bidirectional packet stream.
//
// Port of cflib 0.1.34 cflib/crtp/radiodriver.py (_RadioDriverThread).
//
// The physical constraint behind every design choice here: the Crazyradio is
// always the transmitter (PTX). The Crazyflie can only send data back inside
// the ACK of a packet the host sent. So the host must transmit continuously,
// using a 1-byte null packet (0xFF) whenever it has nothing to say, purely to
// give the drone a slot to answer in.

import { isNullPacket } from './crtp.js';

// Consecutive un-ACKed transmissions before declaring the link dead
// (cflib _nr_of_retries). At about 1 ms per transfer this is about 0.1 s of silence.
const RETRIES_BEFORE_DISCONNECT = 100;
// Retransmissions per packet inside the dongle (cflib _nr_of_arc_retries).
const ARC_RETRIES = 3;
// No idle back-off. cflib sleeps 10 ms between polls when the link is idle, but in
// a browser a timer is not reliable: background tabs clamp timers to 1 s or more
// and can hold them back much longer, while the drone treats 1 s without a packet
// as a lost link and deletes all log blocks (firmware log.c,
// RADIO_ACTIVITY_TIMEOUT_MS = 1000). A timer that never fires stalls the link for
// good. So the loop polls continuously, paced only by the USB transfers themselves
// (the dongle answers every packet within its retry budget, a few milliseconds).
// Window for the link-quality estimate shown in the UI.
const STATS_WINDOW = 200;

export class RadioLink {
  /**
   * @param {import('./crazyradio.js').Crazyradio} radio an opened radio
   * @param {{onPacket:(bytes:Uint8Array)=>void, onError:(msg:string)=>void}} handlers
   */
  constructor(radio, { onPacket, onError }) {
    this.radio = radio;
    this.onPacket = onPacket;
    this.onError = onError;
    this.outQueue = [];
    this.safelink = false;
    this._up = 0;
    this._down = 1;
    this._stopped = false;
    this._loopDone = null;
    this._history = [];
    // maxGapMs: the longest time between two transfers since connect (a paused page shows here).
    this.stats = { linkQuality: 0, ackRate: 0, avgRetries: 0, packetsSent: 0, packetsReceived: 0, loops: 0, lastTransferAt: 0, maxGapMs: 0 };
    /**
     * Called once per loop pass, before the next packet is picked: the place for
     * anything periodic (hover setpoints), because the loop itself never waits on
     * a timer. @type {((now:number)=>void)|null}
     */
    this.onTick = null;
  }

  /** Configure the dongle for this drone, negotiate safelink and start polling. */
  async connect({ channel, datarate, address }) {
    await this.radio.setDataRate(datarate);
    await this.radio.setChannel(channel);
    await this.radio.setAddress(address);
    await this.radio.setArc(ARC_RETRIES);

    // Safelink handshake (cflib radiodriver run()): send [0xFF, 0x05, 0x01]
    // and expect it echoed. Safelink puts 1-bit up/down sequence numbers in the
    // two link bits of the header. Without it, a lost ACK makes the host resend
    // a packet the drone already received (duplicate) and can lose downlink
    // payloads. Old firmware does not echo; the link then runs without it,
    // exactly as cflib does.
    let sawDrone = false;
    for (let i = 0; i < 10; i++) {
      const resp = await this.radio.sendPacket(Uint8Array.of(0xff, 0x05, 0x01));
      if (resp?.ack) sawDrone = true;
      if (resp?.data?.length === 3 && resp.data[0] === 0xff && resp.data[1] === 0x05 && resp.data[2] === 0x01) {
        this.safelink = true;
        this._up = 0;
        this._down = 0;
        break;
      }
    }
    if (!sawDrone) {
      throw new Error(
        'No answer from a Crazyflie on this channel/datarate/address. Check that it is powered on, ' +
        'that the URI matches the one set in cfclient, and that no other program is using the dongle.',
      );
    }
    this._loopDone = this._loop();
  }

  /** Queue raw CRTP bytes (header + payload) for transmission. */
  send(bytes) {
    this.outQueue.push(Uint8Array.from(bytes));
  }

  /** Queue raw CRTP bytes ahead of everything else (emergency stop, flight setpoints). */
  sendFirst(bytes) {
    this.outQueue.unshift(Uint8Array.from(bytes));
  }

  /** Drop queued packets for which `pred(bytes)` is true. Returns how many. */
  purge(pred) {
    const before = this.outQueue.length;
    this.outQueue = this.outQueue.filter((b) => !pred(b));
    return before - this.outQueue.length;
  }

  async stop() {
    this._stopped = true;
    // A loop stuck on a transfer that never completes must not hang the disconnect.
    if (this._loopDone) await Promise.race([this._loopDone, new Promise((r) => setTimeout(r, 1500))]);
  }

  /**
   * cflib _send_packet_safe: stamp the sequence bits into the header (bit 3 = up,
   * bit 2 = down). Toggle `down` only when the drone's payload carries the bit we
   * were waiting for (a new downlink packet), and toggle `up` when our packet was
   * ACKed (the drone has it, so the next one is new).
   * `packet` is modified in place on purpose: on a retry the same bits must go out
   * again so the drone can recognise the duplicate.
   */
  async _sendSafe(packet) {
    packet[0] &= 0xf3;
    packet[0] |= (this._up << 3) | (this._down << 2);
    const resp = await this.radio.sendPacket(packet);
    if (resp?.ack && resp.data.length && (resp.data[0] & 0x04) === this._down << 2) {
      this._down = 1 - this._down;
    }
    if (resp?.ack) this._up = 1 - this._up;
    return resp;
  }

  async _loop() {
    let dataOut = Uint8Array.of(0xff);
    let retriesLeft = RETRIES_BEFORE_DISCONNECT;

    while (!this._stopped) {
      let resp;
      try {
        resp = this.safelink ? await this._sendSafe(dataOut) : await this.radio.sendPacket(dataOut);
      } catch (e) {
        this.onError(`Lost contact with the Crazyradio (unplugged?): ${e.message}`);
        return;
      }
      if (this._stopped) return;
      this.stats.loops += 1;
      const at = performance.now();
      if (this.stats.lastTransferAt) this.stats.maxGapMs = Math.max(this.stats.maxGapMs, at - this.stats.lastTransferAt);
      this.stats.lastTransferAt = at;
      if (!resp) continue; // no status from the dongle: resend the same packet

      this._record(resp);

      if (!resp.ack) {
        // Drone did not ACK: resend the same packet (`continue` keeps dataOut).
        retriesLeft -= 1;
        if (retriesLeft <= 0) {
          this.onError('Too many packets lost: the Crazyflie stopped answering (out of range, battery, or rebooted).');
          return;
        }
        continue;
      }
      retriesLeft = RETRIES_BEFORE_DISCONNECT;

      const data = resp.data;
      // A 1-byte null packet in the ACK carries no information.
      if (data.length > 0 && !(data.length === 1 && isNullPacket(data[0]))) {
        this.stats.packetsReceived += 1;
        try {
          this.onPacket(data);
        } catch (e) {
          console.error('Packet handler failed', e);
        }
      }

      if (this.onTick) {
        try {
          this.onTick(performance.now());
        } catch (e) {
          console.error('Radio tick handler failed', e);
        }
      }
      const next = this.outQueue.shift();
      if (next) this.stats.packetsSent += 1;
      dataOut = next ? Uint8Array.from(next) : Uint8Array.of(0xff);
    }
  }

  _record(resp) {
    this._history.push({ ack: resp.ack, retry: resp.retry });
    if (this._history.length > STATS_WINDOW) this._history.shift();
    const n = this._history.length;
    let acks = 0;
    let retries = 0;
    for (const h of this._history) {
      if (h.ack) acks += 1;
      retries += Math.max(0, h.retry);
    }
    this.stats.ackRate = acks / n;
    this.stats.avgRetries = retries / n;
    // Quality heuristic: ACK ratio, discounted by how many of the ARC_RETRIES the
    // dongle needed. 100 % means every packet got through on the first try.
    this.stats.linkQuality = Math.max(0, this.stats.ackRate * (1 - this.stats.avgRetries / (ARC_RETRIES + 1)));
  }
}
