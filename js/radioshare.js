// One Crazyradio, several drones (Multi mode): the dongle takes turns between them.
//
// The single-drone link (radiolink.js) owns the dongle and polls one drone without
// pause. Here the dongle is shared the way cflib shares one Crazyradio between several
// Crazyflie objects (crtp/radiodriver.py, _SharedRadioInstance): before a drone's turn
// the dongle is retuned to that drone's data rate, channel and address (only what
// differs, so drones on one channel cost one address change each), then its packets go
// out and the drone answers inside the ACKs, as always.
//
// Each drone keeps its own safelink bits, send queue, retry budget and link quality,
// by RadioLink's rules and numbers (see there for why each one is what it is). Turns go
// round in order; a turn lasts while the drone has something to send or to say, up to
// BURST packets, so a drone downloading its tables gets more of the radio while a quiet
// one gets the single null packet that lets it answer. The firmware drops its log
// blocks after 1 s without a packet (log.c, RADIO_ACTIVITY_TIMEOUT_MS); a round of turns
// takes a few milliseconds per drone, so each drone hears from the page many times a
// second. The loop never waits on a timer while a drone is connected, for the reason
// given in radiolink.js (background tabs clamp timers).

import { isNullPacket } from './crtp.js';

// RadioLink's numbers (radiolink.js).
const RETRIES_BEFORE_DISCONNECT = 100;
const ARC_RETRIES = 3;
const STATS_WINDOW = 200;
// Safelink handshake attempts before a drone counts as absent (cflib radiodriver: 10).
const HANDSHAKE_TRIES = 10;
/** Packets one drone may exchange per turn while it has traffic. */
export const BURST = 4;

export class SharedRadio {
  /**
   * @param {import('./crazyradio.js').Crazyradio} radio an opened radio
   * @param {{burst?: number}} [opts]
   */
  constructor(radio, { burst = BURST } = {}) {
    this.radio = radio;
    this.burst = burst;
    /** @type {SharedLink[]} */
    this.links = [];
    this._tuned = { datarate: null, channel: null, address: null };
    this._stopped = false;
    this._loopDone = null;
    this._wake = null;
    this._next = 0;
    this.stats = { turns: 0, retunes: 0, lastTransferAt: 0 };
    /** Set to an array to record every turn ({t, uri, n}: when it ended, whose, how many packets), for tests. */
    this.trace = null;
    /** The dongle itself failed (unplugged): every link is closed. @type {(msg: string) => void} */
    this.onError = () => {};
  }

  async start() {
    await this.radio.setArc(ARC_RETRIES);
    this._loopDone = this._loop();
  }

  /**
   * A link to one more drone; its connect() resolves once the drone answered.
   * @param {{channel: number, datarate: number, address: number[]}} target datarate as the dongle's code
   * @param {{onPacket: (bytes: Uint8Array) => void, onError: (msg: string) => void}} handlers
   */
  addLink({ channel, datarate, address }, handlers) {
    const link = new SharedLink(this, { channel, datarate, address: [...address] }, handlers);
    this.links.push(link);
    this._wake?.();
    return link;
  }

  _drop(link) {
    this.links = this.links.filter((l) => l !== link);
  }

  async stop() {
    this._stopped = true;
    for (const l of [...this.links]) l._close(null);
    this._wake?.();
    // A loop stuck on a transfer that never completes must not hang the disconnect.
    if (this._loopDone) await Promise.race([this._loopDone, new Promise((r) => setTimeout(r, 1500))]);
  }

  /** Point the dongle at one drone, sending only the settings that differ. */
  async _tune({ datarate, channel, address }) {
    const t = this._tuned;
    const key = address.join(',');
    if (t.datarate !== datarate) {
      t.datarate = null; // unknown until the dongle confirms
      await this.radio.setDataRate(datarate);
      t.datarate = datarate;
      this.stats.retunes += 1;
    }
    if (t.channel !== channel) {
      t.channel = null;
      await this.radio.setChannel(channel);
      t.channel = channel;
      this.stats.retunes += 1;
    }
    if (t.address !== key) {
      t.address = null;
      await this.radio.setAddress(address);
      t.address = key;
      this.stats.retunes += 1;
    }
  }

  async _loop() {
    while (!this._stopped) {
      const links = this.links;
      if (!links.length) {
        // Nobody to keep alive: waiting on a timer is harmless here.
        await new Promise((r) => {
          this._wake = r;
          setTimeout(r, 100);
        });
        this._wake = null;
        continue;
      }
      const link = links[this._next % links.length];
      this._next = (this._next + 1) % links.length;
      try {
        await this._tune(link.target);
        let n = 0;
        for (let k = 0; k < this.burst && !this._stopped && !link.closed; k++) {
          n += 1;
          if (!(await link._exchange())) break;
        }
        this.trace?.push({ t: performance.now(), addr: link.target.address[4], n });
      } catch (e) {
        if (this._stopped) return;
        const msg = `Lost contact with the Crazyradio (unplugged?): ${e.message}`;
        this._stopped = true;
        for (const l of [...this.links]) l._close(msg);
        this.onError(msg);
        return;
      }
      this.stats.turns += 1;
    }
  }
}

/** One drone's share of the dongle. The interface of RadioLink, so a Crazyflie client runs on it unchanged. */
export class SharedLink {
  constructor(shared, target, { onPacket, onError }) {
    this.shared = shared;
    this.target = target;
    this.onPacket = onPacket;
    this.onError = onError;
    this.outQueue = [];
    this.safelink = false;
    this._up = 0;
    this._down = 1;
    this.closed = false;
    this.connected = false;
    this._tries = 0;
    this._sawDrone = false;
    /** The packet on the air: resent as it is (same safelink bits) until the drone ACKs it. */
    this._out = null;
    this._retriesLeft = RETRIES_BEFORE_DISCONNECT;
    this._history = [];
    this.stats = { linkQuality: 0, ackRate: 0, avgRetries: 0, packetsSent: 0, packetsReceived: 0, loops: 0, lastTransferAt: 0, maxGapMs: 0 };
    /** Called after each exchange with this drone, as RadioLink.onTick. @type {((now: number) => void)|null} */
    this.onTick = null;
    this._ready = new Promise((resolve, reject) => {
      this._resolve = resolve;
      this._reject = reject;
    });
    this._ready.catch(() => {}); // a link nobody waits for must not report an unhandled rejection
  }

  /** Resolves once the drone answered (with safelink if its firmware echoes the handshake). */
  connect() {
    return this._ready;
  }

  /** Queue raw CRTP bytes (header + payload). */
  send(bytes) {
    this.outQueue.push(Uint8Array.from(bytes));
  }

  /** Queue raw CRTP bytes ahead of everything else (emergency stop). */
  sendFirst(bytes) {
    this.outQueue.unshift(Uint8Array.from(bytes));
  }

  /** Drop queued packets for which `pred(bytes)` is true. Returns how many. */
  purge(pred) {
    const before = this.outQueue.length;
    this.outQueue = this.outQueue.filter((b) => !pred(b));
    return before - this.outQueue.length;
  }

  /** Leave the rotation. Packets still queued are not sent. */
  async stop() {
    this._close(null);
  }

  _close(errorMsg) {
    if (this.closed) return;
    this.closed = true;
    this.shared._drop(this);
    if (!this.connected) this._reject(new Error(errorMsg ?? 'Disconnected before the drone answered.'));
    else if (errorMsg) this.onError(errorMsg);
  }

  /** One packet to this drone and its answer. True if it has more to say or send in this turn. */
  async _exchange() {
    if (!this.connected) return this._handshake();
    const out = this._out ?? Uint8Array.of(0xff);
    const resp = this.safelink ? await this._sendSafe(out) : await this.shared.radio.sendPacket(out);
    if (this.closed) return false;
    this.stats.loops += 1;
    const at = performance.now();
    if (this.stats.lastTransferAt && at - this.stats.lastTransferAt > this.stats.maxGapMs) {
      this.stats.maxGapMs = at - this.stats.lastTransferAt;
      this.stats.maxGapAt = at; // when it ended, to tell a slow scheduler from a paused page
    }
    this.stats.lastTransferAt = at;
    this.shared.stats.lastTransferAt = at;
    if (!resp) {
      this._out = out; // no status from the dongle: the same packet next time
      return false;
    }
    this._record(resp);
    if (!resp.ack) {
      // The drone did not hear it: the same packet on its next turn, and the radio
      // goes to the next drone meanwhile.
      this._out = out;
      this._retriesLeft -= 1;
      if (this._retriesLeft <= 0) {
        this._close('Too many packets lost: the Crazyflie stopped answering (out of range, battery, or rebooted).');
      }
      return false;
    }
    this._retriesLeft = RETRIES_BEFORE_DISCONNECT;
    let heard = false;
    const data = resp.data;
    // A 1-byte null packet in the ACK carries no information.
    if (data.length > 0 && !(data.length === 1 && isNullPacket(data[0]))) {
      heard = true;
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
    this._out = next ? Uint8Array.from(next) : null;
    return !!next || heard;
  }

  /** The safelink handshake (cflib radiodriver run(), as RadioLink.connect), one attempt per exchange. */
  async _handshake() {
    const resp = await this.shared.radio.sendPacket(Uint8Array.of(0xff, 0x05, 0x01));
    if (this.closed) return false;
    this._tries += 1;
    if (resp?.ack) this._sawDrone = true;
    const d = resp?.data;
    if (d?.length === 3 && d[0] === 0xff && d[1] === 0x05 && d[2] === 0x01) {
      this.safelink = true;
      this._up = 0;
      this._down = 0;
      this._opened();
      return false;
    }
    if (this._tries >= HANDSHAKE_TRIES) {
      if (this._sawDrone) this._opened(); // old firmware: no echo, the link runs without safelink (as cflib)
      else {
        this._close('No answer from a Crazyflie on this channel/datarate/address. Check that it is powered on '
          + 'and that the URI matches the one set in cfclient.');
      }
      return false;
    }
    return true;
  }

  _opened() {
    this.connected = true;
    this._resolve();
  }

  /** cflib _send_packet_safe, as RadioLink._sendSafe: the packet is stamped in place on purpose. */
  async _sendSafe(packet) {
    packet[0] &= 0xf3;
    packet[0] |= (this._up << 3) | (this._down << 2);
    const resp = await this.shared.radio.sendPacket(packet);
    if (resp?.ack && resp.data.length && (resp.data[0] & 0x04) === this._down << 2) {
      this._down = 1 - this._down;
    }
    if (resp?.ack) this._up = 1 - this._up;
    return resp;
  }

  /** As RadioLink._record: ACK ratio discounted by the retransmissions the dongle needed. */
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
    this.stats.linkQuality = Math.max(0, this.stats.ackRate * (1 - this.stats.avgRetries / (ARC_RETRIES + 1)));
  }
}
