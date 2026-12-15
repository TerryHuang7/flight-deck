// WebUSB driver for the Crazyradio PA and Crazyradio 2.0.
//
// Port of cflib 0.1.34 cflib/drivers/crazyradio.py. The Crazyradio 2.0 firmware
// implements "a strict superset of the Crazyradio PA USB protocol" with the same
// VID/PID (Bitcraze crazyradio2-firmware docs, compatible-usb-protocol page), so
// one driver serves both dongles.
//
// Why WebUSB: the page is served from a static host, so there is no local
// process to own the USB device. Chromium browsers can claim a vendor-class USB
// interface directly once the user picks the device in the permission prompt.

export const CRADIO_VID = 0x1915;
export const CRADIO_PID = 0x7777;

// Vendor control requests (cflib crazyradio.py; Bitcraze usb_radio_protocol docs).
const REQ = Object.freeze({
  SET_RADIO_CHANNEL: 0x01,
  SET_RADIO_ADDRESS: 0x02,
  SET_DATA_RATE: 0x03,
  SET_RADIO_POWER: 0x04,
  SET_RADIO_ARD: 0x05,
  SET_RADIO_ARC: 0x06,
  ACK_ENABLE: 0x10,
  SET_CONT_CARRIER: 0x20,
});

export const DataRate = Object.freeze({ '250K': 0, '1M': 1, '2M': 2 });
const POWER_0DBM = 3;

// Data travels on bulk endpoint 1 (OUT 0x01 / IN 0x81). WebUSB takes the
// endpoint number without the direction bit.
const DATA_ENDPOINT = 1;

// WebUSB transfers have no timeout of their own. The dongle answers every OUT
// with an IN (status + ACK payload) within its retry budget (ARC 3 x ARD 250 us
// plus airtime, well under 10 ms), so 1 s means the dongle is gone, not slow.
const USB_TIMEOUT_MS = 1000;
// After a freeze of the page (garbage collection, a busy laptop) the timer above can run
// before a reply that has been waiting all along. Giving up then would drop a healthy link,
// in flight too, so the reply gets this much longer to be delivered.
const USB_GRACE_MS = 250;

function withTimeout(promise, ms, what) {
  let timer;
  const timeout = new Promise((_, reject) => {
    timer = setTimeout(() => {
      timer = setTimeout(() => reject(new Error(`${what} timed out after ${ms} ms`)), USB_GRACE_MS);
    }, ms);
  });
  return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

export class Crazyradio {
  /** @param {USBDevice} device a WebUSB device (or the simulator's fake device) */
  constructor(device) {
    this.dev = device;
    this.arc = -1;
  }

  /** Show the browser's device picker filtered to Crazyradios. Must be called from a user gesture. */
  static async request(usb = globalThis.navigator?.usb) {
    if (!usb) {
      throw new Error('WebUSB is not available. Use Chrome or Edge on desktop, over HTTPS.');
    }
    const device = await usb.requestDevice({ filters: [{ vendorId: CRADIO_VID, productId: CRADIO_PID }] });
    return new Crazyradio(device);
  }

  /**
   * Firmware version from bcdDevice, formatted the way cflib does
   * ('{major:x}.{low byte:x}', so bcdDevice 0x0302 is "3.2"). WebUSB splits the
   * low byte into minor/subminor nibbles, so they are recombined here.
   */
  get versionString() {
    const d = this.dev;
    return `${d.deviceVersionMajor.toString(16)}.${((d.deviceVersionMinor << 4) | d.deviceVersionSubminor).toString(16)}`;
  }

  get version() {
    return parseFloat(this.versionString);
  }

  get productName() {
    return this.dev.productName || 'Crazyradio';
  }

  async open() {
    const d = this.dev;
    if (!d.opened) await d.open();
    if (!d.configuration || d.configuration.configurationValue !== 1) {
      await d.selectConfiguration(1);
    }
    try {
      await d.claimInterface(0);
    } catch (e) {
      // The OS refuses the claim when another program (cfclient, Aerostack2,
      // a cflib script) already holds the dongle: one radio, one owner.
      throw new Error(
        'Could not claim the Crazyradio. Close cfclient, Aerostack2 or any cflib script using it, ' +
        `then unplug and replug the dongle. (${e.message})`,
      );
    }
    if (this.version < 0.3) {
      throw new Error(`Crazyradio firmware ${this.versionString} is too old; V0.3+ is required (cflib requirement).`);
    }
    // Same power-on defaults as cflib Crazyradio.__init__, so behaviour matches
    // what students see in cfclient.
    await this.setDataRate(DataRate['2M']);
    await this.setChannel(2);
    if (this.version >= 0.4) {
      await this._vendorOut(REQ.SET_CONT_CARRIER, 0);
      await this.setAddress([0xe7, 0xe7, 0xe7, 0xe7, 0xe7]);
      await this._vendorOut(REQ.SET_RADIO_POWER, POWER_0DBM);
      await this.setArc(3);
      // ARD in "bytes" mode (bit 7 set): wait long enough for a full 32-byte
      // ACK payload. A shorter retry delay would retransmit while the
      // Crazyflie's ACK carrying log data is still on air.
      await this._vendorOut(REQ.SET_RADIO_ARD, 0x80 | 32);
      await this._vendorOut(REQ.ACK_ENABLE, 1);
    }
  }

  async close() {
    const d = this.dev;
    if (!d || !d.opened) return;
    try {
      await d.releaseInterface(0);
    } catch {
      // Already released (unplugged); closing is still worth attempting.
    }
    try {
      await d.close();
    } catch {
      // Device vanished; nothing left to release.
    }
  }

  async setChannel(channel) {
    await this._vendorOut(REQ.SET_RADIO_CHANNEL, channel);
  }

  async setDataRate(rate) {
    await this._vendorOut(REQ.SET_DATA_RATE, rate);
  }

  async setAddress(address) {
    if (address.length !== 5) throw new Error('Radio address must be 5 bytes');
    await this._vendorOut(REQ.SET_RADIO_ADDRESS, 0, 0, Uint8Array.from(address));
  }

  async setArc(arc) {
    await this._vendorOut(REQ.SET_RADIO_ARC, arc);
    this.arc = arc;
  }

  /**
   * Transmit one radio packet and return the dongle's report (cflib send_packet).
   * Status byte: bit0 ACK received, bit1 power detector, bits 4-7 retransmissions.
   * A zero status byte means "no ACK after all ARC retries".
   * @returns {Promise<{ack:boolean, powerDet:boolean, retry:number, data:Uint8Array}|null>}
   */
  async sendPacket(bytes) {
    await withTimeout(this.dev.transferOut(DATA_ENDPOINT, bytes), USB_TIMEOUT_MS, 'Crazyradio write');
    const res = await withTimeout(this.dev.transferIn(DATA_ENDPOINT, 64), USB_TIMEOUT_MS, 'Crazyradio read');
    if (res.status !== 'ok' || !res.data || res.data.byteLength === 0) return null;
    const d = new Uint8Array(res.data.buffer, res.data.byteOffset, res.data.byteLength);
    const report = { ack: false, powerDet: false, retry: 0, data: new Uint8Array(0) };
    if (d[0] !== 0) {
      report.ack = (d[0] & 0x01) !== 0;
      report.powerDet = (d[0] & 0x02) !== 0;
      report.retry = d[0] >> 4;
      report.data = d.slice(1);
    } else {
      report.retry = this.arc;
    }
    return report;
  }

  async _vendorOut(request, value, index = 0, data = new Uint8Array(0)) {
    const r = await withTimeout(
      this.dev.controlTransferOut({ requestType: 'vendor', recipient: 'device', request, value, index }, data),
      USB_TIMEOUT_MS,
      `Crazyradio setup request 0x${request.toString(16)}`,
    );
    if (r.status !== 'ok') {
      throw new Error(`Crazyradio rejected setup request 0x${request.toString(16)} (value ${value}): ${r.status}`);
    }
  }
}
