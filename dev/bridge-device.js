// Development-only stand-in for a WebUSB USBDevice that forwards every call to
// dev/usb_bridge.py over a WebSocket. Implements exactly the subset of the
// USBDevice API that js/crazyradio.js uses, so the rest of the stack is the real
// code. Enabled only by the ?bridge=ws://127.0.0.1:<port> URL parameter.

const b64encode = (bytes) => btoa(String.fromCharCode(...bytes));
const b64decode = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));

export class BridgeUsbDevice {
  /** Connect to the bridge and read the dongle's descriptor. */
  static async connect(url) {
    const d = new BridgeUsbDevice(url);
    await d._open();
    Object.assign(d, await d._call({ op: 'info' }).then((r) => r.info));
    return d;
  }

  constructor(url) {
    this.url = url;
    this.ws = null;
    this.nextId = 0;
    this.pending = new Map();
    this.opened = false;
    this.configuration = null;
    this.bridged = true;
  }

  _open() {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(this.url);
      ws.onopen = () => { this.ws = ws; resolve(); };
      ws.onerror = () => reject(new Error(`Could not reach the USB bridge at ${this.url}`));
      ws.onclose = () => {
        for (const p of this.pending.values()) p.reject(new Error('USB bridge connection closed'));
        this.pending.clear();
      };
      ws.onmessage = (ev) => {
        const msg = JSON.parse(ev.data);
        const p = this.pending.get(msg.id);
        if (!p) return;
        this.pending.delete(msg.id);
        if (msg.ok) p.resolve(msg);
        else p.reject(new Error(msg.error));
      };
    });
  }

  _call(req) {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      return Promise.reject(new Error('USB bridge not connected'));
    }
    const id = ++this.nextId;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.ws.send(JSON.stringify({ id, ...req }));
    });
  }

  async open() {
    await this._call({ op: 'open' });
    this.opened = true;
    this.configuration = { configurationValue: 1 };
  }

  async selectConfiguration(value) {
    this.configuration = { configurationValue: value };
  }

  async claimInterface() {}

  async releaseInterface() {}

  async close() {
    try {
      await this._call({ op: 'close' });
    } finally {
      this.opened = false;
      this.ws?.close();
    }
  }

  async controlTransferOut(setup, data = new Uint8Array(0)) {
    const r = await this._call({
      op: 'ctrl_out', request: setup.request, value: setup.value, index: setup.index,
      data: b64encode(new Uint8Array(data.buffer ?? data, data.byteOffset ?? 0, data.byteLength ?? data.length)),
    });
    return { status: 'ok', bytesWritten: r.n };
  }

  // crazyradio.js always calls transferOut and then transferIn for one radio
  // packet, so both travel as one 'xfer' request: transferOut sends it and
  // returns at once, and transferIn waits for its answer. One WebSocket round
  // trip per packet instead of two.
  async transferOut(endpoint, data) {
    const bytes = new Uint8Array(data.buffer ?? data, data.byteOffset ?? 0, data.byteLength ?? data.length);
    this._pendingIn = this._call({ op: 'xfer', ep: endpoint, data: b64encode(bytes), length: 64 });
    this._pendingIn.catch(() => {}); // reported by transferIn
    return { status: 'ok', bytesWritten: bytes.length };
  }

  async transferIn(endpoint, length) {
    const pending = this._pendingIn;
    this._pendingIn = null;
    const r = await (pending ?? this._call({ op: 'in', ep: endpoint, length }));
    const bytes = b64decode(r.data);
    return { status: 'ok', data: new DataView(bytes.buffer) };
  }
}
