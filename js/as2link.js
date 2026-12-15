// Link to Flight Deck's Aerostack2 helper (dev/as2_helper.py), which runs on the
// drone laptop. For an OptiTrack take-off it starts Aerostack2 and mission_autofly.py;
// Land is Ctrl+C to that script; STOP is Aerostack2's kill switch. The page only asks:
// the helper runs nothing but those scripts, and lands the drone if this page goes away.

export const AS2_DEFAULT_URL = 'ws://127.0.0.1:8767';

export class As2Link extends EventTarget {
  constructor(url) {
    super();
    this.url = url;
    this.ws = null;
    /** The helper's last status: phase, Aerostack2 state, pose, battery... (null when not connected) */
    this.status = null;
    /** The mission script's output, newest last. */
    this.lines = [];
    this._wanted = false;
    this._timer = null;
  }

  /** Keep a connection to the helper, retrying every few seconds. */
  start() {
    this._wanted = true;
    this._open();
  }

  get connected() {
    return this.ws?.readyState === WebSocket.OPEN && !!this.status;
  }

  /** A flight through Aerostack2 is under way: from starting Aerostack2 to stopping it. */
  get flying() {
    const p = this.status?.phase;
    return !!p && p !== 'idle';
  }

  _emit(type, detail) {
    this.dispatchEvent(new CustomEvent(type, { detail }));
  }

  _open() {
    if (!this._wanted || this.ws) return;
    let ws;
    try {
      ws = new WebSocket(this.url);
    } catch {
      this._retry();
      return;
    }
    this.ws = ws;
    ws.onmessage = (e) => {
      let m;
      try {
        m = JSON.parse(e.data);
      } catch {
        return;
      }
      if (m.ev === 'status') {
        this.status = m;
        this._emit('status', m);
      } else if (m.ev === 'line') {
        this.lines.push(m.text);
        if (this.lines.length > 200) this.lines.shift();
        this._emit('line', m.text);
      } else if (m.ev === 'error') {
        this._emit('error', m.message);
      } else if (m.ev === 'flight') { // Flight review: a recorded Aerostack2 flight just ended
        this._emit('flight', m.log);
      } else if (m.ev === 'flights') {
        this._emit('flights', m.list ?? []);
      } else if (m.ev === 'flightlog') {
        this._emit('flightlog', { id: m.id, log: m.log });
      }
    };
    ws.onclose = () => {
      this.ws = null;
      this.status = null;
      this._emit('status', null);
      this._retry();
    };
    ws.onerror = () => {}; // onclose follows
  }

  _retry() {
    clearTimeout(this._timer);
    if (this._wanted) this._timer = setTimeout(() => this._open(), 4000);
  }

  _send(obj) {
    if (this.ws?.readyState !== WebSocket.OPEN) return false;
    this.ws.send(JSON.stringify(obj));
    return true;
  }

  takeoff(height) {
    this.lines = [];
    return this._send({ op: 'takeoff', height });
  }

  land() {
    return this._send({ op: 'land' });
  }

  /** Swarm monitor: STOP (kill switch) or Land for one drone by name, or for all of them (no name). */
  /**
   * Multi mode's Take off: the helper starts Aerostack2 for exactly these drones and flies
   * them with dev/swarm_hold.py (the page has handed the Crazyradio over first).
   * @param {{name: string, uri: string}[]} drones @param {number} height @param {string} setup flow | optitrack
   */
  swarmTakeoff(drones, height, setup) {
    return this._send({ op: 'swarm_takeoff', drones, height, setup });
  }

  swarmStop(ns = null) {
    return this._send(ns ? { op: 'swarm_stop', ns } : { op: 'swarm_stop' });
  }

  swarmLand(ns = null) {
    return this._send(ns ? { op: 'swarm_land', ns } : { op: 'swarm_land' });
  }

  /** Flight review: ask for the saved flights ('flights' event) or one flight's log ('flightlog'). */
  listFlights() {
    return this._send({ op: 'flights' });
  }

  getFlight(id) {
    return this._send({ op: 'flight', id });
  }

  /** Keyboard driving: which keys are down, each -1, 0 or 1 (mission_autofly.py --drive sets the speeds). */
  drive({ fwd, left, up, turn }) {
    return this._send({ op: 'drive', fwd, left, up, turn });
  }

  stop() {
    return this._send({ op: 'stop' });
  }
}
