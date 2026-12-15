// Crazyflie client: platform info, TOC download, parameter reads and writes, log
// blocks, console text.
//
// Protocol references (cross-checked against cflib 0.1.34 source and the
// crazyflie-firmware source, modules/src/param_logic.c, log.c, console.c):
//   platform  port 13: Bitcraze crtp_platform docs; cflib platformservice.py
//   log       port 5 : Bitcraze crtp_log docs; cflib log.py / toc.py
//   param     port 2 : Bitcraze crtp_parameters docs; cflib param.py
//   console   port 0 : firmware console.c (channel 0, plain text)
//
//   flight    ports 6, 7, 13 ch 0: cflib localization.py, commander.py,
//             platformservice.py; firmware supervisor.c, crtp_commander_generic.c
//
// Every outgoing packet passes safety.assertPacketAllowed() in send(), and every
// parameter write passes safety.paramWriteRule(). Arming and hover setpoints pass
// only while `flight.open` is set, which only FlightControl (flight.js) does, after
// its take-off checks; the emergency stop and disarm pass at any time.

import {
  Port, ParamChannel, ParamMisc, CONSOLE_CHANNEL_TEXT, encodePacket, decodePacket, readU16, readU32,
  bytesToString, parseTocItem, LOG_TYPES, PARAM_TYPES, PARAM_FLAG_READ_ONLY, TYPE_SIZE, readValue, writeValue,
  LOC_GENERIC_CHANNEL, LOC_EMERGENCY_STOP, PLATFORM_COMMAND_CHANNEL, PLATFORM_ARM_SYSTEM, GENERIC_SETPOINT_CHANNEL,
  SetpointType, MemChannel, MemCmd, MEM_READ_MAX,
} from './crtp.js';
import { loadToc, saveToc } from './toc-cache.js';
import { assertPacketAllowed, paramWriteRule, checkValueForType, SafetyError } from './safety.js';

// Platform port channels/commands
const PLATFORM_CH_VERSION = 1;
const VERSION_GET_PROTOCOL = 0;
const VERSION_GET_FIRMWARE = 1;
const VERSION_GET_DEVICE_TYPE = 2;

// TOC commands (v2: 16-bit ids, up to 16k entries)
const TOC_CH = 0;
const CMD_TOC_ITEM_V2 = 2;
const CMD_TOC_INFO_V2 = 3;

// Log channels/commands
const LOG_CH_SETTINGS = 1;
const LOG_CH_DATA = 2;
const LOG_CMD_DELETE_BLOCK = 2;
const LOG_CMD_START = 3; // period in units of 10 ms (cflib CMD_START_LOGGING)
const LOG_CMD_STOP = 4;
const LOG_CMD_RESET = 5;
const LOG_CMD_CREATE_BLOCK_V2 = 6;
// Values in one log data packet: 30 payload - 1 block id - 3 timestamp = 26 bytes.
export const LOG_BLOCK_MAX_BYTES = 26;
// The CREATE request is the other limit: [cmd, id] + 3 bytes per variable must
// fit in 30 bytes, so at most 9 variables per block. (cflib instead follows up with
// APPEND requests; splitting into more blocks is simpler and equally valid.)
export const LOG_BLOCK_MAX_VARS = 9;

// Firmware error code in a param write reply for an unknown id (param_logic.c).
const PARAM_NOT_FOUND = 2;
// CRTP protocol version that added the unambiguous default-value reply.
const PROTOCOL_DEFAULT_V2 = 11;

// TOC v2 needs protocol >= 4 (cflib: _useV2 = protocol_version >= 4). Any
// firmware from the last several years qualifies; older ones are out of scope.
const MIN_PROTOCOL = 4;
// How many requests to keep in flight for bulk reads (TOC items, parameter
// values). The firmware answers each independently and the reply carries the id,
// so pipelining is safe and cuts N round trips to about N / window.
const PIPELINE_WINDOW = 6;

export class CrazyflieError extends Error {}

export class Crazyflie {
  /** @param {{send:(bytes:Uint8Array)=>void, safelink:boolean}} link */
  constructor(link) {
    this.link = link;
    this._waiters = new Set();
    this._logBlocks = new Map();
    this._nextBlockId = 0;
    this._consoleLine = '';
    this.info = { protocolVersion: -1, firmware: null, deviceType: null };
    this.logToc = null;
    this.paramToc = null;
    this.paramValues = new Map();
    /** Write permissions, see safety.paramWriteRule. */
    this.writeMode = { instructor: false };
    /** open: a flight started by Take off is in progress (lets arm + hover through the interlock). */
    this.flight = { open: false, drive: false }; // drive: hovering, so keyboard setpoints may move it
    /** @type {(line:string)=>void} */
    this.onConsoleLine = () => {};
    /** @type {(name:string, value:number, source:string)=>void} */
    this.onParamValue = () => {};
  }

  /** Entry point for every downlink packet (wired to RadioLink.onPacket). */
  handleIncoming(bytes) {
    const pk = decodePacket(bytes);
    for (const w of this._waiters) {
      if (w.port === pk.port && w.channel === pk.channel && w.match(pk.data)) {
        this._waiters.delete(w);
        w.resolve(pk.data);
      }
    }
    if (pk.port === Port.LOGGING && pk.channel === LOG_CH_DATA) this._onLogData(pk.data);
    else if (pk.port === Port.CONSOLE && pk.channel === CONSOLE_CHANNEL_TEXT) this._onConsole(pk.data);
    else if (pk.port === Port.PARAM && pk.channel === ParamChannel.MISC && pk.data[0] === ParamMisc.VALUE_UPDATED) {
      this._onParamUpdated(pk.data);
    }
  }

  /** The only way a packet leaves this client. `first` puts it ahead of everything queued. */
  send(port, channel, payload, { first = false } = {}) {
    assertPacketAllowed(port, channel, payload, { flight: this.flight.open, drive: this.flight.open && this.flight.drive });
    if (port === Port.PARAM && channel === ParamChannel.WRITE) {
      // Second check on the wire format itself, so no code path can write a
      // parameter without passing the policy (see setParam).
      const el = this._paramById(readU16(payload, 0));
      const rule = paramWriteRule(el, this.writeMode);
      if (!rule.ok) throw new SafetyError(`Refused to write ${el?.fullName ?? 'unknown parameter'}: ${rule.why}`);
    }
    const bytes = encodePacket(port, channel, payload);
    if (first) this.link.sendFirst(bytes);
    else this.link.send(bytes);
  }

  // ------------------------------------------------------------------ memory (read-only)

  /** The drone's memories: [{id, type, size, serial}] (cflib Memory.refresh; firmware crtp_mem.c). */
  async listMemories() {
    const opts = { timeoutMs: 150, retries: 4 };
    const n = await this.request(Port.MEM, MemChannel.INFO, [MemCmd.NBR], (d) => d[0] === MemCmd.NBR && d.length >= 2, opts);
    const mems = [];
    for (let id = 0; id < n[1]; id++) {
      const d = await this.request(Port.MEM, MemChannel.INFO, [MemCmd.DETAILS, id],
        (x) => x[0] === MemCmd.DETAILS && x[1] === id && x.length >= 15, opts);
      mems.push({ id, type: d[2], size: readU32(d, 3), serial: [...d.subarray(7, 15)].reverse().map((b) => b.toString(16).padStart(2, '0')).join('') });
    }
    return mems;
  }

  /** Read `length` bytes of memory `id` from `addr`, in requests of at most MEM_READ_MAX bytes. */
  async readMemory(id, addr, length) {
    const out = new Uint8Array(length);
    for (let off = 0; off < length; off += MEM_READ_MAX) {
      const n = Math.min(MEM_READ_MAX, length - off);
      const a = addr + off;
      const d = await this.request(Port.MEM, MemChannel.READ, [id, a & 0xff, (a >> 8) & 0xff, (a >> 16) & 0xff, (a >>> 24) & 0xff, n],
        (x) => x[0] === id && readU32(x, 1) === a, { timeoutMs: 200, retries: 4 });
      if (d[5] !== 0) throw new CrazyflieError(`memory ${id} read at ${a} failed (status ${d[5]})`);
      out.set(d.subarray(6, 6 + n), off);
    }
    return out;
  }

  // ------------------------------------------------------------------ flight

  /**
   * Emergency stop, as Aerostack2's kill switch sends it (crazyflie_cpp
   * emergencyStop(), cflib Localization.send_emergency_stop()): the supervisor cuts
   * the motors and locks the drone until it is restarted. A disarm goes with it:
   * in the supervisor's Landed state (on the ground, props idling) the stop only
   * applies once the drone disarms or 3 s later (supervisor_state_machine.c,
   * LANDING_TIMEOUT_MS). All ahead of anything queued; the stop is sent twice.
   */
  emergencyStop() {
    this.send(Port.LOCALIZATION, LOC_GENERIC_CHANNEL, [LOC_EMERGENCY_STOP], { first: true });
    this.send(Port.PLATFORM, PLATFORM_COMMAND_CHANNEL, [PLATFORM_ARM_SYSTEM, 0], { first: true });
    this.send(Port.LOCALIZATION, LOC_GENERIC_CHANNEL, [LOC_EMERGENCY_STOP], { first: true });
  }

  /**
   * Arm or disarm (cflib PlatformService.send_arming_request). Resolves with the
   * drone's answer: true if the supervisor accepted (platformservice.c replies
   * [1, success]; arming succeeds only in its "pre-flight checks passed" state).
   */
  async requestArming(doArm) {
    const d = await this.request(Port.PLATFORM, PLATFORM_COMMAND_CHANNEL, [PLATFORM_ARM_SYSTEM, doArm ? 1 : 0],
      (data) => data[0] === PLATFORM_ARM_SYSTEM && data.length >= 2, { timeoutMs: 150, retries: 4 });
    return d[1] === 1;
  }

  /** One setpoint on the generic commander port, ahead of queued traffic. */
  sendSetpoint(payload) {
    this.send(Port.COMMANDER_GENERIC, GENERIC_SETPOINT_CHANNEL, payload, { first: true });
  }

  /** cflib Commander.send_stop_setpoint(): zero thrust. */
  sendStopSetpoint() {
    this.sendSetpoint([SetpointType.STOP]);
  }

  /**
   * Send a request and resolve with the first reply that satisfies `match`.
   * Similar to cflib's expected_reply mechanism: on timeout the request is resent.
   * Every request this client makes is idempotent (reads, TOC queries, log
   * create handled via EEXIST, a parameter write of the same value), so a
   * duplicate is harmless. With safelink the link itself retransmits, so the
   * timeout is longer before giving up on a reply.
   */
  request(port, channel, payload, match, { timeoutMs = 250, retries = 8 } = {}) {
    return new Promise((resolve, reject) => {
      let attempts = 0;
      let timer = null;
      const waiter = {
        port, channel, match,
        resolve: (data) => {
          clearTimeout(timer);
          resolve(data);
        },
      };
      const attempt = () => {
        attempts += 1;
        try {
          this.send(port, channel, payload);
        } catch (e) {
          this._waiters.delete(waiter);
          reject(e);
          return;
        }
        const ms = this.link.safelink ? timeoutMs * 4 : timeoutMs;
        timer = setTimeout(() => {
          if (!this._waiters.has(waiter)) return;
          if (attempts > retries) {
            this._waiters.delete(waiter);
            reject(new CrazyflieError(`No reply on port ${port} channel ${channel} after ${attempts} attempts`));
          } else {
            attempt();
          }
        }, ms);
      };
      this._waiters.add(waiter);
      attempt();
    });
  }

  /** Run `task(item)` for every item with at most `window` in flight. */
  async _pipeline(items, task, window = PIPELINE_WINDOW) {
    let next = 0;
    const worker = async () => {
      while (next < items.length) {
        const i = next++;
        await task(items[i], i);
      }
    };
    await Promise.all(Array.from({ length: Math.min(window, items.length) }, worker));
  }

  // ------------------------------------------------------------------ platform

  async fetchPlatformInfo() {
    try {
      const d = await this.request(Port.PLATFORM, PLATFORM_CH_VERSION, [VERSION_GET_PROTOCOL],
        (data) => data[0] === VERSION_GET_PROTOCOL && data.length >= 2);
      this.info.protocolVersion = d[1];
    } catch {
      this.info.protocolVersion = -1;
    }
    if (this.info.protocolVersion < MIN_PROTOCOL) {
      throw new CrazyflieError(
        `Crazyflie reports CRTP protocol ${this.info.protocolVersion}; this tool needs ${MIN_PROTOCOL}+. ` +
        'Update the firmware with cfclient (Connect > Bootloader).',
      );
    }
    // Firmware version and device type are informational. Older firmware may
    // not implement them, so a timeout is "unknown", not an error.
    try {
      const d = await this.request(Port.PLATFORM, PLATFORM_CH_VERSION, [VERSION_GET_FIRMWARE],
        (data) => data[0] === VERSION_GET_FIRMWARE, { retries: 3 });
      this.info.firmware = bytesToString(d.subarray(1)) || null;
    } catch {
      this.info.firmware = null;
    }
    try {
      const d = await this.request(Port.PLATFORM, PLATFORM_CH_VERSION, [VERSION_GET_DEVICE_TYPE],
        (data) => data[0] === VERSION_GET_DEVICE_TYPE, { retries: 3 });
      this.info.deviceType = bytesToString(d.subarray(1)) || null;
    } catch {
      this.info.deviceType = null;
    }
    return this.info;
  }

  // ----------------------------------------------------------------------- TOC

  /**
   * Download a table of contents (log or param). The TOC maps variable names
   * to the 16-bit ids used on the wire; nothing can be read without it.
   * It is cached per CRC32 because a given firmware build always produces the
   * same TOC, and the first download (about 1-2k items) is the slowest step.
   */
  async fetchToc(port, onProgress = () => {}) {
    const infoData = await this.request(port, TOC_CH, [CMD_TOC_INFO_V2], (d) => d[0] === CMD_TOC_INFO_V2);
    const count = readU16(infoData, 1);
    const crc = readU32(infoData, 3);
    const extra = port === Port.LOGGING ? { maxBlocks: infoData[7], maxOps: infoData[8] } : {};

    const cached = loadToc(port, crc, count);
    if (cached) {
      onProgress(count, count, true);
      return this._buildToc(port, cached, crc, extra);
    }

    const items = new Array(count);
    let received = 0;
    await this._pipeline(Array.from({ length: count }, (_, i) => i), async (index) => {
      for (let tries = 1; ; tries++) {
        try {
          const d = await this.request(
            port, TOC_CH, [CMD_TOC_ITEM_V2, index & 0xff, (index >> 8) & 0xff],
            (r) => r[0] === CMD_TOC_ITEM_V2 && r.length >= 3 && readU16(r, 1) === index,
            { timeoutMs: 300, retries: 2 },
          );
          items[index] = parseTocItem(d.subarray(1));
          received += 1;
          onProgress(received, count, false);
          return;
        } catch (e) {
          if (e instanceof SafetyError) throw e;
          if (tries >= 10) throw new CrazyflieError(`TOC download stalled at item ${index} of ${count}`);
        }
      }
    });

    saveToc(port, crc, items);
    return this._buildToc(port, items, crc, extra);
  }

  _buildToc(port, items, crc, extra) {
    const byName = new Map();
    const byId = new Map();
    const isLog = port === Port.LOGGING;
    for (const it of items) {
      const ctype = isLog ? LOG_TYPES[it.meta & 0x0f] : PARAM_TYPES[it.meta & 0x0f];
      const el = {
        id: it.id,
        group: it.group,
        name: it.name,
        fullName: `${it.group}.${it.name}`,
        ctype,
        readOnly: !isLog && (it.meta & PARAM_FLAG_READ_ONLY) !== 0,
      };
      byName.set(el.fullName, el);
      byId.set(el.id, el);
    }
    return { crc, count: items.length, byName, byId, ...extra };
  }

  async fetchTocs(onProgress = () => {}) {
    this.logToc = await this.fetchToc(Port.LOGGING, (n, total, cached) => onProgress('log', n, total, cached));
    this.paramToc = await this.fetchToc(Port.PARAM, (n, total, cached) => onProgress('param', n, total, cached));
  }

  hasLog(name) {
    return this.logToc?.byName.has(name) ?? false;
  }

  hasParam(name) {
    return this.paramToc?.byName.has(name) ?? false;
  }

  paramElement(name) {
    return this.paramToc?.byName.get(name);
  }

  _paramById(id) {
    return this.paramToc?.byId.get(id);
  }

  paramsInGroup(group) {
    if (!this.paramToc) return [];
    return [...this.paramToc.byName.values()].filter((e) => e.group === group);
  }

  // --------------------------------------------------------------------- param

  _element(fullName) {
    const el = this.paramToc?.byName.get(fullName);
    if (!el) throw new CrazyflieError(`Parameter ${fullName} is not in this firmware`);
    if (!el.ctype) throw new CrazyflieError(`Parameter ${fullName} has an unknown type`);
    return el;
  }

  /** Read one parameter. Reply (protocol >= 4): [id u16][status u8][value...]. */
  async readParam(fullName) {
    const el = this._element(fullName);
    const d = await this.request(Port.PARAM, ParamChannel.READ, [el.id & 0xff, (el.id >> 8) & 0xff],
      (data) => data.length >= 3 && readU16(data, 0) === el.id);
    if (d[2] !== 0) throw new CrazyflieError(`Reading ${fullName} failed with error ${d[2]}`);
    const value = readValue(d, 3, el.ctype);
    this.paramValues.set(fullName, value);
    this.onParamValue(fullName, value, 'read');
    return value;
  }

  /**
   * Read many parameters, pipelined. Failures are left out of the result
   * (and listed in `failed`) so one bad id does not hide the rest.
   */
  async readParams(names, onProgress = () => {}) {
    const values = new Map();
    const failed = [];
    let done = 0;
    await this._pipeline(names, async (name) => {
      try {
        values.set(name, await this.readParam(name));
      } catch {
        failed.push(name);
      }
      onProgress(++done, names.length);
    });
    return { values, failed };
  }

  /**
   * Write one parameter (RAM only: lost when the drone is switched off).
   * The firmware echoes the packet back after applying it (param_logic.c,
   * paramWriteProcess), which confirms the write; the echoed bytes are checked.
   * A read-only parameter gets no reply at all, so the policy refuses those first.
   */
  async setParam(fullName, value) {
    const el = this._element(fullName);
    const rule = paramWriteRule(el, this.writeMode);
    if (!rule.ok) throw new SafetyError(`${fullName}: ${rule.why}`);
    checkValueForType(el.ctype, value);
    const bytes = writeValue(el.ctype, value);
    const payload = [el.id & 0xff, (el.id >> 8) & 0xff, ...bytes];
    const d = await this.request(Port.PARAM, ParamChannel.WRITE, payload,
      (data) => data.length >= 3 && readU16(data, 0) === el.id, { retries: 4 });
    if (d.length === 3 && d[2] === PARAM_NOT_FOUND && bytes.length !== 1) {
      throw new CrazyflieError(`The drone does not know ${fullName} (id ${el.id})`);
    }
    if (d.length !== 2 + bytes.length || bytes.some((b, i) => d[2 + i] !== b)) {
      throw new CrazyflieError(`The drone did not confirm the new value of ${fullName}`);
    }
    const stored = readValue(d, 2, el.ctype);
    this.paramValues.set(fullName, stored);
    this.onParamValue(fullName, stored, 'write');
    return stored;
  }

  /**
   * The firmware's default (compiled-in) value of a writable parameter, or null
   * if this firmware cannot tell. Protocol 11+ answers [8, id, status, value];
   * older firmware [6, id, value], where status and value cannot be told apart
   * for a u8 default of 2. That ambiguity only arises for unknown or read-only
   * ids, which are never asked for here, so a v1 reply is read as the value.
   */
  async readParamDefault(fullName) {
    const el = this._element(fullName);
    if (el.readOnly) return null;
    const v2 = this.info.protocolVersion >= PROTOCOL_DEFAULT_V2;
    const cmd = v2 ? ParamMisc.GET_DEFAULT_VALUE_V2 : ParamMisc.GET_DEFAULT_VALUE;
    let d;
    try {
      d = await this.request(Port.PARAM, ParamChannel.MISC, [cmd, el.id & 0xff, (el.id >> 8) & 0xff],
        (data) => data[0] === cmd && data.length >= 4 && readU16(data, 1) === el.id, { retries: 2 });
    } catch (e) {
      if (e instanceof SafetyError) throw e;
      return null; // firmware without default-value support
    }
    const size = TYPE_SIZE[el.ctype];
    if (v2) return d[3] === 0 && d.length >= 4 + size ? readValue(d, 4, el.ctype) : null;
    return d.length >= 3 + size ? readValue(d, 3, el.ctype) : null;
  }

  /**
   * Defaults for many parameters. One probe first: on firmware without
   * default-value support every request would time out (seconds each), so a
   * silent probe means "unknown" for all of them.
   */
  async readParamDefaults(names) {
    const out = new Map(names.map((n) => [n, null]));
    if (!names.length) return out;
    const first = await this.readParamDefault(names[0]);
    if (first === null) return out;
    out.set(names[0], first);
    await this._pipeline(names.slice(1), async (name) => {
      out.set(name, await this.readParamDefault(name));
    });
    return out;
  }

  /** MISC VALUE_UPDATED: [1, id u16, value] when the firmware changes a parameter itself. */
  _onParamUpdated(data) {
    const el = this._paramById(readU16(data, 1));
    if (!el?.ctype || data.length < 3 + TYPE_SIZE[el.ctype]) return;
    const value = readValue(data, 3, el.ctype);
    this.paramValues.set(el.fullName, value);
    this.onParamValue(el.fullName, value, 'drone');
  }

  // ------------------------------------------------------------------- console

  _onConsole(data) {
    this._consoleLine += bytesToString(data);
    let nl;
    while ((nl = this._consoleLine.indexOf('\n')) >= 0) {
      const line = this._consoleLine.slice(0, nl).replace(/\r$/, '');
      this._consoleLine = this._consoleLine.slice(nl + 1);
      this.onConsoleLine(line);
    }
    // A runaway line without newline: flush it rather than grow forever.
    if (this._consoleLine.length > 500) {
      this.onConsoleLine(this._consoleLine);
      this._consoleLine = '';
    }
  }

  // ----------------------------------------------------------------------- log

  /** Delete every log block on the drone (left over from an earlier session or client). */
  async resetLogging() {
    await this.request(Port.LOGGING, LOG_CH_SETTINGS, [LOG_CMD_RESET], (d) => d[0] === LOG_CMD_RESET);
    this._logBlocks.clear();
    this._nextBlockId = 0;
  }

  /**
   * Create log blocks for `names`, sampled every `periodMs`, without starting
   * them. The variables are split into as many blocks as needed: one data
   * packet holds only 26 bytes of values, and one create request only 9 variables.
   * Variables absent from this firmware's TOC are skipped and returned in
   * `missing`, so a check can report "not available" instead of failing.
   * @returns {Promise<{missing:string[], blocks:{id:number, period10:number}[]}>}
   */
  async createLogBlocks(names, periodMs, onData) {
    const vars = [];
    const missing = [];
    for (const n of names) {
      const el = this.logToc?.byName.get(n);
      if (el && el.ctype) vars.push(el);
      else missing.push(n);
    }
    const groups = [];
    let cur = [];
    let bytes = 0;
    for (const v of vars) {
      const size = TYPE_SIZE[v.ctype];
      if (bytes + size > LOG_BLOCK_MAX_BYTES || cur.length === LOG_BLOCK_MAX_VARS) {
        groups.push(cur);
        cur = [];
        bytes = 0;
      }
      cur.push(v);
      bytes += size;
    }
    if (cur.length) groups.push(cur);

    // START takes the period as a uint8 in 10 ms units (10 ms - 2.55 s).
    const period10 = Math.max(1, Math.min(255, Math.round(periodMs / 10)));
    const blocks = [];
    for (const blockVars of groups) {
      const id = this._nextBlockId++;
      const payload = [LOG_CMD_CREATE_BLOCK_V2, id];
      for (const v of blockVars) {
        const typeCode = Number(Object.keys(LOG_TYPES).find((k) => LOG_TYPES[k] === v.ctype));
        payload.push(typeCode, v.id & 0xff, (v.id >> 8) & 0xff);
      }
      const created = await this.request(Port.LOGGING, LOG_CH_SETTINGS, payload,
        (d) => d[0] === LOG_CMD_CREATE_BLOCK_V2 && d[1] === id);
      // 17 = EEXIST (Bitcraze crtp_error_numbers): a resent create that already
      // succeeded. The block exists with our contents, so it is safe to continue.
      if (created[2] !== 0 && created[2] !== 17) {
        throw new CrazyflieError(
          `Drone refused log block ${id} (error ${created[2]}${created[2] === 12 ? ': out of log memory' : ''})`,
        );
      }
      this._logBlocks.set(id, { vars: blockVars, onData });
      blocks.push({ id, period10 });
    }
    return { missing, blocks };
  }

  /** Start created log blocks. */
  async startLogBlocks(blocks) {
    for (const { id, period10 } of blocks) {
      const started = await this.request(Port.LOGGING, LOG_CH_SETTINGS, [LOG_CMD_START, id, period10],
        (d) => d[0] === LOG_CMD_START && d[1] === id);
      if (started[2] !== 0) throw new CrazyflieError(`Drone refused to start log block ${id} (error ${started[2]})`);
    }
  }

  /** Create and start log blocks for `names` (see createLogBlocks). */
  async startLogging(names, periodMs, onData) {
    const { missing, blocks } = await this.createLogBlocks(names, periodMs, onData);
    await this.startLogBlocks(blocks);
    return { missing };
  }

  async stopAllLogging() {
    for (const id of [...this._logBlocks.keys()]) {
      try {
        await this.request(Port.LOGGING, LOG_CH_SETTINGS, [LOG_CMD_STOP, id], (d) => d[0] === LOG_CMD_STOP && d[1] === id,
          { retries: 2 });
        await this.request(Port.LOGGING, LOG_CH_SETTINGS, [LOG_CMD_DELETE_BLOCK, id],
          (d) => d[0] === LOG_CMD_DELETE_BLOCK && d[1] === id, { retries: 2 });
      } catch {
        // Best effort: on disconnect the drone may already be gone.
      }
      this._logBlocks.delete(id);
    }
  }

  /** Data packet: [block id][timestamp u24 LE, ms since boot][values packed in block order]. */
  _onLogData(data) {
    const block = this._logBlocks.get(data[0]);
    if (!block) return;
    const timestamp = data[1] | (data[2] << 8) | (data[3] << 16);
    const values = {};
    let off = 4;
    for (const v of block.vars) {
      if (off + TYPE_SIZE[v.ctype] > data.length) return; // truncated packet: drop it whole
      values[v.fullName] = readValue(data, off, v.ctype);
      off += TYPE_SIZE[v.ctype];
    }
    block.onData(values, timestamp);
  }
}
