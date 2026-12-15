// One functional test per deck on the board (decks.js finds them). Each test
// gives a result like the diagnosis checks ({id, title, status, summary, details,
// why}) and the buttons its card needs; the Preflight view renders them.
//
//  Flow deck v2  flow_test.py ported: camera sees the floor, height, estimate holds
//                still, then 50 cm forward and 30 cm left measured as such
//  LED ring      the firmware's own LED test for 6 s, then you say what you saw
//  Multi-ranger  a hand near each of the 5 sensors (diagnostics.js evalRangerTest)
//  Z-ranger      lift the drone: the range follows
//  AI deck       automatic: are its two processors running their firmware?
// Nothing here can spin a motor: the only writes are kalman.resetEstimation and
// ring.effect (safety.js HARMLESS), refused anyway while a flight is in progress.

import { Status, THRESHOLDS, evalRangerTest, deckLabel } from './diagnostics.js';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const median = (xs) => {
  if (!xs.length) return NaN;
  const s = [...xs].sort((a, b) => a - b);
  return s.length % 2 ? s[(s.length - 1) / 2] : (s[s.length / 2 - 1] + s[s.length / 2]) / 2;
};
const res = (id, title, status, summary, details = [], why = '') => ({ id, title, status, summary, details, why });

// -------------------------------------------------------------------- Flow deck

/** flow_test.py's limits (project_crazyflie_brushless), unchanged. */
export const FLOW_TEST = Object.freeze({
  settleMs: 1000, // after the estimate reset
  stillMs: 4000,
  moveSampleMs: 500,
  seeingMin: 0.8, // surface quality above 0 in at least this share of samples
  heightCm: [15, 70],
  driftMaxCm: 10,
  forwardCm: [30, 70], // after moving 50 cm forward
  leftCm: [15, 45], // after moving 30 cm left
  crossMaxCm: 20, // movement across the asked direction
});

const FLOW_STEPS = [
  null,
  'Hold the drone LEVEL about 35 cm above the floor, keep it still, then press Measure (5 s).',
  'Move it slowly 50 cm FORWARD (where its front points), keep it level, hold still, then press Measure.',
  'Move it slowly 30 cm LEFT, keep it level, hold still, then press Measure.',
];

export class FlowDeckTest {
  constructor(session, onChange, deck = 'bcFlow2') {
    this.session = session;
    this.onChange = onChange;
    this.deck = deck;
    this.id = 'flow';
    this.title = `${deckLabel(deck)} test`;
    this.reset();
  }

  reset() {
    this.step = 0; // 0 not started, 1-3 waiting for Measure, 4 done
    this.busy = '';
    this.checks = []; // [ok, text]
    this.camera = null;
    this.ref = null;
  }

  get tel() {
    return this.session.telemetry;
  }

  _changed() {
    this.onChange?.(this);
  }

  async start() {
    this.reset();
    const s = this.session;
    const deck = s.decks?.find((d) => d.name === this.deck)?.value;
    let disabled;
    try {
      disabled = s.cf.hasParam('motion.disable') ? Number(await s.cf.readParam('motion.disable')) : undefined;
    } catch {
      disabled = undefined;
    }
    this.checks.push([deck === 1, `${deckLabel(this.deck)} driver running (deck.${this.deck} = ${deck ?? '?'})`]);
    this.checks.push([disabled === 0, `flow enabled (motion.disable = ${disabled ?? '?'})`]);
    this.step = 1;
    this.onStep?.(1);
    this._changed();
  }

  async measure() {
    if (this.busy || this.step < 1 || this.step > 3) return;
    const s = this.session;
    const last = (name) => this.tel.get(name);
    try {
      if (this.step === 1) {
        // As flow_test.py: restart the estimate, let it settle, then 4 s still.
        this.busy = 'Resetting the position estimate…';
        this._changed();
        await s.writeParam('kalman.resetEstimation', 1);
        await sleep(100);
        await s.writeParam('kalman.resetEstimation', 0);
        await sleep(FLOW_TEST.settleMs);
        this.busy = 'Measuring: keep it still…';
        this._changed();
        const t0 = performance.now();
        await sleep(FLOW_TEST.stillMs);
        const squal = this.tel.since('motion.squal', t0);
        const xs = this.tel.since('stateEstimate.x', t0);
        const ys = this.tel.since('stateEstimate.y', t0);
        const seeing = squal.length ? squal.filter((q) => q > 0).length / squal.length : 0;
        const height = median(this.tel.since('range.zrange', t0)) / 10;
        const drift = xs.length && ys.length ? Math.hypot(xs.at(-1) - xs[0], ys.at(-1) - ys[0]) * 100 : NaN;
        const m = (name) => Math.round(median(this.tel.since(name, t0)));
        this.camera = { squal: Math.round(median(squal)), shutter: m('motion.shutter'), maxRaw: m('motion.maxRaw') };
        this.checks.push([seeing >= FLOW_TEST.seeingMin, `camera sees the floor: surface quality above 0 in ${Math.round(seeing * 100)} % of samples (want ${FLOW_TEST.seeingMin * 100} %)`]);
        this.checks.push([height >= FLOW_TEST.heightCm[0] && height <= FLOW_TEST.heightCm[1], `height sensor reads ${Number.isFinite(height) ? height.toFixed(0) : '?'} cm (want ${FLOW_TEST.heightCm.join(' to ')}; compare with a tape measure)`]);
        this.checks.push([drift < FLOW_TEST.driftMaxCm, `estimate holds still: drifted ${Number.isFinite(drift) ? drift.toFixed(0) : '?'} cm in 4 s (want under ${FLOW_TEST.driftMaxCm})`]);
      } else {
        this.busy = 'Measuring: hold still…';
        this._changed();
        await sleep(FLOW_TEST.moveSampleMs);
        const dx = (last('stateEstimate.x') - this.ref.x) * 100;
        const dy = (last('stateEstimate.y') - this.ref.y) * 100;
        const fmt = (v) => {
          const r = Math.round(v) || 0; // no "-0"
          return `${r > 0 ? '+' : ''}${r}`;
        };
        if (this.step === 2) {
          this.checks.push([dx >= FLOW_TEST.forwardCm[0] && dx <= FLOW_TEST.forwardCm[1] && Math.abs(dy) <= FLOW_TEST.crossMaxCm,
            `forward 50 cm measured as ${fmt(dx)} cm forward, ${fmt(dy)} cm left (want about +50, 0)`]);
        } else {
          this.checks.push([dy >= FLOW_TEST.leftCm[0] && dy <= FLOW_TEST.leftCm[1] && Math.abs(dx) <= FLOW_TEST.crossMaxCm,
            `left 30 cm measured as ${fmt(dy)} cm left, ${fmt(dx)} cm forward (want about +30, 0)`]);
        }
      }
      this.ref = { x: last('stateEstimate.x'), y: last('stateEstimate.y') };
      this.step += 1;
      this.onStep?.(this.step); // 4: done (the demo's simulated student puts the drone down)
    } catch (e) {
      this.checks.push([false, `could not measure: ${e.message}`]);
      this.step = 4;
      this.onStep?.(4);
    } finally {
      this.busy = '';
      this._changed();
    }
  }

  cancel() {
    this.reset();
    this.onStep?.(0);
    this._changed();
  }

  result() {
    const why = 'The Flow deck has a downward laser range sensor (height) and an optical-flow camera that tracks the floor\'s texture (sideways motion); the drone holds position with both. Surface quality 0 means the camera sees no texture: a dirty or scratched lens, a floor that is too plain or too dark, or a failed sensor. Same steps and limits as flow_test.py.';
    const details = this.checks.map(([ok, text]) => [ok ? '✓' : '✗', text]);
    if (this.camera) {
      details.push(['Camera', `surface quality median ${this.camera.squal}, exposure median ${this.camera.shutter}, brightest pixel median ${this.camera.maxRaw}`]);
    }
    if (this.step === 0) return res(this.id, this.title, Status.PENDING, 'Press Start: you hold and move the drone by hand, about 30 s.', [], why);
    if (this.step <= 3) {
      return res(this.id, this.title, Status.RUNNING, this.busy || `Step ${this.step} of 3: ${FLOW_STEPS[this.step]}`, details, why);
    }
    const failed = this.checks.filter(([ok]) => !ok);
    return res(this.id, this.title, failed.length ? Status.FAIL : Status.PASS,
      failed.length ? `NOT working: ${failed.length} check${failed.length > 1 ? 's' : ''} failed (below). Do not fly on it.` : 'Flow deck works. Next: the short hover test.',
      details, why);
  }

  actions() {
    if (this.step === 0 || this.step === 4) return [{ label: this.step ? 'Run again' : 'Start', onClick: () => this.start() }];
    return [
      { label: 'Measure', primary: true, disabled: !!this.busy, onClick: () => this.measure() },
      { label: 'Cancel', disabled: !!this.busy, onClick: () => this.cancel() },
    ];
  }
}

// -------------------------------------------------------------------- LED ring

/** ledring12.c effectsFct index of ledTestEffect (same in 2024.10.2 and 2026.08). */
export const LEDRING_TEST_EFFECT = 8;
const LEDRING_TEST_MS = 6000;

export class LedRingTest {
  constructor(session, onChange) {
    this.session = session;
    this.onChange = onChange;
    this.id = 'ledring';
    this.title = 'LED ring test';
    this.phase = 'pending'; // pending, lighting, ask, pass, fail
    this.note = '';
  }

  async start() {
    const s = this.session;
    if (!s.decks?.find((d) => d.name === 'bcLedRing')?.value) {
      this.phase = 'fail';
      this.note = 'The LED ring driver is not running (deck.bcLedRing = 0): nothing to light.';
      this.onChange?.(this);
      return;
    }
    this.phase = 'lighting';
    this.note = '';
    this.onChange?.(this);
    let before;
    try {
      before = Number(await s.cf.readParam('ring.effect'));
      await s.writeParam('ring.effect', LEDRING_TEST_EFFECT);
      await sleep(LEDRING_TEST_MS);
      this.phase = 'ask';
    } catch (e) {
      this.phase = 'fail';
      this.note = `Could not run the LED test: ${e.message}`;
    } finally {
      if (Number.isFinite(before)) {
        try {
          await s.writeParam('ring.effect', before);
        } catch {
          this.note = `${this.note} The ring may still show the test: set ring.effect back to ${before}.`.trim();
        }
      }
      this.onChange?.(this);
    }
  }

  answer(allLit) {
    this.phase = allLit ? 'pass' : 'fail';
    this.note = allLit ? 'All 12 LEDs showed red, green and blue, and the headlights blinked.' : 'Some LEDs or colours stayed dark.';
    this.onChange?.(this);
  }

  result() {
    const why = 'Runs the firmware\'s own LED test (ledring12.c ledTestEffect): all 12 LEDs red, then green, then blue, over and over, and the two front headlights blink. An LED that stays dark, or never shows one of the colours, has a broken LED or solder joint. Afterwards the ring goes back to the effect it had.';
    const map = {
      pending: [Status.PENDING, 'Press Light test and watch the ring for 6 s.'],
      lighting: [Status.RUNNING, 'Watch the ring: every LED should show red, green and blue in turn, and the headlights blink.'],
      ask: [Status.RUNNING, 'Did every LED show red, green and blue, and did the headlights blink?'],
      pass: [Status.PASS, this.note],
      fail: [Status.FAIL, this.note],
    };
    const [status, summary] = map[this.phase];
    return res(this.id, this.title, status, summary, [], why);
  }

  actions() {
    if (this.phase === 'lighting') return [{ label: 'Lighting…', disabled: true, onClick: () => {} }];
    if (this.phase === 'ask') {
      return [
        { label: 'All lit', primary: true, onClick: () => this.answer(true) },
        { label: 'Some dark', onClick: () => this.answer(false) },
      ];
    }
    return [{ label: this.phase === 'pending' ? 'Light test' : 'Run again', onClick: () => this.start() }];
  }
}

// -------------------------------------------------------------------- polled hand tests

/** A test evaluated every 250 ms while it runs (Multi-ranger, Z-ranger). */
class PolledTest {
  constructor(session, onChange, id, title, intro, evaluate) {
    Object.assign(this, { session, onChange, id, title, intro, evaluate });
    this.t0 = 0;
    this.timer = null;
    this.last = null;
  }

  start() {
    this.stop(false);
    this.t0 = performance.now();
    this.last = this.evaluate(this.session.context(), this.t0, this.t0);
    this.timer = setInterval(() => {
      this.last = this.evaluate(this.session.context(), this.t0, performance.now());
      if (this.last.status !== Status.RUNNING) this.stop(false);
      this.onChange?.(this);
    }, 250);
    this.onChange?.(this);
  }

  stop(notify = true) {
    if (this.timer) clearInterval(this.timer);
    this.timer = null;
    if (this.last?.status === Status.RUNNING) this.last = null;
    if (notify) this.onChange?.(this);
  }

  get running() {
    return !!this.timer;
  }

  result() {
    return this.last ? { ...this.last, id: this.id, title: this.title } : res(this.id, this.title, Status.PENDING, this.intro);
  }

  actions() {
    return [{ label: this.running ? 'Stop' : this.last ? 'Run again' : 'Start', onClick: () => (this.running ? this.stop() : this.start()) }];
  }
}

export function rangerTest(session, onChange) {
  return new PolledTest(session, onChange, 'ranger', 'Multi-ranger test',
    'Press Start, then hold your hand about 5 cm from each of the 5 sensors in turn.', evalRangerTest);
}

/** Z-ranger (no Flow deck): the downward range must follow a lift. */
export function evalZRangerTest(ctx, t0, now) {
  const z = ctx.telemetry.since('range.zrange', t0);
  const span = z.length ? Math.max(...z) - Math.min(...z) : 0;
  const ok = span >= THRESHOLDS.flowHeightSpanMm;
  const details = [['Height sensor', `${ok ? '✓' : '…'} range moved ${Math.round(span)} mm (need ${THRESHOLDS.flowHeightSpanMm})`]];
  const why = 'The Z-ranger measures the height above the floor with a downward laser; it must follow when the drone is lifted.';
  if (ok) return res('zranger', 'Z-ranger test', Status.PASS, 'The height sensor follows', details, why);
  if (now - t0 > THRESHOLDS.flowTimeoutMs) return res('zranger', 'Z-ranger test', Status.FAIL, 'No response from the height sensor', details, why);
  return res('zranger', 'Z-ranger test', Status.RUNNING, 'Lift the drone about 30 cm, then put it down', details, why);
}

export function zRangerTest(session, onChange, deck) {
  return new PolledTest(session, onChange, 'zranger', `${deckLabel(deck)} test`, 'Press Start, then lift the drone about 30 cm and put it down.', evalZRangerTest);
}

// -------------------------------------------------------------------- AI deck (automatic)

/** The AI deck's state: its driver, and whether its ESP32 and GAP8 run their firmware (deck memory). */
export function checkAiDeck(ctx) {
  const title = 'AI deck';
  const why = 'The AI deck has two processors of its own: an ESP32 (Wi-Fi) and a GAP8 (camera and neural networks). The radio cannot see the camera image, but the firmware reports whether each processor started its firmware or sits in its bootloader (deck_memory.c). A processor in its bootloader has no firmware running: reflash the AI deck with cfclient.';
  const started = ctx.decks?.find((d) => d.name === 'bcAI')?.value;
  const mems = (ctx.deckInventory?.deckMemory?.memories ?? []).filter((m) => m.name === 'esp' || m.name === 'gap8');
  const wifi = (ctx.console ?? []).find((l) => /AI-deck will (connect to WiFi|become access point)|Not setting up WiFi/.test(l));
  const label = { esp: 'ESP32 (Wi-Fi)', gap8: 'GAP8 (camera, AI)' };
  const details = mems.map((m) => [label[m.name], m.bootloader ? 'IN BOOTLOADER: no firmware running' : m.started ? 'firmware running' : 'not started']);
  if (wifi) details.push(['Wi-Fi', wifi.replace(/^.*?(AI-deck|Not)/, '$1')]);
  if (!started) return res('aideck', title, Status.FAIL, 'The AI deck driver is not running (deck.bcAI = 0)', details, why);
  if (!mems.length) return res('aideck', title, Status.WARN, 'Driver running; this firmware does not report the processors\' state', details, why);
  const stuck = mems.filter((m) => m.bootloader || !m.started);
  if (stuck.length) return res('aideck', title, Status.FAIL, `${stuck.map((m) => label[m.name]).join(' and ')}: no firmware running. Reflash the AI deck.`, details, why);
  return res('aideck', title, Status.PASS, 'Both processors are running their firmware', details, why);
}

// -------------------------------------------------------------------- the list

/** Decks found on the board (the identity memories, else the drivers' parameters). */
export function decksOnBoard(session) {
  const inv = session.deckInventory?.decks;
  if (inv) return inv.filter((d) => d.ok && d.name).map((d) => d.name);
  return (session.decks ?? []).filter((d) => d.value).map((d) => d.name);
}

/**
 * The tests for the decks on this drone, in a stable order. Decks without a test
 * here are listed by the caller as "no test".
 */
export function testsForDecks(session, onChange) {
  const decks = new Set(decksOnBoard(session));
  const tests = [];
  if (decks.has('bcFlow2')) tests.push(new FlowDeckTest(session, onChange, 'bcFlow2'));
  else if (decks.has('bcFlow')) tests.push(new FlowDeckTest(session, onChange, 'bcFlow'));
  else if (decks.has('bcZRanger2') || decks.has('bcZRanger')) tests.push(zRangerTest(session, onChange, decks.has('bcZRanger2') ? 'bcZRanger2' : 'bcZRanger'));
  if (decks.has('bcMultiranger')) tests.push(rangerTest(session, onChange));
  if (decks.has('bcLedRing')) tests.push(new LedRingTest(session, onChange));
  return tests;
}

/** Decks on the board this page has no functional test for. */
export const TESTED_DECKS = new Set(['bcFlow2', 'bcFlow', 'bcZRanger2', 'bcZRanger', 'bcMultiranger', 'bcLedRing', 'bcAI']);
