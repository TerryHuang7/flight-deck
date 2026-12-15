// Preflight tab: automatic checks, hands-on tests, the setup's checklist, the
// overall verdict and the report. Follows the selected flight setup (setups.js).

import { $, el, download } from './dom.js';
import { Status, overall, reportText, checklistResult, deckLabel } from '../diagnostics.js';
import { testsForDecks, checkAiDeck, decksOnBoard, TESTED_DECKS } from '../decktests.js';

const STATUS_LABEL = { pass: 'PASS', warn: 'WARN', fail: 'FAIL', na: 'N/A', pending: 'NOT RUN', running: 'IN PROGRESS' };
const DECKS_KEY = 'flightdeck.decks.'; // + setup id: the optional decks ticked for that setup

export class Preflight {
  /** @param {{onVerdict:(status:string|null)=>void, onError:(msg:string)=>void}} hooks */
  constructor(hooks) {
    this.hooks = hooks;
    this.session = null;
    this.setup = null;
    this.auto = [];
    this.stale = false;
    this.ticks = {};
    this.checklistCard = null;
    /** One functional test per deck found on the board (decktests.js). */
    this.deckTests = [];
    $('btn-run').addEventListener('click', () => this.run());
    $('btn-copy').addEventListener('click', () => this.copy());
    $('btn-download').addEventListener('click', () => this.download());
    for (const cb of this._deckBoxes()) cb.addEventListener('change', () => this._decksChanged());
  }

  _deckBoxes() {
    return [...document.querySelectorAll('input[name="deck"]')];
  }

  expectedDecks() {
    return this._deckBoxes().filter((cb) => cb.checked).map((cb) => cb.value);
  }

  // ------------------------------------------------------------ setup

  setSetup(setup) {
    const changed = this.setup && this.setup.id !== setup.id;
    this.setup = setup;
    this.ticks[setup.id] ??= setup.checklist.map(() => false);
    this.checklistCard = null;
    const required = new Set(setup.expectedDecks);
    let saved = null;
    try {
      saved = JSON.parse(localStorage.getItem(DECKS_KEY + setup.id) ?? 'null');
    } catch {
      saved = null;
    }
    for (const cb of this._deckBoxes()) {
      const req = required.has(cb.value);
      cb.checked = req || (Array.isArray(saved) && saved.includes(cb.value));
      cb.disabled = req;
      const label = cb.closest('label');
      label.classList.toggle('required', req);
      label.querySelector('small')?.remove();
      if (req) label.append(el('small', {}, ` (needed for ${setup.label})`));
    }
    $('setup-line').replaceChildren('Setup: ', el('b', {}, setup.title), `. ${setup.summary}`);
    if (this.session) {
      this.session.setup = setup;
      this.session.expectedDecks = this.expectedDecks();
    }
    if (changed && this.auto.length) {
      this.auto = [];
      this.stale = true;
    }
    this.render();
  }

  _decksChanged() {
    if (!this.setup) return;
    const required = new Set(this.setup.expectedDecks);
    try {
      localStorage.setItem(DECKS_KEY + this.setup.id, JSON.stringify(this.expectedDecks().filter((d) => !required.has(d))));
    } catch {
      // Not remembered.
    }
    if (this.session) this.session.expectedDecks = this.expectedDecks();
  }

  // ------------------------------------------------------------ lifecycle

  attach(session) {
    this.session = session;
    session.setup = this.setup;
    session.expectedDecks = this.expectedDecks();
    this.auto = [];
    this.stale = false;
    if (this.setup) this.ticks[this.setup.id] = this.setup.checklist.map(() => false);
    this.checklistCard = null;
    this._buildDeckTests();
    $('btn-run').disabled = false;
    $('btn-run').textContent = 'Run diagnosis';
    this.render();
  }

  detach() {
    for (const t of this.deckTests) t.stop?.(false);
    this.deckTests = [];
    this.session = null;
    $('btn-run').disabled = true;
    this.render();
  }

  async run() {
    if (!this.session) return;
    this.session.setup = this.setup;
    this.session.expectedDecks = this.expectedDecks();
    $('btn-run').disabled = true;
    this._progress(0, 'Measuring at rest… keep the drone still');
    try {
      this.auto = await this.session.runAutoChecks((f) => this._progress(f));
      this.stale = false;
    } catch (e) {
      this.hooks.onError(`Diagnosis failed: ${e.message}`);
    } finally {
      this._progress(null);
      $('btn-run').disabled = !this.session?.connected;
      $('btn-run').textContent = 'Run again';
      this.render();
    }
  }

  _progress(fraction, label) {
    const p = $('run-progress');
    p.hidden = fraction === null;
    if (fraction === null) return;
    p.querySelector('.progress-bar').style.width = `${Math.round(fraction * 100)}%`;
    if (label) p.querySelector('.progress-label').textContent = label;
  }

  // ------------------------------------------------------------ deck tests

  _buildDeckTests() {
    for (const t of this.deckTests) t.stop?.(false);
    this.deckTests = this.session ? testsForDecks(this.session, () => this.render()) : [];
    // The demo's simulated student does what the Flow deck test asks.
    for (const t of this.deckTests) if (t.id === 'flow') t.onStep = (step) => this.hooks.onFlowStep?.(step);
  }

  /** A polled hands-on test is running (the demo's simulated student acts only then). */
  guidedRunning() {
    return this.deckTests.some((t) => t.running);
  }

  /** Start one deck test by id ('flow', 'ranger', 'ledring', 'zranger'), e.g. from ?guided=1. */
  startGuided(id) {
    if (!this.session?.connected) return;
    this.deckTests.find((t) => t.id === id)?.start();
  }

  /** Results of the deck tests, the AI deck's state, and decks with no test here. */
  _deckResults() {
    if (!this.session) return [];
    const onBoard = decksOnBoard(this.session);
    const out = this.deckTests.map((t) => t.result());
    if (onBoard.includes('bcAI')) out.push(checkAiDeck(this.session.context()));
    return out;
  }

  _untestedDecks() {
    return this.session ? decksOnBoard(this.session).filter((d) => !TESTED_DECKS.has(d)) : [];
  }

  _checklist() {
    return checklistResult(this.setup, this.ticks[this.setup?.id] ?? []);
  }

  all() {
    return [...this.auto, ...this._deckResults(), ...(this.setup ? [this._checklist()] : [])];
  }

  // ------------------------------------------------------------ rendering

  _card(r, actions = null) {
    const kv = el('dl', { class: 'kv' });
    for (const [k, v] of r.details) kv.append(el('dt', {}, k), el('dd', {}, v));
    return el('article', { class: `dcard ${r.status}` },
      el('div', { class: 'dcard-top' }, el('h4', {}, r.title), el('span', { class: `badge ${r.status}` }, STATUS_LABEL[r.status])),
      el('p', { class: 'summary' }, r.summary),
      r.details.length ? kv : null,
      actions,
      r.why ? el('details', {}, el('summary', {}, 'Why this matters'), el('p', {}, r.why)) : null);
  }

  _actions(test) {
    const buttons = test.actions().map((a) => {
      const b = el('button', { class: `btn btn-small${a.primary ? ' btn-primary' : ''}`, type: 'button', onclick: a.onClick }, a.label);
      b.disabled = !!a.disabled || !this.session?.connected;
      return b;
    });
    return el('div', { class: 'actions' }, ...buttons);
  }

  /** Built once per setup and updated in place, so ticking keeps keyboard focus. */
  _checklistEl() {
    const s = this.setup;
    if (!this.checklistCard) {
      const ticks = this.ticks[s.id];
      const badge = el('span', { class: 'badge' });
      const summary = el('p', { class: 'summary' });
      const card = el('article', { class: 'dcard' },
        el('div', { class: 'dcard-top' }, el('h4', {}, `${s.label} checklist`), badge),
        summary,
        el('ul', { class: 'checklist' }, ...s.checklist.map((text, i) => el('li', {},
          el('label', {},
            el('input', {
              type: 'checkbox', checked: ticks[i],
              onchange: (e) => {
                ticks[i] = e.target.checked;
                this._updateChecklist();
                this._renderOverall();
              },
            }),
            el('span', {}, text))))),
        el('details', {}, el('summary', {}, 'Why this matters'),
          el('p', {}, 'Things only a person can check: the page cannot see Motive or the floor. They go into the report, so the next team knows what was confirmed.')));
      this.checklistCard = { card, badge, summary };
    }
    this._updateChecklist();
    return this.checklistCard.card;
  }

  _updateChecklist() {
    if (!this.checklistCard) return;
    const r = this._checklist();
    const { card, badge, summary } = this.checklistCard;
    card.className = `dcard ${r.status}`;
    badge.className = `badge ${r.status}`;
    badge.textContent = r.status === Status.PASS ? 'DONE' : 'TO DO';
    summary.textContent = r.summary;
  }

  render() {
    $('cards').replaceChildren(...this.auto.map((r) => this._card(r)));
    if (!this.auto.length) {
      $('cards').append(el('div', { class: 'empty' }, this.stale
        ? 'The setup changed: run the diagnosis again.'
        : this.session ? 'Press Run diagnosis to check this drone.'
          : 'Connect a drone (or start the demo), then run the diagnosis.'));
    }
    const deckCards = this.deckTests.map((t) => this._card(t.result(), this._actions(t)));
    if (this.session && decksOnBoard(this.session).includes('bcAI')) deckCards.push(this._card(checkAiDeck(this.session.context())));
    for (const d of this._untestedDecks()) {
      deckCards.push(this._card({ title: deckLabel(d), status: Status.NA, summary: 'Found on the board. No functional test for this deck here yet.', details: [], why: '' }));
    }
    if (!deckCards.length) {
      deckCards.push(el('div', { class: 'empty' }, this.session ? 'No decks found on this drone.' : 'Connect a drone to test its decks.'));
    }
    $('guided').replaceChildren(...deckCards, ...(this.setup ? [this._checklistEl()] : []));
    this._renderOverall();
  }

  _renderOverall() {
    const o = $('overall');
    if (!this.auto.length) {
      o.hidden = true;
      $('btn-copy').disabled = true;
      $('btn-download').disabled = true;
      this.hooks.onVerdict(null);
      return;
    }
    const all = this.all();
    const status = overall(all);
    const notRun = all.filter((r) => r.status === Status.PENDING).length;
    const fails = all.filter((r) => r.status === Status.FAIL).map((r) => r.title);
    const warns = all.filter((r) => r.status === Status.WARN).map((r) => r.title);
    const text = status === Status.FAIL ? `Do not fly. Fix: ${fails.join(', ')}.`
      : status === Status.WARN ? `Flyable with care. Review: ${warns.join(', ')}.`
        : 'All checks passed.';
    o.className = `overall ${status}`;
    o.hidden = false;
    o.replaceChildren(
      el('span', { class: 'big' }, STATUS_LABEL[status]),
      el('span', { class: 'overall-text' }, `${text}${notRun ? ` ${notRun} hands-on check${notRun > 1 ? 's' : ''} still to do.` : ''}`),
    );
    $('btn-copy').disabled = false;
    $('btn-download').disabled = false;
    this.hooks.onVerdict(status);
  }

  report() {
    const info = this.session?.cf?.info ?? {};
    return reportText(this.all(), {
      date: new Date().toLocaleString(),
      device: info.deviceType,
      firmware: info.firmware,
      uri: this.session?.uri ?? $('uri').value,
      setup: this.setup?.title,
    });
  }

  async copy() {
    const text = this.report();
    const btn = $('btn-copy');
    try {
      await navigator.clipboard.writeText(text);
      btn.textContent = 'Copied ✓';
    } catch {
      // Clipboard blocked: show the report as selectable text instead.
      $('cards').before(el('pre', { class: 'report' }, text));
      btn.textContent = 'Shown above';
    }
    setTimeout(() => { btn.textContent = 'Copy report'; }, 2500);
  }

  download() {
    const stamp = new Date().toISOString().slice(0, 16).replace(/[:T]/g, '-');
    download(`preflight-${this.setup?.id ?? 'drone'}-${stamp}.txt`, this.report());
  }
}

