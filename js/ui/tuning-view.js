// Tuning tab: the PID cascade as a diagram, one gain table per loop, staged
// changes written to the drone on request, defaults, and tune files.
//
// Nothing is written while editing: changes are staged (highlighted) and the
// pending bar writes them one by one, each confirmed by the drone's echo.

import { $, el, fmtNum, download } from './dom.js';
import { CASCADE, GAIN_KEYS, GAIN_LABEL, bounds, sameValue, exportTune, parseTune, tunedNames } from '../tuning.js';

// Axes edited together when "link" is on: the quadrotor is symmetric in x/y.
const LINKS = { position: ['x', 'y'], velocity: ['vx', 'vy'], attitude: ['roll', 'pitch'], rate: ['roll', 'pitch'] };
const AXIS_LABEL = { x: 'x', y: 'y', z: 'z', vx: 'vx', vy: 'vy', vz: 'vz', roll: 'Roll', pitch: 'Pitch', yaw: 'Yaw' };

export class TuningView {
  /** @param {{onError:(m:string)=>void, onNotice:(m:string)=>void, onCounts:(changed:number, pending:number)=>void}} hooks */
  constructor(hooks) {
    this.hooks = hooks;
    this.session = null;
    this.pending = new Map();
    this.cells = new Map();
    this.linked = { position: true, velocity: true, attitude: true, rate: true };
    this.showFF = false;
    this.busy = false;
    $('btn-apply').addEventListener('click', () => this.apply());
    $('btn-discard').addEventListener('click', () => {
      this.pending.clear();
      this.refreshAll();
    });
    $('btn-reset-all').addEventListener('click', () => this.stageDefaults(CASCADE.map((s) => s.id)));
    $('btn-export').addEventListener('click', () => this.exportFile());
    $('file-import').addEventListener('change', (e) => this.importFile(e.target));
    this._renderCascade();
    this.detach();
  }

  // ------------------------------------------------------------ lifecycle

  attach(session) {
    this.session = session;
    this.pending.clear();
    $('tune-empty').hidden = true;
    for (const id of ['btn-export', 'btn-reset-all']) $(id).disabled = false;
    $('file-import').disabled = false;
    $('lbl-import').removeAttribute('aria-disabled');
    this._renderStages();
    this.refreshAll();
  }

  detach() {
    this.session = null;
    this.pending.clear();
    this.cells.clear();
    $('stages').replaceChildren();
    $('tune-empty').hidden = false;
    for (const id of ['btn-export', 'btn-reset-all']) $(id).disabled = true;
    $('file-import').disabled = true;
    $('lbl-import').setAttribute('aria-disabled', 'true');
    this._updatePendingBar();
    this._renderCascade();
  }

  /** A parameter changed outside this tab (Parameters tab, or the drone itself). */
  onParam(name) {
    if (this.cells.has(name) && !this.pending.has(name)) this._refreshCell(name);
    this._renderCascade();
  }

  // ------------------------------------------------------------ helpers

  _t(name) {
    return this.session?.tune.get(name);
  }

  _ref(name) {
    return this.session?.reference(name);
  }

  _changedCount(names) {
    let n = 0;
    for (const name of names) {
      const t = this._t(name);
      if (t && Number.isFinite(t.def) && !sameValue(t.value, t.def)) n += 1;
    }
    return n;
  }

  _stageNames(stage) {
    const names = [];
    for (const ax of stage.axes) for (const k of GAIN_KEYS) names.push(ax[k]);
    for (const x of stage.extras) names.push(x.name);
    return names.filter((n) => this._t(n));
  }

  // ------------------------------------------------------------ cascade

  _renderCascade() {
    const box = $('cascade');
    const nodes = [el('div', { class: 'cascade-io' }, 'Setpoint')];
    CASCADE.forEach((stage, i) => {
      const changed = this.session ? this._changedCount(this._stageNames(stage)) : 0;
      nodes.push(el('span', { class: 'cascade-arrow', 'aria-hidden': 'true' }, '→'));
      nodes.push(el('button', {
        class: 'cascade-node', type: 'button',
        onclick: () => document.getElementById(`tstage-${stage.id}`)?.scrollIntoView({ behavior: 'smooth', block: 'start' }),
      },
      stage.entry ? el('span', { class: 'entry' }, 'Aerostack2 enters here') : null,
      changed ? el('span', { class: 'badge warn changed-count' }, `${changed} changed`) : null,
      el('b', {}, `${i + 1}. ${stage.title}`),
      el('span', {}, `${stage.rateHz} Hz · ${stage.output}`)));
    });
    nodes.push(el('span', { class: 'cascade-arrow', 'aria-hidden': 'true' }, '→'));
    nodes.push(el('div', { class: 'cascade-io' }, 'Motors M1–M4'));
    box.replaceChildren(...nodes);
  }

  // ------------------------------------------------------------ stages

  _renderStages() {
    this.cells.clear();
    const ffToggle = el('label', { class: 'switch' },
      el('input', {
        type: 'checkbox', checked: this.showFF,
        onchange: (e) => {
          this.showFF = e.target.checked;
          this._renderStages();
          this.refreshAll();
        },
      }), el('span', {}, 'Show feed-forward (FF) terms'));
    const sections = [el('div', { class: 'actions', style: 'margin-bottom:10px' }, ffToggle)];
    for (const stage of CASCADE) {
      const present = this._stageNames(stage);
      if (!present.length) continue;
      const keys = GAIN_KEYS.filter((k) => (k !== 'kff' || this.showFF) && stage.axes.some((ax) => this._t(ax[k])));
      const link = LINKS[stage.id];
      const head = el('div', { class: 'tstage-head' },
        el('h3', {}, `${stage.title} loop`, el('span', { class: 'rate' }, `${stage.rateHz} Hz · ${stage.input} → ${stage.output}`)),
        el('div', { class: 'tstage-tools' },
          link ? el('label', { class: 'switch' },
            el('input', {
              type: 'checkbox', checked: this.linked[stage.id],
              onchange: (e) => { this.linked[stage.id] = e.target.checked; },
            }),
            el('span', {}, `Link ${AXIS_LABEL[link[0]]} and ${AXIS_LABEL[link[1]]}`)) : null,
          el('button', { class: 'btn btn-small', type: 'button', onclick: () => this.stageDefaults([stage.id]) }, 'Stage defaults')));
      const thead = el('thead', {}, el('tr', {}, el('th', {}, ''), ...keys.map((k) => el('th', {}, GAIN_LABEL[k]))));
      const tbody = el('tbody');
      for (const ax of stage.axes) {
        tbody.append(el('tr', {},
          el('td', { class: 'axis' }, AXIS_LABEL[ax.axis] ?? ax.axis),
          ...keys.map((k) => el('td', { 'data-label': GAIN_LABEL[k] }, this._cell(ax[k], stage)))));
      }
      const extras = stage.extras.filter((x) => this._t(x.name));
      sections.push(el('section', { class: 'card tstage', id: `tstage-${stage.id}` },
        head,
        el('p', { class: 'tstage-note' }, stage.note),
        el('table', { class: 'gain-table' }, thead, tbody),
        extras.length ? el('div', { class: 'extras' }, ...extras.map((x) => this._cell(x.name, stage, x))) : null));
    }
    $('stages').replaceChildren(...sections);
  }

  _cell(name, stage, extra = null) {
    const t = this._t(name);
    if (!t) return el('div', { class: 'gain missing', title: 'Not in this firmware' }, el('span', { class: 'muted' }, 'n/a'));
    const b = bounds(name, (n) => this._ref(n));
    const label = extra ? el('span', {}, `${extra.label}${extra.unit ? ` (${extra.unit})` : ''}`) : null;
    const meta = el('div', { class: 'gain-meta' }, el('span', { class: 'def' }), el('span', { class: 'delta' }));
    let input;
    let range = null;
    if (b?.toggle) {
      input = el('input', {
        type: 'checkbox', 'aria-label': name,
        onchange: (e) => this.stage(name, e.target.checked ? 1 : 0, stage),
      });
      const root = el('label', { class: 'gain', title: name }, label, el('span', { class: 'switch' }, input, el('span', {}, 'enabled')), meta);
      this.cells.set(name, { root, input, range, meta, b, toggle: true });
      return root;
    }
    input = el('input', {
      type: 'number', step: 'any', 'aria-label': name, inputmode: 'decimal',
      min: b ? String(b.min) : null, max: b ? String(b.max) : null,
      oninput: (e) => {
        const v = Number(e.target.value);
        const ok = e.target.value !== '' && Number.isFinite(v) && (!b || (v >= b.min && v <= b.max));
        e.target.setAttribute('aria-invalid', String(!ok));
        e.target.title = ok ? '' : (b ? `Allowed: ${fmtNum(b.min)} to ${fmtNum(b.max)}` : 'Not a number');
        if (ok) this.stage(name, v, stage, 'input');
      },
    });
    if (b) {
      range = el('input', {
        type: 'range', min: String(b.min), max: String(b.max), step: String(b.step), 'aria-label': `${name} slider`,
        oninput: (e) => this.stage(name, Number(e.target.value), stage, 'range'),
      });
    }
    const root = el('div', { class: 'gain', title: name }, label, el('div', { class: 'gain-row' }, input), range, meta);
    this.cells.set(name, { root, input, range, meta, b });
    return root;
  }

  /** Stage a new value (and its linked twin). from = which widget the user moved. */
  stage(name, value, stage, from = null) {
    if (this.busy) return;
    this._stageOne(name, value, from);
    const link = stage && LINKS[stage.id];
    if (link && this.linked[stage.id]) {
      for (const ax of stage.axes) {
        for (const k of GAIN_KEYS) {
          if (ax[k] !== name) continue;
          const otherAxis = ax.axis === link[0] ? link[1] : ax.axis === link[1] ? link[0] : null;
          const twin = otherAxis && stage.axes.find((a) => a.axis === otherAxis)?.[k];
          if (twin && this._t(twin)) this._stageOne(twin, value, null);
        }
      }
    }
    this._updatePendingBar();
  }

  _stageOne(name, value, from) {
    const t = this._t(name);
    if (!t) return;
    if (sameValue(value, t.value)) this.pending.delete(name);
    else this.pending.set(name, value);
    this._refreshCell(name, from);
  }

  _refreshCell(name, from = null) {
    const c = this.cells.get(name);
    const t = this._t(name);
    if (!c || !t) return;
    const isPending = this.pending.has(name);
    const v = isPending ? this.pending.get(name) : t.value;
    if (c.toggle) c.input.checked = Number(v) !== 0;
    else {
      if (from !== 'input') {
        c.input.value = fmtNum(v);
        c.input.setAttribute('aria-invalid', 'false');
      }
      if (c.range && from !== 'range') c.range.value = String(v);
    }
    const def = t.def;
    c.root.classList.toggle('pending', isPending);
    c.root.classList.toggle('changed', !isPending && Number.isFinite(def) && !sameValue(t.value, def));
    const [defEl, deltaEl] = c.meta.children;
    if (Number.isFinite(def)) {
      defEl.textContent = `default ${fmtNum(def)}`;
      if (sameValue(v, def)) {
        deltaEl.textContent = '';
        deltaEl.className = 'delta';
      } else {
        deltaEl.textContent = def === 0 ? `${v > 0 ? '+' : ''}${fmtNum(v)}` : `${v > def ? '+' : '−'}${Math.abs(Math.round(((v - def) / def) * 100))} %`;
        deltaEl.className = `delta ${v > def ? 'up' : 'down'}`;
      }
    } else {
      defEl.textContent = `at connect ${fmtNum(t.atConnect)}`;
      deltaEl.textContent = '';
    }
    c.root.title = `${name}${isPending ? ` · staged, drone has ${fmtNum(t.value)}` : ''}`;
  }

  refreshAll() {
    for (const name of this.cells.keys()) this._refreshCell(name);
    this._updatePendingBar();
    this._renderCascade();
  }

  _updatePendingBar() {
    const n = this.pending.size;
    $('pending-bar').hidden = n === 0;
    $('pending-text').textContent = `${n} change${n === 1 ? '' : 's'} staged, not yet on the drone`;
    $('btn-apply').disabled = this.busy;
    $('btn-discard').disabled = this.busy;
    const changed = this.session ? this._changedCount(tunedNames().filter((x) => this._t(x))) : 0;
    this.hooks.onCounts(changed, n);
  }

  stageDefaults(stageIds) {
    if (!this.session) return;
    let staged = 0;
    let unknown = 0;
    for (const stage of CASCADE.filter((s) => stageIds.includes(s.id))) {
      for (const name of this._stageNames(stage)) {
        const t = this._t(name);
        if (!Number.isFinite(t.def)) {
          unknown += 1;
          continue;
        }
        if (!sameValue(t.value, t.def) || this.pending.has(name)) {
          this._stageOne(name, t.def, null);
          staged += 1;
        }
      }
    }
    this._updatePendingBar();
    if (unknown) this.hooks.onNotice(`${unknown} value(s) have no known default on this firmware and were left as they are.`);
    else if (!staged) this.hooks.onNotice('Everything here is already at the firmware default.');
  }

  async apply() {
    if (!this.session || !this.pending.size || this.busy) return;
    this.busy = true;
    this._updatePendingBar();
    const failures = [];
    for (const [name, value] of [...this.pending]) {
      try {
        await this.session.writeParam(name, value);
        this.pending.delete(name);
      } catch (e) {
        failures.push(`${name}: ${e.message}`);
      }
      this._refreshCell(name);
    }
    this.busy = false;
    this.refreshAll();
    if (failures.length) this.hooks.onError(`Not written: ${failures.join('; ')}`);
  }

  // ------------------------------------------------------------ files

  exportFile() {
    if (!this.session) return;
    const values = tunedNames().filter((n) => this._t(n)).map((n) => [n, this._t(n).value]);
    const info = this.session.cf.info;
    const stamp = new Date().toISOString().slice(0, 16).replace(/[:T]/g, '-');
    download(`tune-${(info.deviceType ?? 'crazyflie').replace(/\W+/g, '-').toLowerCase()}-${stamp}.json`,
      exportTune(values, info), 'application/json');
  }

  async importFile(input) {
    const file = input.files?.[0];
    input.value = '';
    if (!file || !this.session) return;
    const { params, problems } = parseTune(await file.text());
    let staged = 0;
    for (const [name, value] of params) {
      if (!this._t(name)) {
        problems.push(`${name}: not on this drone`);
        continue;
      }
      const b = bounds(name, (n) => this._ref(n));
      if (b && (value < b.min || value > b.max)) {
        problems.push(`${name}: ${fmtNum(value)} is outside ${fmtNum(b.min)} to ${fmtNum(b.max)}`);
        continue;
      }
      this._stageOne(name, value, null);
      staged += 1;
    }
    this._updatePendingBar();
    const msg = `${file.name}: ${staged} value${staged === 1 ? '' : 's'} staged for review${problems.length ? `; skipped: ${problems.join('; ')}` : ''}.`;
    (problems.length ? this.hooks.onError : this.hooks.onNotice)(msg);
  }
}
