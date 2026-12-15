// Parameters tab: every parameter in the drone's TOC, filterable, with values
// read on request. Writing is limited by safety.paramWriteRule: controller gains
// for everyone, other non-locked parameters in instructor mode, locked never.

import { $, el, fmtNum } from './dom.js';
import { paramWriteRule } from '../safety.js';
import { sameValue } from '../tuning.js';

export class ParamsView {
  /** @param {{onError:(m:string)=>void, onNotice:(m:string)=>void}} hooks */
  constructor(hooks) {
    this.hooks = hooks;
    this.session = null;
    this.rows = [];
    this.valuesRead = false;
    $('param-search').addEventListener('input', () => this.render());
    $('param-group').addEventListener('change', () => this.render());
    $('btn-readall').addEventListener('click', () => this.readAll());
    $('instructor').addEventListener('change', (e) => this.setInstructor(e.target));
  }

  attach(session) {
    this.session = session;
    this.valuesRead = false;
    session.setInstructorMode($('instructor').checked);
    const els = [...session.cf.paramToc.byName.values()].sort((a, b) => a.fullName.localeCompare(b.fullName));
    this.rows = els;
    const groups = [...new Set(els.map((e) => e.group))].sort();
    $('param-group').replaceChildren(el('option', { value: '' }, `All groups (${groups.length})`),
      ...groups.map((g) => el('option', { value: g }, g)));
    $('btn-readall').disabled = false;
    this.render();
  }

  detach() {
    this.session = null;
    this.rows = [];
    $('btn-readall').disabled = true;
    $('param-count').textContent = '';
    $('ptable').tBodies[0].replaceChildren(el('tr', {}, el('td', { colspan: '5', class: 'empty' }, 'Connect a drone to list its parameters.')));
  }

  setInstructor(box) {
    if (this.session?.flight.active) {
      // confirm() would block the page, and with it the hover setpoints.
      box.checked = !box.checked;
      return;
    }
    if (box.checked) {
      const ok = window.confirm('Instructor mode lets you write parameters other than controller gains, and lifts the tuning range limits.\n\n'
        + 'Motor, motor-test, idle-thrust, battery-limit and safety-supervisor parameters stay locked.\n'
        + 'Changes last until the drone is switched off.\n\nTurn instructor mode on?');
      if (!ok) {
        box.checked = false;
        return;
      }
    }
    this.session?.setInstructorMode(box.checked);
    this.render();
  }

  async readAll() {
    if (!this.session) return;
    const names = this.rows.map((e) => e.fullName);
    const p = $('readall-progress');
    p.hidden = false;
    $('btn-readall').disabled = true;
    const bar = p.querySelector('.progress-bar');
    const label = p.querySelector('.progress-label');
    try {
      const { failed } = await this.session.cf.readParams(names, (n, total) => {
        bar.style.width = `${Math.round((n / total) * 100)}%`;
        label.textContent = `Reading ${n} / ${total}`;
      });
      this.valuesRead = true;
      if (failed.length) this.hooks.onError(`Could not read ${failed.length} parameter(s): ${failed.slice(0, 5).join(', ')}${failed.length > 5 ? '…' : ''}`);
    } catch (e) {
      this.hooks.onError(`Reading parameters failed: ${e.message}`);
    } finally {
      p.hidden = true;
      $('btn-readall').disabled = !this.session;
      $('btn-readall').textContent = 'Read again';
      this.render();
    }
  }

  /** A value changed (read, written or updated by the drone). Re-rendered at most every 200 ms. */
  onParam() {
    if (this._renderTimer) return;
    this._renderTimer = setTimeout(() => {
      this._renderTimer = null;
      // Do not replace the table under someone typing a new value.
      const a = document.activeElement;
      if (a?.tagName === 'INPUT' && $('ptable').contains(a)) this.onParam();
      else this.render();
    }, 200);
  }

  render() {
    const body = $('ptable').tBodies[0];
    if (!this.session) return;
    const q = $('param-search').value.trim().toLowerCase();
    const g = $('param-group').value;
    const mode = this.session.cf.writeMode;
    const values = this.session.cf.paramValues;
    const shown = this.rows.filter((e) => (!g || e.group === g) && (!q || e.fullName.toLowerCase().includes(q)));
    $('param-count').textContent = `${shown.length} of ${this.rows.length}`;
    const rows = shown.slice(0, 600).map((e) => {
      const rule = paramWriteRule(e, mode);
      const has = values.has(e.fullName);
      const value = values.get(e.fullName);
      const t = this.session.tune.get(e.fullName);
      const changed = t && Number.isFinite(t.def) && !sameValue(t.value, t.def);
      let valueCell;
      if (rule.ok && has) {
        const input = el('input', { type: 'number', step: 'any', value: fmtNum(value), 'aria-label': `New value for ${e.fullName}` });
        const btn = el('button', {
          class: 'btn btn-small', type: 'button',
          onclick: async () => {
            const v = Number(input.value);
            if (input.value === '' || !Number.isFinite(v)) {
              this.hooks.onError(`${e.fullName}: not a number`);
              return;
            }
            btn.disabled = true;
            try {
              const stored = await this.session.writeParam(e.fullName, v);
              this.hooks.onNotice(`${e.fullName} = ${fmtNum(stored)} (confirmed by the drone; lasts until it is switched off)`);
            } catch (err) {
              this.hooks.onError(`${e.fullName}: ${err.message}`);
            } finally {
              btn.disabled = false;
              this.render();
            }
          },
        }, 'Write');
        valueCell = el('td', { class: 'num' }, el('span', { class: 'actions', style: 'justify-content:flex-end' }, input, btn));
      } else {
        valueCell = el('td', { class: 'num' }, has ? fmtNum(value) : '·');
      }
      const access = e.readOnly ? el('span', { class: 'access' }, 'read-only')
        : rule.locked ? el('span', { class: 'access locked', title: rule.why }, '🔒 locked')
          : rule.ok ? el('span', { class: 'access rw' }, 'writable')
            : el('span', { class: 'access', title: rule.why }, 'instructor');
      return el('tr', { 'data-name': e.fullName, class: changed ? 'changed' : null },
        el('td', {}, e.group), el('td', { class: 'name' }, e.name), el('td', { class: 'muted' }, e.ctype ?? '?'),
        valueCell, el('td', {}, access));
    });
    if (shown.length > 600) rows.push(el('tr', {}, el('td', { colspan: '5', class: 'empty' }, `${shown.length - 600} more: narrow the filter.`)));
    if (!shown.length) rows.push(el('tr', {}, el('td', { colspan: '5', class: 'empty' }, 'No parameter matches.')));
    body.replaceChildren(...rows);
  }
}
