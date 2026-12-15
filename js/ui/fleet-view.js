// The fleet card (Multi mode, Overview): one row per drone the page watches on its own
// Crazyradio (fleet.js): name (its Aerostack2 namespace, editable), state, battery, link,
// attitude, Identify, and STOP when something else has it armed or flying. Rows are
// updated in place and keyed by radio URI, so a rename keeps the row and its focus.

import { $, el } from './dom.js';
import { THRESHOLDS } from '../diagnostics.js';
import { memberStatus, isUp } from '../fleet.js';

const fmt = (v, d = 1) => (Number.isFinite(v) ? v.toFixed(d) : '–');

export class FleetView {
  /**
   * @param {{onFocus: (name: string|null) => void, onIdentify: (name: string) => void, onStop: (name: string) => void,
   *   onRetry: (name: string) => void, onRename: (uri: string, name: string) => boolean}} actions
   */
  constructor(actions) {
    this.actions = actions;
    this.rows = new Map(); // uri -> row elements
    this.focus = null;
  }

  _row(m) {
    let r = this.rows.get(m.uri);
    if (r) return r;
    const chip = el('span', { class: 'sd-chip', 'aria-hidden': 'true' });
    const name = el('input', {
      class: 'sd-name sd-name-input', type: 'text', spellcheck: 'false', autocomplete: 'off', maxlength: '32',
      'aria-label': `Name (Aerostack2 namespace) of ${m.uri}`, title: 'Its Aerostack2 namespace: click to rename',
    });
    const state = el('span', { class: 'sd-state' });
    const batt = el('span', { class: 'sd-num' });
    const link = el('span', { class: 'sd-num' });
    const att = el('span', { class: 'sd-pose' });
    const identify = el('button', { class: 'btn sd-identify', type: 'button', title: 'Blink its LEDs for 4 s, to find it in the room' }, 'Identify');
    const retry = el('button', { class: 'btn', type: 'button', hidden: true }, 'Retry');
    const stop = el('button', { class: 'btn sd-stop', type: 'button', hidden: true, title: 'Emergency stop: motors off, locked until it is power-cycled' }, 'STOP');
    const li = el('li', { class: 'swarm-drone fleet-drone', tabindex: '0', 'data-uri': m.uri, 'aria-pressed': 'false' },
      chip, el('span', { class: 'sd-title' }, name, state),
      el('span', { class: 'sd-actions' }, identify, retry, stop),
      el('span', { class: 'sd-info' }, batt, link, att));
    r = { li, chip, name, state, batt, link, att, identify, retry, stop, m };
    const nameNow = () => r.m.name;
    identify.addEventListener('click', (e) => {
      e.stopPropagation();
      this.actions.onIdentify(nameNow());
    });
    stop.addEventListener('click', (e) => {
      e.stopPropagation();
      this.actions.onStop(nameNow());
    });
    retry.addEventListener('click', (e) => {
      e.stopPropagation();
      this.actions.onRetry(nameNow());
    });
    // Renaming: typing must not follow the drone or trigger the row.
    name.addEventListener('click', (e) => e.stopPropagation());
    name.addEventListener('keydown', (e) => {
      e.stopPropagation();
      if (e.key === 'Enter') name.blur();
      if (e.key === 'Escape') {
        name.value = nameNow();
        name.blur();
      }
    });
    name.addEventListener('change', () => {
      const v = name.value.trim();
      if (v === nameNow()) return;
      if (!this.actions.onRename(r.m.uri, v)) name.value = nameNow();
    });
    const toggle = () => this.actions.onFocus(this.focus === nameNow() ? null : nameNow());
    li.addEventListener('click', toggle);
    li.addEventListener('keydown', (e) => {
      if (e.key === 'Enter' && e.target === li) {
        e.preventDefault();
        toggle();
      }
    });
    this.rows.set(m.uri, r);
    return r;
  }

  /**
   * @param {object[]} members the fleet session's members
   * @param {{colorOf: (name: string) => string, focus: string|null, now?: number}} o
   */
  render(members, { colorOf, focus, now = performance.now() }) {
    this.focus = focus;
    const list = $('fleet-list');
    const uris = new Set(members.map((m) => m.uri));
    for (const [uri, r] of this.rows) {
      if (!uris.has(uri)) {
        r.li.remove();
        this.rows.delete(uri);
      }
    }
    members.forEach((m, i) => {
      const r = this._row(m);
      r.m = m;
      if (list.children[i] !== r.li) list.insertBefore(r.li, list.children[i] ?? null);
      r.chip.style.background = colorOf(m.name);
      if (document.activeElement !== r.name && r.name.value !== m.name) r.name.value = m.name;
      const st = memberStatus(m, now);
      r.state.textContent = st.text;
      r.state.className = `sd-state ${st.level === 'bad' ? 'bad' : st.level === 'ok' ? 'up' : ''}`;
      r.state.title = m.error ?? (m.decks?.length ? `Decks: ${m.decks.join(', ')}` : '');
      const live = m.state === 'live';
      const v = m.values ?? {};
      const vbat = v['pm.vbat'];
      r.batt.replaceChildren(el('b', {}, fmt(vbat, 2)), ' V');
      r.batt.className = `sd-num${Number.isFinite(vbat) && vbat < THRESHOLDS.batteryFailV ? ' bad' : ''}`;
      const q = live ? Math.round(m.link.stats.linkQuality * 100) : null;
      r.link.replaceChildren(el('b', {}, q === null ? '–' : String(q)), ' % link');
      r.att.textContent = live ? `roll ${fmt(v['stabilizer.roll'])}° · pitch ${fmt(v['stabilizer.pitch'])}°` : (m.uri.split('/').pop());
      r.identify.disabled = !live || !!m.identifying || !m.cf?.hasParam('led.bitmask');
      r.identify.textContent = m.identifying ? 'Blinking…' : 'Identify';
      r.retry.hidden = !['failed', 'lost'].includes(m.state);
      r.stop.hidden = !(live && isUp(m));
      r.li.classList.toggle('blinking', !!m.identifying);
      r.li.classList.toggle('focused', focus === m.name);
      r.li.setAttribute('aria-pressed', String(focus === m.name));
      r.li.title = `${m.uri}${m.info?.deviceType ? ` · ${m.info.deviceType}` : ''}${m.info?.firmware ? `, firmware ${m.info.firmware}` : ''}`;
    });
    const live = members.filter((m) => m.state === 'live');
    $('fleet-count').textContent = `${live.length} of ${members.length}`;
    const sum = $('fleet-summary');
    const busy = members.find((m) => m.state === 'connecting');
    const batts = live.filter((m) => Number.isFinite(m.values['pm.vbat'])).sort((a, b) => a.values['pm.vbat'] - b.values['pm.vbat']);
    const up = live.filter(isUp);
    sum.className = `swarm-closest${up.length ? ' danger' : batts[0] && batts[0].values['pm.vbat'] < THRESHOLDS.batteryFailV ? ' warn' : ''}`;
    if (up.length) {
      sum.replaceChildren(el('b', {}, `${up.map((m) => m.name).join(', ')} ${up.length === 1 ? 'is' : 'are'} armed or flying`),
        ' (not by Flight Deck). STOP is on its row; Space is STOP ALL.');
    } else if (busy) {
      sum.replaceChildren('Connecting ', el('b', {}, busy.name), ` (${busy.uri})…`);
    } else if (batts.length) {
      const low = batts[0];
      sum.replaceChildren('Lowest battery: ', el('b', {}, low.name), ' ', el('b', { class: 'sd-dist' }, `${low.values['pm.vbat'].toFixed(2)} V`),
        low.values['pm.vbat'] < THRESHOLDS.batteryFailV ? ': charge it before flying.' : '.');
    } else {
      sum.textContent = live.length ? 'Waiting for telemetry…' : 'No drone answered yet.';
    }
  }

  clear() {
    for (const r of this.rows.values()) r.li.remove();
    this.rows.clear();
    this.focus = null;
  }
}
