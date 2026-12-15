// The scan list ("Drones in range"), in both modes. Single: pick one drone (it goes in
// the URI box) or connect to it. Multi: tick the drones to watch and name them; drones
// ticked before stay listed even when this scan did not hear them, so they can be
// unticked. Rows are kept and moved, never rebuilt, so the list does not flicker while
// a scan adds drones, and a name being typed keeps its focus.

import { $, el } from './dom.js';
import { entryFor, uriKey } from '../fleetstore.js';

export class ScanView {
  /**
   * @param {{onPick: (uri: string) => void, onConnect: (uri: string) => void, onTick: (uri: string, on: boolean) => void,
   *   onRename: (uri: string, name: string) => boolean}} actions
   */
  constructor(actions) {
    this.actions = actions;
    this.rows = new Map(); // `${mode}|${uri}` -> row
  }

  _single(hit) {
    const key = `single|${uriKey(hit.uri)}`;
    let r = this.rows.get(key);
    if (r) return r;
    const pick = el('input', { type: 'radio', name: 'scan-pick', class: 'scan-pick', 'aria-label': `Use ${hit.uri}` });
    const name = el('span', { class: 'scan-name' });
    const kind = el('span', { class: 'scan-kind' });
    const connect = el('button', { class: 'btn btn-small btn-primary', type: 'button' }, 'Connect');
    const li = el('li', {}, el('label', { class: 'scan-who' }, pick, name, el('code', {}, hit.uri)), kind, el('span', { class: 'actions' }, connect));
    pick.addEventListener('change', () => pick.checked && this.actions.onPick(hit.uri));
    connect.addEventListener('click', () => this.actions.onConnect(hit.uri));
    r = { li, pick, name, kind, hit };
    this.rows.set(key, r);
    return r;
  }

  _multi(hit) {
    const key = `multi|${uriKey(hit.uri)}`;
    let r = this.rows.get(key);
    if (r) return r;
    const tick = el('input', { type: 'checkbox', class: 'scan-pick', 'aria-label': `Watch ${hit.uri}` });
    const name = el('input', {
      class: 'scan-name-input', type: 'text', spellcheck: 'false', autocomplete: 'off', maxlength: '32',
      'aria-label': `Name (Aerostack2 namespace) of ${hit.uri}`, title: 'Its Aerostack2 namespace, e.g. drone0',
    });
    const kind = el('span', { class: 'scan-kind' });
    const li = el('li', {}, el('label', { class: 'scan-who' }, tick, el('code', {}, hit.uri)), name, kind);
    tick.addEventListener('change', () => this.actions.onTick(hit.uri, tick.checked));
    name.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        name.blur();
      }
    });
    name.addEventListener('change', () => {
      const v = name.value.trim();
      if (!v || !this.actions.onRename(hit.uri, v)) name.value = r.entry?.name ?? '';
    });
    r = { li, tick, name, kind, hit, entry: null };
    this.rows.set(key, r);
    return r;
  }

  /**
   * @param {{multi: boolean, hits: object[], fleet: object[], current: string}} o hits from the scan;
   *   fleet the remembered entries (fleetstore.js); current the URI box
   */
  render({ multi, hits, fleet, current }) {
    const list = $('scan-results');
    const want = [];
    const heard = new Set();
    for (const hit of hits) {
      heard.add(uriKey(hit.uri));
      want.push(multi ? this._multi(hit) : this._single(hit));
    }
    if (multi) {
      for (const e of fleet) {
        if (!heard.has(uriKey(e.uri))) want.push(this._multi({ uri: e.uri, missing: true }));
      }
    }
    want.forEach((r, i) => {
      if (list.children[i] !== r.li) list.insertBefore(r.li, list.children[i] ?? null);
      const h = r.hit;
      const desc = h.missing ? 'not heard in this scan: switched off, or out of range?' : `channel ${h.channel} · ${h.rate} · ${h.kind}`;
      if (multi) {
        const e = entryFor(fleet, h.uri);
        r.entry = e ?? null;
        r.tick.checked = !!e?.selected;
        r.name.hidden = !e;
        if (document.activeElement !== r.name) r.name.value = e?.name ?? '';
        r.kind.textContent = desc;
        r.li.className = `${e?.selected ? 'current' : ''}${h.missing ? ' missing' : ''}`;
      } else {
        const isCurrent = uriKey(h.uri) === uriKey(current);
        r.pick.checked = isCurrent;
        const e = entryFor(fleet, h.uri);
        r.name.textContent = e ? e.name : '';
        r.name.hidden = !e;
        r.kind.textContent = `${desc}${isCurrent ? ' · in the URI box' : ''}`;
        r.li.className = isCurrent ? 'current' : '';
      }
    });
    while (list.children.length > want.length) list.lastElementChild.remove();
  }

  /** Forget every row (a new scan). */
  clear() {
    this.rows.clear();
    $('scan-results').replaceChildren();
  }
}
