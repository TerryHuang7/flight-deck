// The swarm card on the Overview: one row per Aerostack2 drone (state, battery, height, pose,
// Land, STOP) and the closest pair. Rows are updated in place: nothing is rebuilt or moves at
// the helper's 10 Hz.

import { $, el } from './dom.js';
import { SWARM, dronePose, isAirborne } from '../swarm.js';

const STATE_TEXT = Object.freeze({
  DISARMED: 'On the ground', LANDED: 'Landed', TAKING_OFF: 'Taking off', FLYING: 'Flying', LANDING: 'Landing', EMERGENCY: 'STOPPED',
});

export class SwarmView {
  /**
   * @param {{onLand: (name: string) => void, onStop: (name: string) => void, onFocus: (name: string|null) => void}} actions
   */
  constructor(actions) {
    this.actions = actions;
    this.rows = new Map(); // name -> {li, chip, state, batt, height, pose, land, stop}
    this.focus = null;
  }

  _row(name) {
    let r = this.rows.get(name);
    if (r) return r;
    const chip = el('span', { class: 'sd-chip', 'aria-hidden': 'true' });
    const state = el('span', { class: 'sd-state' });
    const batt = el('span', { class: 'sd-num' });
    const height = el('span', { class: 'sd-num' });
    const pose = el('span', { class: 'sd-pose' });
    const land = el('button', { class: 'btn sd-land', type: 'button' }, 'Land');
    const stop = el('button', { class: 'btn sd-stop', type: 'button' }, 'STOP');
    const li = el('li', { class: 'swarm-drone', tabindex: '0', 'data-name': name, 'aria-pressed': 'false', title: `Follow ${name} in the 3D view` },
      chip, el('span', { class: 'sd-title' }, el('span', { class: 'sd-name' }, name), state),
      el('span', { class: 'sd-actions' }, land, stop),
      el('span', { class: 'sd-info' }, batt, height, pose));
    land.addEventListener('click', (e) => { e.stopPropagation(); this.actions.onLand(name); });
    stop.addEventListener('click', (e) => { e.stopPropagation(); this.actions.onStop(name); });
    const toggle = () => this.actions.onFocus(this.focus === name ? null : name);
    li.addEventListener('click', toggle);
    li.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        toggle();
      }
    });
    r = { li, chip, state, batt, height, pose, land, stop };
    this.rows.set(name, r);
    return r;
  }

  /**
   * @param {object[]} drones the helper's swarm list
   * @param {{closest, trusted, reason}} sep from separation()
   * @param {(name: string) => string} colorOf
   * @param {string|null} focus
   */
  render(drones, sep, colorOf, focus) {
    this.focus = focus;
    const list = $('swarm-list');
    const names = drones.map((d) => d.name);
    for (const [name, r] of this.rows) {
      if (!names.includes(name)) {
        r.li.remove();
        this.rows.delete(name);
      }
    }
    drones.forEach((d, i) => {
      const r = this._row(d.name);
      if (list.children[i] !== r.li) list.insertBefore(r.li, list.children[i] ?? null);
      r.chip.style.background = colorOf(d.name);
      // waiting: handed to Aerostack2 by Take off all, not reported by it yet
      const lost = !d.active && !d.waiting;
      r.state.textContent = d.waiting ? 'Waiting for Aerostack2' : lost ? `No report ${Math.round(d.infoAge)} s` : STATE_TEXT[d.state] ?? d.state ?? '–';
      r.state.className = `sd-state${lost || d.state === 'EMERGENCY' ? ' bad' : isAirborne(d) ? ' up' : ''}`;
      r.batt.replaceChildren(el('b', {}, Number.isFinite(d.battery) ? d.battery.toFixed(2) : '–'), ' V');
      const p = dronePose(d);
      r.height.replaceChildren(el('b', {}, p ? Math.max(0, p.pos[2]).toFixed(2) : '–'), ' m');
      const stale = !d.pose || !(d.poseAge <= SWARM.poseStaleS);
      r.pose.textContent = !d.pose ? 'no pose' : stale ? `pose ${d.poseAge.toFixed(1)} s old` : 'pose ok';
      r.pose.className = `sd-pose${stale && isAirborne(d) ? ' bad' : ''}`;
      r.land.disabled = !(d.active && (d.state === 'FLYING' || d.state === 'TAKING_OFF'));
      r.stop.disabled = !(d.active && (isAirborne(d) || d.armed));
      r.li.setAttribute('aria-pressed', String(focus === d.name));
      r.li.classList.toggle('focused', focus === d.name);
    });
    $('swarm-count').textContent = `${drones.filter((d) => d.active).length} of ${drones.length}`;
    const out = $('swarm-closest');
    if (!sep.trusted) {
      out.className = 'swarm-closest untrusted';
      out.textContent = sep.reason;
    } else if (!sep.closest) {
      out.className = 'swarm-closest';
      out.textContent = 'Closest pair: fewer than two drones in the air.';
    } else {
      const c = sep.closest;
      const word = { danger: 'TOO CLOSE', warn: 'Close', ok: 'Closest' }[c.level];
      out.className = `swarm-closest ${c.level}`;
      out.replaceChildren(el('b', {}, word), ` ${c.a}–${c.b} `, el('b', { class: 'sd-dist' }, `${c.d.toFixed(2)} m`),
        c.level === 'ok' ? '' : ` (under ${(c.level === 'danger' ? SWARM.dangerM : SWARM.warnM).toFixed(1)} m)`);
    }
  }
}
