// Console tab: the firmware's text output, with problem lines highlighted.

import { $, el } from './dom.js';
import { CONSOLE_PROBLEM } from '../diagnostics.js';

const KEEP = 2000;

export class ConsoleView {
  /** @param {{onCounts:(problems:number, unseen:number)=>void}} hooks */
  constructor(hooks) {
    this.hooks = hooks;
    this.lines = [];
    this.t0 = 0;
    this.unseen = 0;
    this.visible = false;
    $('console-problems').addEventListener('change', () => this.render());
    $('btn-console-clear').addEventListener('click', () => {
      this.lines = [];
      this.render();
    });
    $('btn-console-copy').addEventListener('click', async () => {
      const text = this.lines.map((l) => l.text).join('\n');
      try {
        await navigator.clipboard.writeText(text);
        $('btn-console-copy').textContent = 'Copied ✓';
      } catch {
        $('btn-console-copy').textContent = 'Blocked';
      }
      setTimeout(() => { $('btn-console-copy').textContent = 'Copy'; }, 2000);
    });
  }

  /** A new connection starts: clear, and time lines from now. */
  begin() {
    this.lines = [];
    this.t0 = performance.now();
    this.unseen = 0;
    this.render();
  }

  setVisible(v) {
    this.visible = v;
    if (v) this.unseen = 0;
    this._counts();
  }

  _push(text) {
    const line = { t: (performance.now() - this.t0) / 1000, text, problem: CONSOLE_PROBLEM.test(text) };
    this.lines.push(line);
    if (this.lines.length > KEEP) this.lines.splice(0, this.lines.length - KEEP);
    if (!this.visible) this.unseen += 1;
    return line;
  }

  add(text) {
    const line = this._push(text);
    const box = $('console');
    if ($('console-problems').checked && !line.problem) {
      this._counts();
      return;
    }
    if (box.querySelector('.muted')) box.replaceChildren();
    box.append(this._lineEl(line));
    while (box.childElementCount > KEEP) box.firstElementChild.remove();
    if ($('console-follow').checked) box.scrollTop = box.scrollHeight;
    this._counts();
  }

  _lineEl(line) {
    return el('span', { class: `line${line.problem ? ' problem' : ''}` }, el('span', { class: 'ts' }, `+${line.t.toFixed(1)}s`), line.text);
  }

  render() {
    const box = $('console');
    const only = $('console-problems').checked;
    const shown = this.lines.filter((l) => !only || l.problem);
    box.replaceChildren(...(shown.length ? shown.map((l) => this._lineEl(l))
      : [el('p', { class: 'muted' }, only ? 'No problem lines.' : 'Nothing yet. Text appears here as the drone prints it.')]));
    if ($('console-follow').checked) box.scrollTop = box.scrollHeight;
    this._counts();
  }

  _counts() {
    this.hooks.onCounts(this.lines.filter((l) => l.problem).length, this.unseen);
  }
}
