// Live strip chart for telemetry: the last N seconds of a few series on one
// shared axis, drawn on a canvas. Follows the dataviz rules used across the page:
// 2px lines, solid hairline grid, one y-axis, a legend with live values (which is
// also the chart's text equivalent), and a crosshair tooltip listing every series
// at the hovered time. Labels are set with textContent only.

const PAD = { l: 44, r: 10, t: 8, b: 22 };

function niceStep(span, target = 4) {
  const raw = span / target;
  const pow = 10 ** Math.floor(Math.log10(raw));
  const n = raw / pow;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * pow;
}

function fmtTick(v, step) {
  const decimals = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  return v.toFixed(Math.min(decimals, 3));
}

/** First index with t >= t0 in a time-sorted [[t, v], ...] array. */
function lowerBound(arr, t0) {
  let lo = 0;
  let hi = arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (arr[mid][0] < t0) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

export class StripChart {
  /**
   * @param {HTMLElement} root element to fill
   * @param {object} o
   * @param {{key:string,label:string,color:string}[]} o.series color = CSS custom property name
   * @param {string} o.unit
   * @param {number} [o.windowS] seconds shown
   * @param {number} [o.minSpan] smallest y range, so rest noise is not magnified
   * @param {(v:number)=>string} [o.format]
   * @param {number} [o.scale] multiply raw values (e.g. 0.001 for mm -> m)
   */
  constructor(root, o) {
    this.root = root;
    this.o = { windowS: 10, minSpan: 1, format: (v) => v.toFixed(2), scale: 1, ...o };
    this.source = null;
    this.paused = false;
    this.pausedAt = 0;
    this.hoverX = null;
    this.range = null;
    root.classList.add('strip');
    this.legend = document.createElement('div');
    this.legend.className = 'strip-legend';
    this.items = this.o.series.map((s) => {
      const item = document.createElement('span');
      item.className = 'strip-key';
      const key = document.createElement('i');
      key.style.background = `var(${s.color})`;
      const label = document.createElement('span');
      label.className = 'strip-label';
      label.textContent = s.label;
      const value = document.createElement('b');
      value.textContent = '–';
      item.append(key, label, value);
      this.legend.append(item);
      return { item, value };
    });
    const unit = document.createElement('span');
    unit.className = 'strip-unit';
    unit.textContent = this.o.unit;
    this.legend.append(unit);
    this.plot = document.createElement('div');
    this.plot.className = 'strip-plot';
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('role', 'img');
    this.canvas.setAttribute('aria-label', `${this.o.title ?? ''} chart, last ${this.o.windowS} seconds. Current values are in the legend.`);
    this.tip = document.createElement('div');
    this.tip.className = 'strip-tip';
    this.tip.hidden = true;
    this.plot.append(this.canvas, this.tip);
    root.append(this.legend, this.plot);
    this.ctx = this.canvas.getContext('2d');
    this.colors = {};
    this.readTheme();
    this.plot.addEventListener('pointermove', (e) => {
      const r = this.canvas.getBoundingClientRect();
      this.hoverX = e.clientX - r.left;
    });
    this.plot.addEventListener('pointerleave', () => {
      this.hoverX = null;
      this.tip.hidden = true;
    });
    this._ro = new ResizeObserver(() => this._resize());
    this._ro.observe(this.plot);
  }

  readTheme() {
    const cs = getComputedStyle(this.root);
    for (const s of this.o.series) this.colors[s.key] = cs.getPropertyValue(s.color).trim() || '#888';
    this.ink = cs.getPropertyValue('--text-secondary').trim() || '#888';
    this.grid = cs.getPropertyValue('--grid').trim() || 'rgba(128,128,128,0.2)';
    this.baseline = cs.getPropertyValue('--baseline').trim() || 'rgba(128,128,128,0.45)';
  }

  setSource(telemetry) {
    this.source = telemetry;
    this.range = null;
  }

  setPaused(p) {
    this.paused = p;
    this.pausedAt = performance.now();
  }

  _resize() {
    const r = this.plot.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.canvas.width = Math.max(1, Math.round(r.width * dpr));
    this.canvas.height = Math.max(1, Math.round(r.height * dpr));
    this.dpr = dpr;
    this.render(performance.now());
  }

  render(nowMs) {
    const { ctx, canvas, o } = this;
    const dpr = this.dpr || 1;
    const W = canvas.width / dpr;
    const H = canvas.height / dpr;
    if (W < 10 || H < 10) return;
    const now = this.paused ? this.pausedAt : nowMs;
    const t0 = now - o.windowS * 1000;

    // Visible data per series.
    const vis = o.series.map((s) => {
      const arr = this.source?.series.get(s.key) ?? [];
      const i = Math.max(0, lowerBound(arr, t0) - 1);
      return arr.slice(i).filter(([t]) => t <= now);
    });
    let lo = Infinity;
    let hi = -Infinity;
    for (const d of vis) {
      for (const [, v] of d) {
        const x = v * o.scale;
        if (x < lo) lo = x;
        if (x > hi) hi = x;
      }
    }
    if (!Number.isFinite(lo)) {
      lo = -o.minSpan / 2;
      hi = o.minSpan / 2;
    }
    if (hi - lo < o.minSpan) {
      const mid = (hi + lo) / 2;
      lo = mid - o.minSpan / 2;
      hi = mid + o.minSpan / 2;
    }
    const padY = (hi - lo) * 0.12;
    const want = [lo - padY, hi + padY];
    // Ease the axis so it does not jump at every sample.
    if (!this.range) this.range = want;
    else {
      const k = 0.15;
      this.range = [this.range[0] + (want[0] - this.range[0]) * k, this.range[1] + (want[1] - this.range[1]) * k];
      if (want[0] < this.range[0]) this.range[0] = want[0];
      if (want[1] > this.range[1]) this.range[1] = want[1];
    }
    const [y0, y1] = this.range;

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    const pw = W - PAD.l - PAD.r;
    const ph = H - PAD.t - PAD.b;
    const X = (t) => PAD.l + ((t - t0) / (o.windowS * 1000)) * pw;
    const Y = (v) => PAD.t + (1 - (v - y0) / (y1 - y0)) * ph;

    // Grid and y ticks.
    const step = niceStep(y1 - y0);
    ctx.font = '500 11.5px Barlow, system-ui, sans-serif';
    ctx.textBaseline = 'middle';
    ctx.lineWidth = 1;
    for (let v = Math.ceil(y0 / step) * step; v <= y1; v += step) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.strokeStyle = Math.abs(v) < step / 1e6 ? this.baseline : this.grid;
      ctx.beginPath();
      ctx.moveTo(PAD.l, y);
      ctx.lineTo(W - PAD.r, y);
      ctx.stroke();
      ctx.fillStyle = this.ink;
      ctx.textAlign = 'right';
      ctx.fillText(fmtTick(Math.abs(v) < step / 1e6 ? 0 : v, step), PAD.l - 6, y);
    }
    // x labels: seconds before now.
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    const xs = o.windowS <= 10 ? 2 : 5;
    for (let s = 0; s <= o.windowS; s += xs) {
      const x = X(now - s * 1000);
      ctx.fillText(s === 0 ? (this.paused ? 'paused' : 'now') : `−${s} s`, Math.min(Math.max(x, PAD.l + 12), W - PAD.r - 14), H - 6);
    }

    // Series lines.
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.save();
    ctx.beginPath();
    ctx.rect(PAD.l, PAD.t - 2, pw, ph + 4);
    ctx.clip();
    o.series.forEach((s, i) => {
      const d = vis[i];
      if (d.length < 2) return;
      ctx.strokeStyle = this.colors[s.key];
      ctx.beginPath();
      d.forEach(([t, v], j) => (j ? ctx.lineTo(X(t), Y(v * o.scale)) : ctx.moveTo(X(t), Y(v * o.scale))));
      ctx.stroke();
    });
    ctx.restore();

    // Legend values (latest sample).
    o.series.forEach((s, i) => {
      const d = vis[i];
      this.items[i].value.textContent = d.length ? o.format(d[d.length - 1][1] * o.scale) : '–';
    });

    // Crosshair + tooltip.
    if (this.hoverX !== null && this.hoverX >= PAD.l && this.hoverX <= W - PAD.r) {
      const t = t0 + ((this.hoverX - PAD.l) / pw) * o.windowS * 1000;
      ctx.strokeStyle = this.baseline;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(Math.round(this.hoverX) + 0.5, PAD.t);
      ctx.lineTo(Math.round(this.hoverX) + 0.5, PAD.t + ph);
      ctx.stroke();
      this.tip.replaceChildren();
      const head = document.createElement('div');
      head.className = 'strip-tip-time';
      head.textContent = `${((now - t) / 1000).toFixed(1)} s ago`;
      this.tip.append(head);
      o.series.forEach((s, i) => {
        const d = vis[i];
        if (!d.length) return;
        const j = Math.min(d.length - 1, lowerBound(d, t));
        const near = j > 0 && Math.abs(d[j - 1][0] - t) < Math.abs(d[j][0] - t) ? d[j - 1] : d[j];
        const row = document.createElement('div');
        row.className = 'strip-tip-row';
        const key = document.createElement('i');
        key.style.background = this.colors[s.key];
        const val = document.createElement('b');
        val.textContent = `${o.format(near[1] * o.scale)} ${o.unit}`;
        const lab = document.createElement('span');
        lab.textContent = s.label;
        row.append(key, val, lab);
        this.tip.append(row);
        ctx.fillStyle = this.colors[s.key];
        ctx.beginPath();
        ctx.arc(X(near[0]), Y(near[1] * o.scale), 4, 0, 2 * Math.PI);
        ctx.fill();
      });
      this.tip.hidden = false;
      const left = this.hoverX + 14;
      this.tip.style.left = `${left + 150 > W ? this.hoverX - 150 - 10 : left}px`;
    }
  }

  destroy() {
    this._ro.disconnect();
    this.root.replaceChildren();
  }
}
