'use strict';
// Canvas charts for the run viewer - no libraries, so it works with no internet.
//   TimeGroup   a shared time range and cursor for a stack of charts - zoom one and they all zoom
//   TimeChart   a line chart of one measure (one unit, one y axis)
//   FieldMap    the field from above: the robot's path, events, and where it was at the cursor
//   findSpikes  samples that jump far from the ones around them

let THEME = null;
function readTheme() {
  const cs = getComputedStyle(document.documentElement);
  const v = (n) => cs.getPropertyValue(n).trim();
  THEME = {
    surface: v('--surface-1'), surface2: v('--surface-2'), text: v('--text-primary'), text2: v('--text-secondary'),
    grid: v('--grid'), axis: v('--axis'), band: v('--band'), sel: v('--sel'), step: v('--step-line'),
    critical: v('--status-critical'), good: v('--status-good'), accent: v('--accent'), auton: v('--part-auton'), driver: v('--part-driver'),
    series: [1, 2, 3, 4, 5, 6, 7, 8].map((i) => v(`--series-${i}`)),
    font: `11px ${v('--font-ui')}`, fontSmall: `10px ${v('--font-ui')}`,
  };
}

const dpr = () => window.devicePixelRatio || 1;
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const finite = (v) => typeof v === 'number' && Number.isFinite(v);

function lowerBound(xs, x) {
  let lo = 0, hi = xs.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (xs[mid] < x) lo = mid + 1; else hi = mid;
  }
  return lo;
}

function nearestIndex(xs, x) {
  if (!xs.length) return -1;
  const i = lowerBound(xs, x);
  if (i <= 0) return 0;
  if (i >= xs.length) return xs.length - 1;
  return x - xs[i - 1] <= xs[i] - x ? i - 1 : i;
}

function niceStep(span, count) {
  const raw = span / Math.max(1, count);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  return (m < 1.5 ? 1 : m < 3 ? 2 : m < 7 ? 5 : 10) * p;
}

function ticks(lo, hi, count) {
  const step = niceStep(hi - lo, count);
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + step * 1e-9; v += step) out.push(+v.toFixed(10));
  return { step, values: out };
}

const decimalsFor = (step) => clamp(-Math.floor(Math.log10(step) + 1e-9), 0, 3);

function fmtNum(v, decimals) {
  if (!finite(v)) return '–';
  return v.toLocaleString(undefined, { minimumFractionDigits: decimals, maximumFractionDigits: decimals });
}

function fmtTime(s) {
  if (!finite(s)) return '–';
  if (Math.abs(s) < 60) return `${s.toFixed(1)} s`;
  const m = Math.floor(s / 60);
  return `${m}:${(s - m * 60).toFixed(1).padStart(4, '0')}`;
}

function axisTime(s, step) {
  if (step >= 10 && Math.abs(s) >= 60) {
    const m = Math.floor(s / 60);
    return `${m}:${String(Math.round(s - m * 60)).padStart(2, '0')}`;
  }
  return s.toFixed(decimalsFor(step));
}

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

const TIP = {
  show(html, x, y) {
    const el = document.getElementById('tip');
    el.innerHTML = html;
    el.hidden = false;
    const w = el.offsetWidth, h = el.offsetHeight;
    el.style.left = `${clamp(x + 14, 4, window.innerWidth - w - 4)}px`;
    el.style.top = `${y + h + 20 > window.innerHeight ? y - h - 10 : y + 16}px`;
  },
  hide() { document.getElementById('tip').hidden = true; },
};

const MARKER_LABEL = { alert: 'Alert', step: 'Step', score: 'Score' };

// ---------------------------------------------------------------------------
// TimeGroup
// ---------------------------------------------------------------------------

class TimeGroup {
  constructor() {
    this.charts = [];
    this.full = [0, 1];  // how far you can zoom out / pan
    this.home = [0, 1];  // where double-click goes
    this.x0 = 0;
    this.x1 = 1;
    this.cursor = null;
    this.pin = null;  // a moment marked on every chart (the "Everything at this moment" view)
    this.handlers = { cursor: [], range: [] };
  }
  on(ev, fn) { this.handlers[ev].push(fn); }
  emit(ev, ...args) { for (const fn of this.handlers[ev]) fn(...args); }
  add(chart) { this.charts.push(chart); chart.group = this; chart.draw(); return chart; }
  destroy() {
    for (const c of this.charts) c.destroy();
    this.charts = [];
    this.handlers = { cursor: [], range: [] };
  }
  setFull(a, b) {
    if (!(b > a)) b = a + 1;
    this.full = [a, b];
    this.home = [a, b];
  }
  setRange(a, b) {
    const [f0, f1] = this.full;
    const minSpan = Math.min(0.25, f1 - f0);
    if (b - a < minSpan) { const c = (a + b) / 2; a = c - minSpan / 2; b = c + minSpan / 2; }
    const span = Math.min(b - a, f1 - f0);
    if (a < f0) { a = f0; b = f0 + span; }
    if (b > f1) { b = f1; a = f1 - span; }
    this.x0 = a;
    this.x1 = b;
    for (const c of this.charts) c.draw();
    this.emit('range', a, b);
  }
  reset() { this.setRange(this.home[0], this.home[1]); }
  zoomAt(x, factor) { this.setRange(x - (x - this.x0) * factor, x + (this.x1 - x) * factor); }
  pan(dx) { this.setRange(this.x0 + dx, this.x1 + dx); }
  setPin(x) {
    this.pin = x;
    for (const c of this.charts) c.draw();
  }
  setCursor(x) {
    this.cursor = x;
    for (const c of this.charts) c.drawOverlay();
    this.emit('cursor', x);
  }
}

// ---------------------------------------------------------------------------
// TimeChart
//   spec: { title, unit, hint, caption, height,
//           lines:   [{ label, color, dash, xs, ys, scale }]   xs sorted, NaN in ys leaves a gap
//           bands:   [[x0, x1]] shaded spans, bandLabel names them in the legend
//           markers: [{ x, kind: 'alert' | 'step' | 'score', msg }]
//           onPick(x) click without dragging }
//   chart.spikes = [{ x, y, color, msg }] - drawn as rings, set by the app
// ---------------------------------------------------------------------------

class TimeChart {
  constructor(host, spec) {
    this.spec = spec;
    this.lines = spec.lines || [];
    this.bands = spec.bands || [];
    this.markers = (spec.markers || []).slice().sort((a, b) => a.x - b.x);
    this.spikes = [];
    this.group = null;
    this.h = spec.height || 150;
    this.pad = { l: 54, r: 10, t: 8, b: 20 };
    this.w = 0;
    this.drag = null;
    this.valueDecimals = 1;

    const el = this.el = document.createElement('section');
    el.className = 'chart';
    const head = document.createElement('div');
    head.className = 'chart-head';
    const title = document.createElement('div');
    title.className = 'chart-title';
    title.innerHTML = `${esc(spec.title)}${spec.unit ? `<span class="unit">${esc(spec.unit)}</span>` : ''}`;
    if (spec.hint) title.title = spec.hint;
    head.appendChild(title);
    const legend = document.createElement('div');
    legend.className = 'legend';
    this.valueEls = this.lines.map((L) => {
      const item = document.createElement('span');
      item.className = 'legend-item';
      item.innerHTML = `<span class="legend-swatch${L.dash ? ' dash' : ''}" style="border-color:${L.color}"></span>${esc(L.label)} <b></b>`;
      legend.appendChild(item);
      return item.querySelector('b');
    });
    if (spec.bandLabel && this.bands.length) {
      const item = document.createElement('span');
      item.className = 'legend-item';
      item.innerHTML = `<span class="legend-swatch band" style="background:${THEME.band}"></span>${esc(spec.bandLabel)}`;
      legend.appendChild(item);
    }
    head.appendChild(legend);
    el.appendChild(head);
    if (spec.caption) {  // what the chart shows and what to look for, in plain words
      const cap = document.createElement('div');
      cap.className = 'chart-caption';
      cap.textContent = spec.caption;
      el.appendChild(cap);
    }

    this.empty = !this.lines.some((L) => {
      for (let i = 0; i < L.ys.length; i++) if (finite(L.ys[i])) return true;
      return false;
    });
    const plot = this.plot = document.createElement('div');
    plot.className = 'chart-plot';
    el.appendChild(plot);
    host.appendChild(el);
    if (this.empty) {
      plot.innerHTML = `<div class="chart-empty">${esc(spec.emptyText || 'Not in this log')}</div>`;
      return;
    }

    this.base = document.createElement('canvas');
    this.over = document.createElement('canvas');
    this.over.className = 'over';
    plot.append(this.base, this.over);
    this.ctx = this.base.getContext('2d');
    this.octx = this.over.getContext('2d');
    this.ro = new ResizeObserver(() => this.layout());
    this.ro.observe(plot);
    this.bindMouse();
  }

  destroy() {
    if (this.ro) this.ro.disconnect();
    this.el.remove();
  }

  layout() {
    const w = Math.floor(this.plot.clientWidth);
    if (!w || w === this.w) return;
    this.w = w;
    for (const c of [this.base, this.over]) {
      c.width = Math.round(w * dpr());
      c.height = Math.round(this.h * dpr());
      c.style.width = `${w}px`;
      c.style.height = `${this.h}px`;
    }
    this.draw();
  }

  get L() { return this.pad.l; }
  get R() { return this.w - this.pad.r; }
  get T() { return this.pad.t; }
  get B() { return this.h - this.pad.b; }
  px(x) { const g = this.group; return this.L + ((x - g.x0) / (g.x1 - g.x0)) * (this.R - this.L); }
  py(y) { return this.B - ((y - this.y0) / (this.y1 - this.y0)) * (this.B - this.T); }
  xAt(px) { const g = this.group; return g.x0 + ((clamp(px, this.L, this.R) - this.L) / (this.R - this.L)) * (g.x1 - g.x0); }

  visible(L) {
    const g = this.group;
    return [Math.max(0, lowerBound(L.xs, g.x0) - 1), Math.min(L.xs.length, lowerBound(L.xs, g.x1) + 1)];
  }

  draw() {
    if (this.empty || !this.group || !this.w) return;
    const ctx = this.ctx, T = THEME, g = this.group;
    ctx.setTransform(dpr(), 0, 0, dpr(), 0, 0);
    ctx.clearRect(0, 0, this.w, this.h);

    // y range from what's on screen
    let lo = Infinity, hi = -Infinity;
    for (const L of this.lines) {
      const k = L.scale || 1;
      const [i0, i1] = this.visible(L);
      for (let i = i0; i < i1; i++) {
        const v = L.ys[i];
        if (!finite(v)) continue;
        const y = v * k;
        if (y < lo) lo = y;
        if (y > hi) hi = y;
      }
    }
    if (!finite(lo)) { lo = 0; hi = 1; }
    if (hi - lo < 1e-6) { const pad = Math.max(Math.abs(hi) * 0.05, 1e-3); lo -= pad; hi += pad; }
    const padY = (hi - lo) * 0.08;
    this.y0 = lo - padY;
    this.y1 = hi + padY;
    const span = hi - lo;
    this.valueDecimals = span >= 200 ? 0 : span >= 10 ? 1 : span >= 1 ? 2 : 3;

    const { L, R, T: top, B } = this;
    ctx.font = T.font;
    ctx.lineWidth = 1;

    // shaded spans
    ctx.fillStyle = T.band;
    for (const [a, b] of this.bands) {
      if (b < g.x0 || a > g.x1) continue;
      const pa = Math.max(L, this.px(a)), pb = Math.min(R, this.px(b));
      ctx.fillRect(pa, top, Math.max(1, pb - pa), B - top);
    }

    // y grid and labels
    const yt = ticks(this.y0, this.y1, Math.max(2, Math.floor((B - top) / 34)));
    const yd = decimalsFor(yt.step);
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const y of yt.values) {
      const p = Math.round(this.py(y)) + 0.5;
      if (p < top - 1 || p > B + 1) continue;
      ctx.strokeStyle = T.grid;
      ctx.beginPath(); ctx.moveTo(L, p); ctx.lineTo(R, p); ctx.stroke();
      ctx.fillStyle = T.text2;
      ctx.fillText(fmtNum(y, yd), L - 8, p);
    }

    // time axis
    ctx.strokeStyle = T.axis;
    ctx.beginPath(); ctx.moveTo(L, B + 0.5); ctx.lineTo(R, B + 0.5); ctx.stroke();
    const xt = ticks(g.x0, g.x1, Math.max(2, Math.floor((R - L) / 80)));
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    ctx.fillStyle = T.text2;
    for (const x of xt.values) {
      const p = Math.round(this.px(x)) + 0.5;
      if (p < L - 1 || p > R + 1) continue;
      ctx.beginPath(); ctx.moveTo(p, B); ctx.lineTo(p, B + 4); ctx.stroke();
      ctx.fillText(axisTime(x, xt.step), p, B + 5);
    }

    ctx.save();
    ctx.beginPath();
    ctx.rect(L, top - 2, R - L, B - top + 4);
    ctx.clip();

    // steps and scores go under the data, alerts over it
    const visibleMarkers = this.markers.filter((m) => m.x >= g.x0 && m.x <= g.x1);
    for (const m of visibleMarkers) {
      if (m.kind === 'alert') continue;
      const p = Math.round(this.px(m.x)) + 0.5;
      ctx.strokeStyle = m.kind === 'score' ? T.good : T.step;
      ctx.setLineDash(m.kind === 'step' ? [3, 3] : []);
      ctx.beginPath(); ctx.moveTo(p, top); ctx.lineTo(p, B); ctx.stroke();
    }
    ctx.setLineDash([]);

    for (const line of this.lines) this.drawLine(ctx, line);

    for (const m of visibleMarkers) {
      if (m.kind !== 'alert') continue;
      const p = Math.round(this.px(m.x)) + 0.5;
      ctx.strokeStyle = T.critical;
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(p, top + 6); ctx.lineTo(p, B); ctx.stroke();
      ctx.fillStyle = T.critical;  // a small flag at the top, so alerts read as more than a line
      ctx.beginPath(); ctx.moveTo(p - 4, top); ctx.lineTo(p + 4, top); ctx.lineTo(p, top + 6); ctx.closePath(); ctx.fill();
    }
    ctx.lineWidth = 1;

    if (g.pin !== null && g.pin >= g.x0 && g.pin <= g.x1) {
      const p = Math.round(this.px(g.pin)) + 0.5;
      ctx.strokeStyle = T.accent;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(p, top); ctx.lineTo(p, B); ctx.stroke();
      ctx.lineWidth = 1;
    }

    for (const s of this.spikes) {
      if (s.x < g.x0 || s.x > g.x1) continue;
      const px = this.px(s.x), py = this.py(s.y);
      ctx.beginPath(); ctx.arc(px, py, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = T.surface; ctx.fill();
      ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2);
      ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.stroke();
      ctx.lineWidth = 1;
    }
    ctx.restore();
    this.drawOverlay();
  }

  // Every sample when they fit, otherwise each pixel column's first / min / max / last - a one-sample spike still shows
  drawLine(ctx, line) {
    const { xs, ys } = line;
    const k = line.scale || 1;
    const [i0, i1] = this.visible(line);
    ctx.strokeStyle = line.color;
    ctx.lineWidth = line.width || (line.dash ? 1.5 : 2);
    ctx.setLineDash(line.dash ? [5, 4] : []);
    ctx.lineJoin = 'round';
    ctx.beginPath();
    let pen = false;
    const width = this.R - this.L;
    if (i1 - i0 <= width * 2) {
      for (let i = i0; i < i1; i++) {
        const v = ys[i];
        if (!finite(v)) { pen = false; continue; }
        const px = this.px(xs[i]), py = this.py(v * k);
        if (pen) ctx.lineTo(px, py); else { ctx.moveTo(px, py); pen = true; }
      }
    } else {
      let col = null, first = 0, last = 0, mn = 0, mx = 0;
      const flush = () => {
        if (col === null) return;
        const px = col + 0.5;
        if (pen) ctx.lineTo(px, first); else { ctx.moveTo(px, first); pen = true; }
        ctx.lineTo(px, mn); ctx.lineTo(px, mx); ctx.lineTo(px, last);
        col = null;
      };
      for (let i = i0; i < i1; i++) {
        const v = ys[i];
        if (!finite(v)) { flush(); pen = false; continue; }
        const c = Math.floor(this.px(xs[i]));
        const py = this.py(v * k);
        if (c !== col) { flush(); col = c; first = last = mn = mx = py; }
        else { if (py < mn) mn = py; if (py > mx) mx = py; last = py; }
      }
      flush();
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  drawOverlay() {
    if (this.empty || !this.group || !this.w) return;
    const ctx = this.octx, T = THEME, g = this.group;
    ctx.setTransform(dpr(), 0, 0, dpr(), 0, 0);
    ctx.clearRect(0, 0, this.w, this.h);
    const { L, R, T: top, B } = this;

    if (this.drag && this.drag.moved) {
      const a = Math.min(this.drag.a, this.drag.b), b = Math.max(this.drag.a, this.drag.b);
      ctx.fillStyle = T.sel;
      ctx.fillRect(a, top, b - a, B - top);
    }

    const x = g.cursor;
    const on = x !== null && x >= g.x0 && x <= g.x1;
    this.lines.forEach((line, n) => {
      let text = '';
      if (on) {
        const i = nearestIndex(line.xs, x);
        const v = i >= 0 && Math.abs(line.xs[i] - x) <= (this.spec.snap || 0.5) ? line.ys[i] * (line.scale || 1) : NaN;
        text = fmtNum(v, this.valueDecimals);
        if (finite(v)) {
          const px = this.px(line.xs[i]), py = this.py(v);
          ctx.beginPath(); ctx.arc(px, py, 4.5, 0, Math.PI * 2); ctx.fillStyle = T.surface; ctx.fill();
          ctx.beginPath(); ctx.arc(px, py, 3, 0, Math.PI * 2); ctx.fillStyle = line.color; ctx.fill();
        }
      }
      this.valueEls[n].textContent = text;
    });
    if (!on) return;
    const p = Math.round(this.px(x)) + 0.5;
    if (g.pin === null || Math.abs(this.px(g.pin) - p) > 1.5) {  // sitting on the pinned moment, its line shows instead
      ctx.strokeStyle = T.text2;
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p, top); ctx.lineTo(p, B); ctx.stroke();
    }
    // time label on the axis
    ctx.font = T.font;
    const label = fmtTime(x);
    const w = ctx.measureText(label).width + 10;
    const lx = clamp(p - w / 2, L, R - w);
    ctx.fillStyle = T.text;
    ctx.fillRect(lx, B + 2, w, 16);
    ctx.fillStyle = T.surface;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, lx + w / 2, B + 10);
  }

  bindMouse() {
    const over = this.over;
    over.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      over.setPointerCapture(e.pointerId);
      this.drag = { a: clamp(e.offsetX, this.L, this.R), b: clamp(e.offsetX, this.L, this.R), moved: false };
    });
    over.addEventListener('pointermove', (e) => {
      if (this.drag) {
        this.drag.b = clamp(e.offsetX, this.L, this.R);
        if (Math.abs(this.drag.b - this.drag.a) > 4) this.drag.moved = true;
      }
      this.group.setCursor(this.xAt(e.offsetX));
      this.hover(e);
    });
    over.addEventListener('pointerup', (e) => {
      if (!this.drag) return;
      const d = this.drag;
      this.drag = null;
      if (d.moved) this.group.setRange(this.xAt(Math.min(d.a, d.b)), this.xAt(Math.max(d.a, d.b)));
      else if (this.spec.onPick) this.spec.onPick(this.xAt(e.offsetX));
      this.drawOverlay();
    });
    over.addEventListener('pointerleave', () => {
      if (this.drag) return;
      this.group.setCursor(null);
      TIP.hide();
    });
    over.addEventListener('dblclick', () => this.group.reset());
    over.addEventListener('wheel', (e) => {
      const g = this.group;
      if (e.ctrlKey || e.metaKey) {  // pinch on a trackpad, or ctrl + scroll
        e.preventDefault();
        g.zoomAt(this.xAt(e.offsetX), Math.exp(clamp(e.deltaY, -50, 50) * 0.01));
      } else if (Math.abs(e.deltaX) > Math.abs(e.deltaY)) {  // sideways swipe pans
        e.preventDefault();
        g.pan((e.deltaX / (this.R - this.L)) * (g.x1 - g.x0));
      }
    }, { passive: false });
  }

  // Tooltip for an event line or spike under the mouse
  hover(e) {
    const x = e.offsetX, y = e.offsetY;
    let best = null, bestD = 6;
    for (const s of this.spikes) {
      if (s.x < this.group.x0 || s.x > this.group.x1) continue;
      const d = Math.hypot(this.px(s.x) - x, this.py(s.y) - y);
      if (d < bestD + 2) { best = { html: `<span class="tk">Spike</span>${esc(s.msg)}` }; bestD = d - 2; }
    }
    if (!best) {
      for (const m of this.markers) {
        const d = Math.abs(this.px(m.x) - x);
        if (d < bestD || (d === bestD && m.kind === 'alert')) {
          bestD = d;
          best = { html: `<span class="tk${m.kind === 'alert' ? ' alert' : ''}">${MARKER_LABEL[m.kind] || m.kind}</span>${esc(m.msg)}` };
        }
      }
    }
    if (best) TIP.show(best.html, e.clientX, e.clientY); else TIP.hide();
  }
}

// ---------------------------------------------------------------------------
// FieldMap - x right, y up, inches from the center.  Heading 0 faces +y and turns clockwise (EZ-Template's odom)
//   paths:  [{ xs, ys, i0, i1, color, width, alpha }]
//   points: [{ x, y, kind: 'step' | 'alert' | 'score' | 'ghost', label, color }]
//   robots: [{ x, y, theta, color }]
// ---------------------------------------------------------------------------

class FieldMap {
  constructor(host) {
    this.el = document.createElement('div');
    this.el.className = 'field-wrap';
    this.canvas = document.createElement('canvas');
    this.el.appendChild(this.canvas);
    host.appendChild(this.el);
    this.ctx = this.canvas.getContext('2d');
    this.paths = [];
    this.points = [];
    this.aims = [];  // [{ fx, fy, tx, ty, alpha }] - a dashed line from where a move started to a + on its target
    this.robots = [];
    this.view = null;  // [x0, y0, span] - the square of the field to show.  null: all of it
    this.size = 0;
    this.ro = new ResizeObserver(() => this.layout());
    this.ro.observe(this.el);
  }

  destroy() { this.ro.disconnect(); this.el.remove(); }

  layout() {
    const s = Math.floor(this.el.clientWidth);
    if (!s || s === this.size) return;
    this.size = s;
    this.canvas.width = Math.round(s * dpr());
    this.canvas.height = Math.round(s * dpr());
    this.canvas.style.width = `${s}px`;
    this.canvas.style.height = `${s}px`;
    this.draw();
  }

  set(parts) { Object.assign(this, parts); this.draw(); }

  draw() {
    if (!this.size) return;
    const ctx = this.ctx, T = THEME, size = this.size, pad = 26, S = size - pad * 2;
    const [vx, vy, span] = this.view || [-72, -72, 144];
    const fx = (x) => pad + ((x - vx) / span) * S;
    const fy = (y) => pad + ((vy + span - y) / span) * S;
    const lines = [];  // tile seams and labels, every 24 in that's in view
    for (let v = -72; v <= 72; v += 24) lines.push(v);
    const inX = (v) => v >= vx - 0.01 && v <= vx + span + 0.01, inY = (v) => v >= vy - 0.01 && v <= vy + span + 0.01;
    ctx.setTransform(dpr(), 0, 0, dpr(), 0, 0);
    ctx.clearRect(0, 0, size, size);

    ctx.fillStyle = T.surface2;
    ctx.fillRect(pad, pad, S, S);
    ctx.strokeStyle = T.axis;
    ctx.lineWidth = 1;
    for (const v of lines) {
      if (Math.abs(v) === 72) continue;
      if (inX(v)) { ctx.beginPath(); ctx.moveTo(Math.round(fx(v)) + 0.5, pad); ctx.lineTo(Math.round(fx(v)) + 0.5, pad + S); ctx.stroke(); }
      if (inY(v)) { ctx.beginPath(); ctx.moveTo(pad, Math.round(fy(v)) + 0.5); ctx.lineTo(pad + S, Math.round(fy(v)) + 0.5); ctx.stroke(); }
    }
    ctx.strokeStyle = T.text2;
    ctx.strokeRect(pad + 0.5, pad + 0.5, S - 1, S - 1);
    ctx.font = T.fontSmall;
    ctx.fillStyle = T.text2;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (const v of lines) if (inX(v)) ctx.fillText(String(v), fx(v), pad + S + 4);
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of lines) if (inY(v)) ctx.fillText(String(v), pad - 4, fy(v));

    ctx.save();
    ctx.beginPath(); ctx.rect(pad, pad, S, S); ctx.clip();
    ctx.lineJoin = 'round';
    for (const p of this.paths) {
      ctx.strokeStyle = p.color;
      ctx.lineWidth = p.width || 2;
      ctx.globalAlpha = p.alpha || 1;
      ctx.beginPath();
      let pen = false, lx = NaN, ly = NaN;
      for (let i = p.i0 || 0; i < (p.i1 ?? p.xs.length); i++) {
        const x = p.xs[i], y = p.ys[i];
        if (!finite(x) || !finite(y)) { pen = false; continue; }
        const px = fx(x), py = fy(y);
        if (pen && Math.abs(px - lx) < 0.5 && Math.abs(py - ly) < 0.5) continue;
        if (pen) ctx.lineTo(px, py); else { ctx.moveTo(px, py); pen = true; }
        lx = px; ly = py;
      }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;

    ctx.strokeStyle = T.text2;
    for (const a of this.aims) {
      if (!finite(a.tx) || !finite(a.ty)) continue;
      const tx = fx(a.tx), ty = fy(a.ty);
      ctx.globalAlpha = a.alpha ?? 1;
      if (finite(a.fx) && finite(a.fy)) {
        ctx.lineWidth = 1.25; ctx.setLineDash([4, 3]);
        ctx.beginPath(); ctx.moveTo(fx(a.fx), fy(a.fy)); ctx.lineTo(tx, ty); ctx.stroke();
        ctx.setLineDash([]);
      }
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(tx - 5, ty); ctx.lineTo(tx + 5, ty); ctx.moveTo(tx, ty - 5); ctx.lineTo(tx, ty + 5); ctx.stroke();
    }
    ctx.globalAlpha = 1;

    for (const pt of this.points) {
      if (!finite(pt.x) || !finite(pt.y)) continue;
      const px = fx(pt.x), py = fy(pt.y);
      if (pt.kind === 'alert') {
        ctx.strokeStyle = T.surface; ctx.lineWidth = 5;
        ctx.beginPath(); ctx.moveTo(px - 5, py - 5); ctx.lineTo(px + 5, py + 5); ctx.moveTo(px + 5, py - 5); ctx.lineTo(px - 5, py + 5); ctx.stroke();
        ctx.strokeStyle = T.critical; ctx.lineWidth = 2.5;
        ctx.stroke();
      } else if (pt.kind === 'ghost') {  // where something usually is - a hollow ring under everything else
        ctx.strokeStyle = T.text2; ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(px, py, 5.5, 0, Math.PI * 2); ctx.stroke();
      } else if (pt.kind === 'score') {
        ctx.fillStyle = T.good; ctx.strokeStyle = T.surface; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(px, py - 6); ctx.lineTo(px + 6, py); ctx.lineTo(px, py + 6); ctx.lineTo(px - 6, py); ctx.closePath();
        ctx.stroke(); ctx.fill();
      } else {
        ctx.fillStyle = pt.color; ctx.strokeStyle = T.surface; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.stroke(); ctx.fill();
        if (pt.label) {
          ctx.font = T.fontSmall; ctx.fillStyle = T.text; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
          ctx.fillText(pt.label, px + 5, py - 3);
        }
      }
    }

    const half = (7 / span) * S;  // a 14 in robot
    for (const r of this.robots) {
      if (!finite(r.x) || !finite(r.y)) continue;
      ctx.save();
      ctx.translate(fx(r.x), fy(r.y));
      ctx.rotate(((finite(r.theta) ? r.theta : 0) * Math.PI) / 180);
      ctx.fillStyle = r.color; ctx.globalAlpha = 0.2;
      ctx.fillRect(-half, -half, half * 2, half * 2);
      ctx.globalAlpha = 1;
      ctx.strokeStyle = r.color; ctx.lineWidth = 2;
      ctx.strokeRect(-half, -half, half * 2, half * 2);
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -half * 1.5); ctx.stroke();  // which way it faces
      ctx.restore();
    }
    ctx.restore();
  }
}

// ---------------------------------------------------------------------------
// Spikes - the signal jumps away and comes straight back.  Each sample is compared with where the signal sat
// just before it and just after it (the median of a few samples each side, skipping the nearest one or two so a
// spike a few samples wide doesn't hide itself).  It counts as a spike when it's past BOTH in the same direction
// by more than:
//   half the gap between before and after - it has to come back, so a jump that then decays (PID error at the
//     start of a move) or a step (lift target changing) doesn't count,
//   k x how noisy the signal normally is (sample to sample, over the whole run),
//   minFrac of the run's range - so a flat signal's tiny wiggles don't count,
//   slopeK x how much it moves sample to sample right there - a spike in an already noisy stretch has to be bigger.
// And it has to get there abruptly: one of the sample-to-sample jumps next to it has to be at least half the
// spike's height.  The sharp bottom of a quick stop, or the top of a hump, rolls over gradually, so it doesn't count.
// ---------------------------------------------------------------------------

const SPIKE_LEVELS = {
  low: { k: 12, minFrac: 0.15, slopeK: 4 },
  med: { k: 8, minFrac: 0.1, slopeK: 3 },
  high: { k: 5, minFrac: 0.06, slopeK: 2.5 },
};
const SPIKE_HALF_S = 0.2;

function medianOf(arr) {
  arr.sort((a, b) => a - b);
  const m = arr.length >> 1;
  return arr.length % 2 ? arr[m] : (arr[m - 1] + arr[m]) / 2;
}

function findSpikes(xs, ys, level) {
  const { k, minFrac, slopeK } = SPIKE_LEVELS[level] || SPIKE_LEVELS.med;
  const n = ys.length;
  const gaps = [];
  for (let i = 1; i < Math.min(n, 400); i++) if (xs[i] > xs[i - 1]) gaps.push(xs[i] - xs[i - 1]);
  if (!gaps.length) return [];
  const W = clamp(Math.round(SPIKE_HALF_S / medianOf(gaps)), 2, 20);  // 4 rows each side at 50 ms rows
  const G = Math.max(1, Math.floor(W / 3));  // skip this many next to the sample - spikes up to ~2G+1 rows wide

  const vals = [], diffs = [];
  for (let i = 0; i < n; i++) {
    if (!finite(ys[i])) continue;
    vals.push(ys[i]);
    if (i + 1 < n && finite(ys[i + 1])) diffs.push(Math.abs(ys[i + 1] - ys[i]));
  }
  if (vals.length < 20 || diffs.length < 10) return [];
  vals.sort((a, b) => a - b);
  const spread = Math.max(vals[Math.floor(vals.length * 0.99)] - vals[Math.floor(vals.length * 0.01)], 1e-9);
  const noise = Math.max(medianOf(diffs) * 1.4826 / Math.SQRT2, spread * 0.01);
  const thresh = Math.max(k * noise, spread * minFrac);

  const dev = new Float64Array(n).fill(NaN);
  const base = new Float64Array(n).fill(NaN);
  const bars = new Float64Array(n).fill(NaN);
  const before = [], after = [], steps = [];
  for (let i = W; i < n - W; i++) {
    const y = ys[i];
    if (!finite(y)) continue;
    before.length = after.length = steps.length = 0;
    for (let j = i - W; j < i - G; j++) if (finite(ys[j])) before.push(ys[j]);
    for (let j = i + G + 1; j <= i + W; j++) if (finite(ys[j])) after.push(ys[j]);
    for (let j = i - W; j < i + W; j++) if (finite(ys[j]) && finite(ys[j + 1])) steps.push(Math.abs(ys[j + 1] - ys[j]));
    if (before.length < 2 || after.length < 2 || steps.length < 3) continue;
    const b = medianOf(before), a = medianOf(after);
    const d1 = y - b, d2 = y - a;
    if (Math.sign(d1) !== Math.sign(d2)) continue;  // it's between before and after - part of a ramp or a step
    dev[i] = Math.sign(d1) * Math.min(Math.abs(d1), Math.abs(d2));
    base[i] = (a + b) / 2;
    // a spike's own jump in and out are 2 of the steps - the median ignores them
    let jump = 0;  // the biggest single-row change between the before and after samples
    for (let j = i - G - 1; j <= i + G; j++) if (finite(ys[j]) && finite(ys[j + 1])) jump = Math.max(jump, Math.abs(ys[j + 1] - ys[j]));
    if (jump < 0.5 * Math.abs(dev[i])) { dev[i] = NaN; continue; }
    bars[i] = Math.max(thresh, 0.5 * Math.abs(a - b), slopeK * medianOf(steps));
  }

  const out = [];
  let cur = null;
  for (let i = 0; i < n; i++) {
    const r = dev[i], bar = bars[i];
    if (!finite(r) || Math.abs(r) <= bar) continue;
    if (cur && i - cur.last <= W) {
      cur.last = i;
      if (Math.abs(r) / bar > cur.strength) Object.assign(cur, { i, r, strength: Math.abs(r) / bar });
    } else {
      if (cur) out.push(cur);
      cur = { i, r, last: i, strength: Math.abs(r) / bar };
    }
  }
  if (cur) out.push(cur);
  // strength = how many times over the bar, so spikes in different signals sort against each other fairly
  return out.map((s) => ({ i: s.i, value: ys[s.i], typical: base[s.i], strength: s.strength }));
}
