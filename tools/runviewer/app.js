'use strict';
// Run viewer page.  tools/runviewer.py serves it, plus /api/runs (the list), /api/run?name= (one log) and
// /api/note (saves a run's notes).  Charts are in charts.js.

const NUMERIC = [
  't', 'x', 'y', 'theta', 'track', 'vl', 'vr', 'err1', 'err2', 'lift', 'lift_tgt', 'arm', 'arm_tgt', 'claw',
  'claw_mm', 'lift_ma', 'arm_ma', 'drive_ma_l', 'drive_ma_r', 'joy_ly', 'joy_rx', 'batt', 'batt_mv', 't_drive',
  't_lift', 't_arm', 'batt_ma', 'lift_rpm', 'arm_rpm', 'ctrl',
];
const MODE_NAME = { A: 'Auton', D: 'Driver', X: 'Disabled' };

// Every column you can chart.  c is the series color slot - the same thing keeps the same color everywhere
// (drive left 1, drive right 2, lift 3, arm 4).  target: dashed, never a spike.  calm: changes slowly, never a spike
const COLS = {
  vl: { name: 'Drive speed, left', unit: 'rpm', c: 1 },
  vr: { name: 'Drive speed, right', unit: 'rpm', c: 2 },
  err1: { name: 'Drive PID error 1', unit: 'in or deg', c: 1 },
  err2: { name: 'Drive PID error 2', unit: 'in or deg', c: 2 },
  lift: { name: 'Lift height', unit: 'deg', c: 3 },
  lift_tgt: { name: 'Lift target', unit: 'deg', c: 3, target: true },
  arm: { name: 'Arm angle', unit: 'deg', c: 4 },
  arm_tgt: { name: 'Arm target', unit: 'deg', c: 4, target: true },
  drive_ma_l: { name: 'Drive current, left', unit: 'mA', c: 1 },
  drive_ma_r: { name: 'Drive current, right', unit: 'mA', c: 2 },
  lift_ma: { name: 'Lift current', unit: 'mA', c: 3 },
  arm_ma: { name: 'Arm current', unit: 'mA', c: 4 },
  lift_rpm: { name: 'Lift motor speed', unit: 'rpm', c: 3 },
  arm_rpm: { name: 'Arm motor speed', unit: 'rpm', c: 4 },
  batt_mv: { name: 'Battery voltage', unit: 'V', c: 1, scale: 0.001 },
  batt_ma: { name: 'Battery current', unit: 'A', c: 1, scale: 0.001 },
  batt: { name: 'Battery charge', unit: '%', c: 1, calm: true },
  t_drive: { name: 'Hottest drive motor', unit: '°C', c: 1, calm: true },
  t_lift: { name: 'Hottest lift motor', unit: '°C', c: 3, calm: true },
  t_arm: { name: 'Arm motor temp', unit: '°C', c: 4, calm: true },
  claw_mm: { name: 'Claw distance', unit: 'mm', c: 1 },
  joy_ly: { name: 'Joystick forward', unit: '', c: 1 },
  joy_rx: { name: 'Joystick turn', unit: '', c: 2 },
  x: { name: 'Position x', unit: 'in', c: 1, calm: true },
  y: { name: 'Position y', unit: 'in', c: 2, calm: true },
  theta: { name: 'Heading', unit: 'deg', c: 1, calm: true },
  track: { name: 'Tracker wheel', unit: '', c: 1, calm: true },
};

// The charts on a run's page - one measure each, so one unit and one y axis
const PRESETS = [
  { id: 'drive', title: 'Drive speed', unit: 'rpm', series: [['vl', 'left'], ['vr', 'right']] },
  { id: 'err', title: 'Drive PID error', unit: 'in or deg', series: [['err1', 'error 1'], ['err2', 'error 2']],
    hint: 'Drive: left / right side.  Point-to-point and pure pursuit: distance / angle.  Turns and swings: error 1 only' },
  { id: 'lift', title: 'Lift', unit: 'deg', series: [['lift', 'lift'], ['lift_tgt', 'target']] },
  { id: 'arm', title: 'Arm', unit: 'deg', series: [['arm', 'arm'], ['arm_tgt', 'target']] },
  { id: 'amps', title: 'Motor current', unit: 'mA',
    series: [['drive_ma_l', 'drive L'], ['drive_ma_r', 'drive R'], ['lift_ma', 'lift'], ['arm_ma', 'arm']] },
  { id: 'mech', title: 'Lift and arm motor speed', unit: 'rpm', series: [['lift_rpm', 'lift'], ['arm_rpm', 'arm']] },
  { id: 'battv', title: 'Battery voltage', unit: 'V', series: [['batt_mv', 'voltage']] },
  { id: 'batta', title: 'Battery current', unit: 'A', series: [['batt_ma', 'current']] },
  { id: 'temps', title: 'Hottest motor', unit: '°C', series: [['t_drive', 'drive'], ['t_lift', 'lift'], ['t_arm', 'arm']] },
  { id: 'claw', title: 'Claw distance sensor', unit: 'mm', series: [['claw_mm', 'distance']], clawBands: true },
  { id: 'battp', title: 'Battery charge', unit: '%', series: [['batt', 'charge']], off: true },
  { id: 'joy', title: 'Joysticks', unit: '', series: [['joy_ly', 'forward'], ['joy_rx', 'turn']], off: true },
  { id: 'pos', title: 'Position', unit: 'in', series: [['x', 'x'], ['y', 'y']], off: true },
  { id: 'theta', title: 'Heading', unit: 'deg', series: [['theta', 'heading']], off: true },
];

const store = {
  get(k, d) {
    try { const v = localStorage.getItem(`rv.${k}`); return v === null ? d : JSON.parse(v); } catch { return d; }
  },
  set(k, v) { try { localStorage.setItem(`rv.${k}`, JSON.stringify(v)); } catch { /* private mode */ } },
};

const S = {
  list: null, version: '', seen: new Set(), fresh: new Set(), cache: new Map(), token: 0,
  view: 'run', run: null, part: null, search: '', eventsAll: false, routing: false, shownHash: null,
  chartsOn: store.get('charts', PRESETS.filter((p) => !p.off).map((p) => p.id)),
  spikes: store.get('spikes', { on: false, level: 'med' }),
  cmp: {
    sel: store.get('cmpSel', []),
    cols: store.get('cmpCols', ['vl', 'err1', 'lift', 'arm', 'drive_ma_l', 'batt_mv']),
    filter: store.get('cmpFilter', 'A'),
  },
  group: null, field: null, listEl: null,
};

const $ = (sel) => document.querySelector(sel);

function h(tag, props, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k === 'html') el.innerHTML = v;
    else if (k === 'style') el.style.cssText = v;
    else if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'value' || k === 'checked') el[k] = v;
    else el.setAttribute(k, v === true ? '' : v);
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid === null || kid === undefined || kid === false) continue;
    el.append(kid.nodeType ? kid : String(kid));
  }
  return el;
}

// ---------------------------------------------------------------------------
// Formatting
// ---------------------------------------------------------------------------

// EZ's heading keeps counting past a full turn (-314 is 46 after a spin) - readouts show it the way autons write
// turns, -180 to 180.  The Heading chart keeps the raw number so the line doesn't jump.
function fmtHeading(d) {
  if (!finite(d)) return '–';
  const w = ((((d + 180) % 360) + 360) % 360) - 180;
  return `${fmtNum(w === -180 ? 180 : w, 0)}°`;
}

function runLabel(name) {
  const m = /^run_(\d+)(?:_(.+))?\.csv$/.exec(name);
  return m ? `Run ${+m[1]}${m[2] ? ` (${m[2]})` : ''}` : name;
}

const partName = (mode, n) => (mode === 'X' ? 'Disabled' : `${MODE_NAME[mode] || mode} ${n}`);

function fmtDur(s) {
  if (!finite(s)) return '–';
  if (s < 60) return `${s.toFixed(1)} s`;
  const m = Math.floor(s / 60);
  return `${m}:${String(Math.round(s - m * 60)).padStart(2, '0')}`;
}

function fmtWhen(mtime) {
  if (!mtime) return '';
  const d = new Date(mtime * 1000), now = new Date();
  const time = d.toLocaleTimeString(undefined, { hour: 'numeric', minute: '2-digit' });
  const day = new Date(now.getFullYear(), now.getMonth(), now.getDate()).getTime();
  if (d.getTime() >= day) return `Today ${time}`;
  if (d.getTime() >= day - 86400000) return `Yesterday ${time}`;
  return `${d.toLocaleDateString(undefined, { month: 'short', day: 'numeric' })} ${time}`;
}

const autoDec = (v) => (Math.abs(v) >= 100 ? 0 : Math.abs(v) >= 10 ? 1 : 2);
const fmtVal = (v) => fmtNum(v, autoDec(v));
const colColor = (k) => THEME.series[((COLS[k] && COLS[k].c) || 1) - 1];
const plural = (n, word) => `${n} ${word}${n === 1 ? '' : 's'}`;

// ---------------------------------------------------------------------------
// Reading a log
// ---------------------------------------------------------------------------

function splitSlow(line) {
  const out = [];
  let cur = '', q = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (q) {
      if (ch === '"') { if (line[i + 1] === '"') { cur += '"'; i++; } else q = false; } else cur += ch;
    } else if (ch === '"') q = true;
    else if (ch === ',') { out.push(cur); cur = ''; } else cur += ch;
  }
  out.push(cur);
  return out;
}

// The robot quotes one field (msg) and never puts quotes inside it, so this is the fast path
function splitRow(line) {
  const q1 = line.indexOf('"');
  if (q1 < 0) return line.split(',');
  const q2 = line.indexOf('"', q1 + 1);
  if (q2 < 0 || line.indexOf('"', q2 + 1) >= 0 || (q1 > 0 && line[q1 - 1] !== ',')) return splitSlow(line);
  const before = line.slice(0, q1).split(',');
  before.pop();
  const after = line.slice(q2 + 1).split(',');
  after.shift();
  return [...before, line.slice(q1 + 1, q2), ...after];
}

const toNum = (s) => (s === undefined || s === '' ? NaN : +s);

function parseRun(text, name) {
  const lines = text.split('\n');
  const header = splitRow(lines[0].replace(/\r$/, '')).map((s) => s.trim());
  const col = {};
  header.forEach((k, i) => { col[k] = i; });
  const keys = NUMERIC.filter((k) => k in col && k !== 't');
  const at = (k) => (k in col ? col[k] : -1);
  const iT = at('t'), iM = at('mode');

  const rows = [];
  for (let li = 1; li < lines.length; li++) {
    let line = lines[li];
    if (line.endsWith('\r')) line = line.slice(0, -1);
    if (!line) continue;
    const f = splitRow(line);
    if (!f[0]) continue;
    const t = toNum(f[iT]) / 1000;
    if (!finite(t)) continue;  // a line cut off when the robot lost power
    rows.push({ t, m: f[iM] || 'D', f });
  }
  rows.sort((a, b) => a.t - b.t);  // stable - same order runviewer.py uses, so part numbers match

  const tmp = Object.fromEntries(keys.map((k) => [k, []]));
  const t = [], text_ = { step: [], dmode: [], lstate: [], side: [] };
  const iMsg = at('msg'), iD = at('dmode'), iL = at('lift_state'), iS = at('side');
  const events = [], parts = [], counts = {};
  for (const r of rows) {
    let p = parts[parts.length - 1];
    if (!p || p.mode !== r.m) {
      counts[r.m] = (counts[r.m] || 0) + 1;
      p = { mode: r.m, n: counts[r.m], t0: r.t, t1: r.t, s0: t.length, s1: t.length, events: [] };
      parts.push(p);
    }
    p.t1 = r.t;
    const f = r.f;
    if (f[0] === 'S') {
      t.push(r.t);
      text_.step.push(f[iMsg] || '');
      text_.dmode.push(f[iD] || '');
      text_.lstate.push(f[iL] || '');
      text_.side.push(f[iS] || '');
      for (const k of keys) tmp[k].push(toNum(f[col[k]]));
      p.s1 = t.length;
    } else {
      const e = { type: f[0], t: r.t, mode: r.m, msg: f[3] || '', x: toNum(f[4]), y: toNum(f[5]), theta: toNum(f[6]), part: parts.length - 1 };
      events.push(e);
      p.events.push(e);
    }
  }

  parts.forEach((p, i) => {
    p.i = i;
    p.label = partName(p.mode, p.n);
    p.dur = p.t1 - p.t0;
    p.alerts = p.events.filter((e) => e.type === 'ALERT');
    p.scores = p.events.filter((e) => e.type === 'SCORE');
    p.stops = p.events.filter((e) => e.type === 'STOP');
    p.steps = p.events.filter((e) => e.type === 'STEP').map((e) => {
      const m = /^step (\d+): (.*?) \|/.exec(e.msg);
      return m ? { ...e, n: +m[1], name: m[2] } : null;
    }).filter(Boolean);
  });

  const cols = {};
  for (const k of keys) cols[k] = Float64Array.from(tmp[k]);
  return {
    name, t: Float64Array.from(t), cols, ...text_, events, parts,
    t0: rows.length ? rows[0].t : 0, t1: rows.length ? rows[rows.length - 1].t : 1,
    spikeCache: new Map(),
  };
}

function getRun(name) {
  const info = S.list && S.list.runs.find((r) => r.name === name);
  const key = info ? `${info.size}:${info.mtime}` : '';
  const hit = S.cache.get(name);
  if (hit && hit.key === key) return hit.promise;
  const promise = fetch(`api/run?name=${encodeURIComponent(name)}`)
    .then((r) => { if (!r.ok) throw new Error(`Couldn't load ${runLabel(name)}`); return r.text(); })
    .then((text) => parseRun(text, name));
  S.cache.set(name, { key, promise });
  promise.catch(() => S.cache.delete(name));
  return promise;
}

// Sample index range [i0, i1) for a time window
function sampleRange(run, a, b) {
  return [lowerBound(run.t, a), lowerBound(run.t, b + 1e-9)];
}

function partAt(run, x) {
  for (const p of run.parts) if (x >= p.t0 && x <= p.t1) return p;
  return null;
}

// Times since the part started, for lining parts up against each other
function relTimes(run, p) {
  if (!p.rel) p.rel = Float64Array.from(run.t.subarray(p.s0, p.s1), (v) => v - p.t0);
  return p.rel;
}

function spikesFor(run, key, xs, ys, cacheKey) {
  const k = `${cacheKey}|${key}|${S.spikes.level}`;
  if (!run.spikeCache.has(k)) run.spikeCache.set(k, findSpikes(xs, ys, S.spikes.level));
  return run.spikeCache.get(k);
}

// ---------------------------------------------------------------------------
// The run list, SD card status, notes
// ---------------------------------------------------------------------------

async function refreshList() {
  let body;
  try {
    const r = await fetch('api/runs', { cache: 'no-store' });
    body = await r.json();
  } catch {
    setCardStatus(null);
    return;
  }
  if (body.version === S.version) return;
  const first = !S.list;
  for (const r of body.runs) {
    if (!first && !S.seen.has(r.name)) S.fresh.add(r.name);
    S.seen.add(r.name);
  }
  S.list = body;
  S.version = body.version;
  const names = new Set(body.runs.map((r) => r.name));
  S.cmp.sel = S.cmp.sel.filter((s) => names.has(s.run));
  setCardStatus(body);
  if (first) route();
  else {
    renderSidebar();
    if (S.view === 'run' && !S.run && body.runs.length) showRun(body.runs[0].name);
  }
}

function setCardStatus(body) {
  const el = $('#card');
  if (!body) {
    el.innerHTML = '<span class="dot"></span>Viewer stopped - run <span class="mono">python3 tools/runviewer.py</span> again';
    return;
  }
  const n = plural(body.runs.length, 'run');
  if (body.cards.length) {
    const names = body.cards.map((c) => c.split(/[\\/]/).filter(Boolean).pop() || c).join(', ');
    el.innerHTML = `<span class="dot on"></span>SD card ${esc(names)}${body.copied.length ? ` · copied ${body.copied.length} new` : ''} · ${n}`;
  } else {
    el.innerHTML = `<span class="dot"></span>No SD card · ${n} saved on this laptop`;
  }
  el.title = body.copy ? `Runs are copied into ${body.logs}` : 'Reading straight off the card (--no-copy)';
}

function buildSidebar() {
  const aside = $('#runs');
  aside.innerHTML = '';
  const search = h('input', {
    type: 'search', placeholder: 'Search runs and notes', 'aria-label': 'Search runs and notes', value: S.search,
    oninput: (e) => { S.search = e.target.value; renderSidebar(); },
  });
  S.listEl = h('div');
  aside.append(search, S.listEl);
  renderSidebar();
}

function renderSidebar() {
  const el = S.listEl;
  if (!el || !S.list) return;
  el.innerHTML = '';
  if (!S.list.runs.length) {
    el.append(h('div', { class: 'muted', style: 'padding:8px' }, "No runs yet - plug in the robot's SD card."));
    return;
  }
  const q = S.search.trim().toLowerCase();
  const runs = S.list.runs.filter((r) => !q || runLabel(r.name).toLowerCase().includes(q) || r.note.toLowerCase().includes(q));
  for (const r of runs) {
    const item = S.view === 'compare' ? comparePicker(r) : runItem(r);
    if (item) el.append(item);
  }
}

function runChips(r) {
  const autons = r.parts.filter((p) => p.mode === 'A').length;
  const driver = r.parts.filter((p) => p.mode === 'D').reduce((s, p) => s + p.t1 - p.t0, 0);
  const scores = r.parts.reduce((s, p) => s + p.scores, 0);
  return [
    autons ? h('span', { class: 'chip' }, plural(autons, 'auton')) : null,
    driver >= 5 ? h('span', { class: 'chip' }, `${fmtDur(driver)} driver`) : null,
    scores ? h('span', { class: 'chip' }, plural(scores, 'score')) : null,
    r.alerts ? h('span', { class: 'chip alert' }, `!! ${plural(r.alerts, 'alert')}`) : null,
    r.where === 'card' ? h('span', { class: 'chip' }, 'on card only') : null,
  ];
}

function runItem(r) {
  return h('button', {
    type: 'button',
    class: `run-item${r.name === S.run ? ' on' : ''}${S.fresh.has(r.name) ? ' new' : ''}`,
    onclick: () => showRun(r.name),
  },
  h('div', { class: 'run-top' }, h('span', { class: 'run-name' }, runLabel(r.name)), h('span', { class: 'run-when' }, fmtWhen(r.mtime))),
  h('div', { class: 'chips' }, runChips(r)),
  r.note ? h('div', { class: 'run-note' }, r.note) : null);
}

function comparePicker(r) {
  const parts = r.parts.map((p, i) => ({ ...p, i }))
    .filter((p) => (S.cmp.filter === 'all' ? p.mode !== 'X' : p.mode === S.cmp.filter) && p.t1 - p.t0 > 0.5);
  if (!parts.length) return null;
  return h('div', { class: `run-item${S.fresh.has(r.name) ? ' new' : ''}` },
    h('div', { class: 'run-top' }, h('span', { class: 'run-name' }, runLabel(r.name)), h('span', { class: 'run-when' }, fmtWhen(r.mtime))),
    r.note ? h('div', { class: 'run-note' }, r.note) : null,
    parts.map((p) => {
      const sel = S.cmp.sel.find((s) => s.run === r.name && s.part === p.i);
      return h('label', { class: 'part-pick' },
        h('input', { type: 'checkbox', checked: !!sel, onchange: () => toggleSel(r.name, p.i) }),
        h('span', { class: `swatch${sel ? '' : ' empty'}`, style: sel ? `background:${THEME.series[sel.slot]}` : null }),
        h('span', {}, `${partName(p.mode, p.n)} · ${fmtDur(p.t1 - p.t0)}`),
        p.alerts ? h('span', { class: 'chip alert' }, `!! ${p.alerts}`) : null);
    }));
}

function toggleSel(run, part) {
  const sel = S.cmp.sel;
  const i = sel.findIndex((s) => s.run === run && s.part === part);
  if (i >= 0) sel.splice(i, 1);
  else {
    if (sel.length >= 8) { alert('Up to 8 at once - untick one first.'); renderSidebar(); return; }
    const used = new Set(sel.map((s) => s.slot));
    let slot = 0;
    while (used.has(slot)) slot++;
    sel.push({ run, part, slot });
  }
  store.set('cmpSel', sel);
  renderSidebar();
  showCompare();
}

async function saveNote(name, note) {
  try {
    await fetch('api/note', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ name, note }) });
    const r = S.list.runs.find((x) => x.name === name);
    if (r) r.note = note;
    renderSidebar();
  } catch { /* the viewer stopped - the status bar says so */ }
}

// ---------------------------------------------------------------------------
// Views
// ---------------------------------------------------------------------------

// Each run / part / view you open gets its own history entry, so the browser's back and forward buttons work.
// While following the address (route), the entry is replaced instead - otherwise back would bounce you forward.
function setHash(replace = false) {
  const hash = S.view === 'compare' ? '#compare' : S.run ? `#run=${encodeURIComponent(S.run)}${S.part !== null ? `&part=${S.part}` : ''}` : '';
  if (hash !== location.hash) {
    if (replace || S.routing) history.replaceState(null, '', hash || location.pathname);
    else history.pushState(null, '', hash || location.pathname);
  }
  S.shownHash = location.hash;
}

function route() {
  S.routing = true;
  try {
    S.shownHash = location.hash;
    const p = new URLSearchParams(location.hash.slice(1));
    if (p.has('compare')) { setView('compare'); return; }
    const name = p.get('run');
    const run = S.list.runs.find((r) => r.name === name) || S.list.runs[0];
    setView('run', run && run.name, p.has('part') ? +p.get('part') : null);
  } finally {
    S.routing = false;
  }
}

function onAddressChange() {
  if (S.list && location.hash !== S.shownHash) route();
}
window.addEventListener('popstate', onAddressChange);
window.addEventListener('hashchange', onAddressChange);

function setView(view, run, part) {
  S.view = view;
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.view === view));
  buildSidebar();
  if (view === 'compare') showCompare();
  else if (run) showRun(run, part);
  else showEmpty();
}

function clearMain() {
  if (S.group) S.group.destroy();
  if (S.field) S.field.destroy();
  S.group = null;
  S.field = null;
  TIP.hide();
  const main = $('#main');
  main.innerHTML = '';
  return main;
}

function showEmpty() {
  const main = clearMain();
  main.append(h('div', { class: 'empty-state' },
    h('h2', {}, 'No runs yet'),
    h('p', {}, "Plug the robot's SD card into this laptop - new runs are copied off it and show up here on their own."),
    h('p', {}, 'Every program start on the robot makes a new run_NNNN.csv on the card.')));
}

function rerender() {
  const range = S.group ? [S.group.x0, S.group.x1] : null;
  if (S.view === 'compare') showCompare(range);
  else if (S.run) showRun(S.run, S.part, range);
}

function panel(title, ...kids) {
  return h('section', { class: 'panel' }, title ? h('h3', {}, title) : null, kids);
}

function statsTable(rows) {
  return h('table', { class: 'stats' }, rows.filter(Boolean).map(([k, v]) => h('tr', {}, h('th', {}, k), h('td', {}, v))));
}

function toolbarSpikes() {
  return [
    h('label', {},
      h('input', { type: 'checkbox', checked: S.spikes.on, onchange: (e) => { S.spikes.on = e.target.checked; store.set('spikes', S.spikes); rerender(); } }),
      'Mark spikes'),
    h('select', {
      'aria-label': 'How many spikes to mark', disabled: !S.spikes.on,
      onchange: (e) => { S.spikes.level = e.target.value; store.set('spikes', S.spikes); rerender(); },
    }, [['low', 'Only big ones'], ['med', 'Normal'], ['high', 'More']].map(([v, t]) => h('option', { value: v, selected: S.spikes.level === v }, t))),
  ];
}

const HINT = 'Drag across a chart to zoom · double-click or Esc to zoom out · pinch to zoom · swipe sideways to pan';

// ---------------------------------------------------------------------------
// Run view
// ---------------------------------------------------------------------------

async function showRun(name, part = null, keepRange = null) {
  S.view = 'run';
  S.run = name;
  S.part = part;
  setHash();
  renderSidebar();
  const token = ++S.token;
  clearMain().append(h('div', { class: 'loading' }, `Loading ${runLabel(name)}…`));
  let run;
  try { run = await getRun(name); } catch (e) {
    if (token === S.token) clearMain().append(h('div', { class: 'empty-state' }, h('h2', {}, e.message)));
    return;
  }
  if (token !== S.token) return;
  S.fresh.delete(name);
  if (part !== null && !run.parts[part]) { part = S.part = null; setHash(true); }
  const main = clearMain();
  const info = (S.list && S.list.runs.find((r) => r.name === name)) || { note: '', mtime: 0 };

  // Title and notes
  const note = h('textarea', { class: 'note', 'aria-label': 'Notes for this run', placeholder: 'Notes - what you were testing, what went wrong.  Saved on this laptop.' });
  note.value = info.note || '';
  let timer = null;
  note.addEventListener('input', () => { clearTimeout(timer); timer = setTimeout(() => saveNote(name, note.value), 500); });
  const start = run.events.find((e) => e.msg.startsWith('program start'));
  main.append(h('div', { class: 'head' },
    h('div', { class: 'titles' },
      h('h1', {}, runLabel(name)),
      h('div', { class: 'meta' }, [fmtWhen(info.mtime), `${fmtDur(run.t1 - run.t0)} long`, start && start.msg].filter(Boolean).join(' · '))),
    note));

  // Parts strip
  const strip = buildStrip(run);
  main.append(strip.el);

  // Toolbar
  main.append(h('div', { class: 'toolbar' },
    PRESETS.map((p) => h('button', {
      type: 'button', class: 'toggle', 'aria-pressed': String(S.chartsOn.includes(p.id)),
      onclick: () => {
        S.chartsOn = S.chartsOn.includes(p.id) ? S.chartsOn.filter((x) => x !== p.id) : [...S.chartsOn, p.id];
        store.set('charts', S.chartsOn);
        rerender();
      },
    }, p.title)),
    h('span', { class: 'sep' }),
    toolbarSpikes(),
    h('button', { type: 'button', class: 'ghost', onclick: () => S.group && S.group.reset() }, 'Zoom out'),
    h('span', { class: 'hint' }, HINT)));

  const chartsEl = h('div');
  const side = h('aside', { class: 'side' });
  main.append(h('div', { class: 'split' }, chartsEl, side));

  // Charts
  const g = S.group = new TimeGroup();
  g.setFull(run.t0, run.t1);
  const markers = run.events.filter((e) => e.type === 'ALERT' || e.type === 'STEP' || e.type === 'SCORE')
    .map((e) => ({ x: e.t, kind: e.type.toLowerCase(), msg: e.msg }));
  const bands = clawBands(run);
  for (const p of PRESETS) {
    if (!S.chartsOn.includes(p.id)) continue;
    const lines = p.series.filter(([k]) => run.cols[k]).map(([k, label]) => ({
      key: k, label, color: colColor(k), dash: !!COLS[k].target, xs: run.t, ys: run.cols[k], scale: COLS[k].scale,
    }));
    g.add(new TimeChart(chartsEl, {
      title: p.title, unit: p.unit, hint: p.hint, lines, markers,
      bands: p.clawBands ? bands : [], bandLabel: p.clawBands ? 'claw closed' : null,
      emptyText: lines.length ? 'No readings in this run' : 'Not in this log - it was made before this was logged',
    }));
  }
  if (!g.charts.length) chartsEl.append(h('div', { class: 'empty-state' }, 'Pick some charts in the bar above.'));

  // Side: field, summary, alerts, spikes, events
  const fieldPanel = panel('Field');
  S.field = new FieldMap(fieldPanel);
  const readoutEl = h('div', { class: 'readout' });
  fieldPanel.append(readoutEl);
  const summaryPanel = panel(null);
  const spikePanel = panel('Spikes');
  spikePanel.hidden = !S.spikes.on;
  side.append(fieldPanel, summaryPanel, alertsPanel(run), spikePanel, eventsPanel(run));

  const spikeList = S.spikes.on ? markRunSpikes(run, g) : [];

  const updateField = () => {
    const [i0, i1] = sampleRange(run, g.x0, g.x1);
    const paths = [];
    for (const p of run.parts) {
      const a = Math.max(p.s0, i0), b = Math.min(p.s1, i1);
      if (b - a < 2 || !run.cols.x) continue;
      paths.push({ xs: run.cols.x, ys: run.cols.y, i0: a, i1: b, color: p.mode === 'A' ? THEME.auton : THEME.driver, width: p.mode === 'A' ? 2.5 : 1.5 });
    }
    const points = [];
    for (const e of run.events) {
      if (e.t < g.x0 || e.t > g.x1) continue;
      if (e.type === 'STEP') points.push({ x: e.x, y: e.y, kind: 'step', label: (/^step (\d+)/.exec(e.msg) || [])[1], color: THEME.auton });
      else if (e.type === 'ALERT' && !e.msg.startsWith('missing at start')) points.push({ x: e.x, y: e.y, kind: 'alert' });
      else if (e.type === 'SCORE') points.push({ x: e.x, y: e.y, kind: 'score' });
    }
    S.field.set({ paths, points });
    updateRobot(g.cursor);
  };
  const updateRobot = (x) => {
    if (!run.cols.x || !run.t.length) return;
    const tx = x === null ? g.x1 : x;
    const i = nearestIndex(run.t, tx);
    S.field.set({ robots: [{ x: run.cols.x[i], y: run.cols.y[i], theta: run.cols.theta ? run.cols.theta[i] : 0, color: THEME.text }] });
    readoutEl.innerHTML = readout(run, x, i, g);
  };
  const updateSummary = () => {
    summaryPanel.innerHTML = '';
    summaryPanel.append(summary(run, g.x0, g.x1, S.part !== null ? run.parts[S.part] : null, g));
    if (S.spikes.on) fillSpikePanel(spikePanel, spikeList, g);
  };

  g.on('cursor', updateRobot);
  g.on('range', (a, b) => { strip.update(a, b); updateField(); updateSummary(); });
  S.selectPart = (i) => {
    S.part = i;
    setHash();
    strip.mark(i);
    g.home = i === null ? [run.t0, run.t1] : [run.parts[i].t0, run.parts[i].t1];
    g.reset();
  };
  g.home = part !== null ? [run.parts[part].t0, run.parts[part].t1] : [run.t0, run.t1];
  if (keepRange) g.setRange(keepRange[0], keepRange[1]); else g.reset();
}

function clawBands(run) {
  const claw = run.cols.claw;
  if (!claw) return [];
  const out = [];
  let start = null;
  for (let i = 0; i < claw.length; i++) {
    const closed = claw[i] === 0;
    if (closed && start === null) start = run.t[i];
    if (!closed && start !== null) { out.push([start, run.t[i]]); start = null; }
  }
  if (start !== null) out.push([start, run.t[run.t.length - 1]]);
  return out;
}

function buildStrip(run) {
  const total = Math.max(run.t1 - run.t0, 1e-6);
  const pct = (t) => ((t - run.t0) / total) * 100;
  const strip = h('div', { class: 'strip' });
  run.parts.forEach((p, i) => {
    if (p.dur <= 0 && !p.events.length) return;
    strip.append(h('button', {
      type: 'button', class: `seg-part ${p.mode}${S.part === i ? ' on' : ''}`, 'data-i': i,
      style: `left:${pct(p.t0)}%;width:max(4px, ${pct(p.t1) - pct(p.t0)}%)`,
      title: `${p.label} · ${fmtDur(p.dur)}${p.alerts.length ? ` · ${plural(p.alerts.length, 'alert')}` : ''}`,
      onclick: () => S.selectPart(i),
    }, p.label));
  });
  for (const e of run.events) {
    if (e.type === 'ALERT') strip.append(h('span', { class: 'tick-alert', style: `left:calc(${pct(e.t)}% - 1px)`, title: e.msg }));
  }
  const win = h('div', { class: 'zoom-window' });
  strip.append(win);
  const el = h('div', { class: 'strip-wrap' },
    h('div', { class: 'strip-row' }, strip, h('button', { type: 'button', class: 'ghost', onclick: () => S.selectPart(null) }, 'Whole run')));
  return {
    el,
    update(a, b) {
      const whole = pct(b) - pct(a) > 99.5;
      win.hidden = whole;
      win.style.left = `${pct(a)}%`;
      win.style.width = `${pct(b) - pct(a)}%`;
    },
    mark(i) { strip.querySelectorAll('.seg-part').forEach((b) => b.classList.toggle('on', +b.dataset.i === i)); },
  };
}

function readout(run, x, i, g) {
  if (x === null) {
    return `Showing <b>${fmtTime(g.x0)}</b> to <b>${fmtTime(g.x1)}</b> - the robot box is where it ended up.  Hover a chart to see where it was at that moment.`;
  }
  const p = partAt(run, x);
  const c = run.cols;
  const bits = [];
  if (c.x) bits.push(`(${fmtNum(c.x[i], 1)}, ${fmtNum(c.y[i], 1)}) facing ${fmtHeading(c.theta ? c.theta[i] : NaN)}`);
  if (run.lstate[i]) bits.push(`lift ${esc(run.lstate[i])}${run.side[i] ? ` ${esc(run.side[i])}` : ''}`);
  if (run.dmode[i] && run.dmode[i] !== 'OFF') bits.push(`drive ${esc(run.dmode[i])}`);
  if (run.step[i]) bits.push(`step “${esc(run.step[i])}”`);
  return `<b>${fmtTime(x)}</b>${p ? ` · ${p.label} +${fmtTime(x - p.t0)}` : ''}<br>${bits.join(' · ')}`;
}

function rangeStats(run, a, b) {
  const [i0, i1] = sampleRange(run, a, b);
  const c = run.cols;
  const col = (k) => (c[k] ? Array.from(c[k].subarray(i0, i1)).filter(finite) : []);
  const max = (v) => (v.length ? Math.max(...v) : NaN);
  const min = (v) => (v.length ? Math.min(...v) : NaN);
  const batt = col('batt');
  return {
    batt: batt.length ? [batt[0], batt[batt.length - 1]] : null,
    lowV: min(col('batt_mv')) / 1000,
    peakA: max(col('batt_ma')) / 1000,
    temps: [['drive', max(col('t_drive'))], ['lift', max(col('t_lift'))], ['arm', max(col('t_arm'))]].filter(([, v]) => finite(v)),
  };
}

function summary(run, a, b, part, g) {
  const evs = run.events.filter((e) => e.t >= a && e.t <= b);
  const scores = evs.filter((e) => e.type === 'SCORE');
  const cycles = scores.map((e) => /cycle ([\d.]+) s/.exec(e.msg)).filter(Boolean).map((m) => +m[1]);
  const timeouts = evs.filter((e) => /lift wait timed out|wait timed out/.test(e.msg));
  const st = rangeStats(run, a, b);
  const whole = !part && b - a >= run.t1 - run.t0 - 0.01;
  const title = part ? `${part.label}${b - a < part.dur - 0.01 ? ' (zoomed in)' : ''}` : whole ? 'Whole run' : 'Zoomed in';
  const wrap = h('div', {}, h('h3', {}, title));
  wrap.append(statsTable([
    ['Length', fmtDur(b - a)],
    ['Scores', scores.length + (cycles.length ? ` · cycle avg ${(cycles.reduce((s, v) => s + v, 0) / cycles.length).toFixed(1)} s, best ${Math.min(...cycles).toFixed(1)}` : '')],
    evs.some((e) => e.type === 'STOP') ? ['Auton stops', String(evs.filter((e) => e.type === 'STOP').length)] : null,
    timeouts.length ? ['Lift timeouts', String(timeouts.length)] : null,
    ['Alerts', String(evs.filter((e) => e.type === 'ALERT').length)],
    st.batt ? ['Battery', `${st.batt[0].toFixed(0)}% → ${st.batt[1].toFixed(0)}%${finite(st.lowV) ? ` · lowest ${st.lowV.toFixed(2)} V` : ''}${finite(st.peakA) ? ` · peak ${st.peakA.toFixed(1)} A` : ''}`] : null,
    st.temps.length ? ['Hottest', st.temps.map(([n, v]) => `${n} ${v.toFixed(0)}°C`).join(' · ')] : null,
  ]));

  const steps = evs.filter((e) => e.type === 'STEP');
  if (steps.length) {
    wrap.append(h('h3', { style: 'margin-top:12px' }, 'Steps'),
      h('div', { class: 'scroll-x' }, h('table', { class: 'grid' },
        h('tr', {}, h('th', {}, '#'), h('th', {}, 'Step'), h('th', {}, 'At'), h('th', {}, 'Took')),
        steps.map((s, k) => {
          const own = run.parts[s.part];  // the part the step was logged in - its start is the auton's start
          const next = k + 1 < steps.length && steps[k + 1].part === s.part ? steps[k + 1].t : own.t1;
          const m = /^step (\d+): (.*?) \|/.exec(s.msg) || [null, '', s.msg];
          return h('tr', {
            class: 'click', title: `Started at (${fmtNum(s.x, 1)}, ${fmtNum(s.y, 1)}) facing ${fmtHeading(s.theta)} - click to zoom to it`,
            onclick: () => g.setRange(s.t - 0.3, next + 0.3),
          },
          h('td', {}, m[1]), h('td', {}, m[2]), h('td', {}, `${(s.t - own.t0).toFixed(2)} s`), h('td', {}, `${(next - s.t).toFixed(2)} s`));
        }))));
  }
  return wrap;
}

function focusTime(t, span = 6) {
  const g = S.group;
  if (!g) return;
  g.setRange(t - span / 2, t + span / 2);
  g.setCursor(t);
}

function alertsPanel(run) {
  const alerts = run.events.filter((e) => e.type === 'ALERT');
  const p = panel(`Alerts (${alerts.length})`);
  if (!alerts.length) { p.append(h('div', { class: 'muted' }, 'Nothing went wrong that the robot noticed.')); return p; }
  p.append(h('ol', { class: 'list' }, alerts.map((e) => h('li', { class: 'alert', title: 'Zoom to it', onclick: () => focusTime(e.t) },
    h('span', { class: 't' }, fmtTime(e.t)),
    h('span', {}, h('span', { class: 'alert-icon', 'aria-label': 'alert' }, '!!'), e.msg)))));
  return p;
}

const NOTE_KINDS = new Set(['MODE', 'AUTON', 'DEV', 'E', 'ALERT']);

function eventsPanel(run) {
  const listEl = h('ol', { class: 'list' });
  const fill = () => {
    listEl.innerHTML = '';
    const evs = run.events.filter((e) => S.eventsAll || NOTE_KINDS.has(e.type)).slice(0, 3000);
    listEl.append(...evs.map((e) => h('li', { class: e.type === 'ALERT' ? 'alert' : '', onclick: () => focusTime(e.t) },
      h('span', { class: 't' }, fmtTime(e.t)),
      h('span', {}, h('span', { class: 'kind' }, e.type === 'ALERT' ? '!!' : e.type), e.msg))));
  };
  fill();
  return h('section', { class: 'panel' },
    h('div', { class: 'panel-head' }, h('h3', {}, 'Events'),
      h('select', { 'aria-label': 'Which events', onchange: (e) => { S.eventsAll = e.target.value === 'all'; fill(); } },
        h('option', { value: 'notes', selected: !S.eventsAll }, 'Alerts, start / end'),
        h('option', { value: 'all', selected: S.eventsAll }, 'Everything'))),
    listEl);
}

// Rings on every chart line's spikes, and the list for the side panel
function markRunSpikes(run, g) {
  const all = [];
  for (const chart of g.charts) {
    chart.spikes = [];
    for (const line of chart.lines) {
      const meta = COLS[line.key];
      if (!meta || meta.target || meta.calm) continue;
      const k = line.scale || 1;
      for (const s of spikesFor(run, line.key, line.xs, line.ys, 'run')) {
        const t = line.xs[s.i];
        const msg = `${chart.spec.title}, ${line.label}: ${fmtVal(s.value * k)} ${meta.unit} - usually about ${fmtVal(s.typical * k)} (${fmtTime(t)})`;
        const spike = { x: t, y: s.value * k, color: line.color, msg, strength: s.strength };
        chart.spikes.push(spike);
        all.push(spike);
      }
    }
    chart.draw();
  }
  return all;
}

function fillSpikePanel(p, spikes, g) {
  p.innerHTML = '';
  const inRange = spikes.filter((s) => s.x >= g.x0 && s.x <= g.x1).sort((a, b) => b.strength - a.strength);
  p.append(h('h3', {}, `Spikes (${inRange.length})`));
  if (!inRange.length) { p.append(h('div', { class: 'muted' }, 'No spikes in this stretch.')); return; }
  p.append(h('ol', { class: 'list' }, inRange.slice(0, 60).map((s) => h('li', { onclick: () => focusTime(s.x, 4) },
    h('span', { class: 't' }, fmtTime(s.x)),
    h('span', {}, h('span', { class: 'swatch', style: `display:inline-block;margin-right:6px;background:${s.color}` }), s.msg.replace(/ \([^)]*\)$/, ''))))));
}

// ---------------------------------------------------------------------------
// Compare view - parts from any runs on top of each other, lined up at the moment each part started
// ---------------------------------------------------------------------------

async function showCompare(keepRange = null) {
  S.view = 'compare';
  setHash();
  const token = ++S.token;
  const main = clearMain();

  const filterSeg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Which parts to list' },
    [['A', 'Autons'], ['D', 'Driver'], ['all', 'Both']].map(([v, t]) => h('button', {
      type: 'button', class: S.cmp.filter === v ? 'on' : '',
      onclick: () => { S.cmp.filter = v; store.set('cmpFilter', v); renderSidebar(); showCompare(); },
    }, t)));
  main.append(h('div', { class: 'head' },
    h('div', { class: 'titles' }, h('h1', {}, 'Compare'),
      h('div', { class: 'meta' }, 'Tick parts in the list on the left (up to 8).  Time is seconds since each part started, so the same moment lines up.')),
    filterSeg));

  if (!S.cmp.sel.length) {
    main.append(h('div', { class: 'empty-state' }, h('h2', {}, 'Nothing picked yet'),
      h('p', {}, 'Tick two or more autons on the left to put their charts and paths on top of each other.')));
    return;
  }
  const loading = h('div', { class: 'loading' }, 'Loading…');
  main.append(loading);
  const items = (await Promise.all(S.cmp.sel.map(async (s) => {
    try {
      const run = await getRun(s.run);
      const p = run.parts[s.part];
      return p ? { ...s, data: run, p, color: THEME.series[s.slot], label: `${runLabel(s.run)} ${p.label}` } : null;
    } catch { return null; }
  }))).filter(Boolean).sort((a, b) => a.slot - b.slot);
  if (token !== S.token) return;
  loading.remove();

  const available = Object.keys(COLS).filter((k) => items.some((it) => it.data.cols[k]));
  main.append(h('div', { class: 'toolbar' },
    available.map((k) => h('button', {
      type: 'button', class: 'toggle', 'aria-pressed': String(S.cmp.cols.includes(k)),
      onclick: () => {
        S.cmp.cols = S.cmp.cols.includes(k) ? S.cmp.cols.filter((x) => x !== k) : [...S.cmp.cols, k];
        store.set('cmpCols', S.cmp.cols);
        rerender();
      },
    }, COLS[k].name)),
    h('span', { class: 'sep' }),
    toolbarSpikes(),
    h('button', { type: 'button', class: 'ghost', onclick: () => S.group && S.group.reset() }, 'Zoom out'),
    h('span', { class: 'hint' }, HINT)));

  const chartsEl = h('div');
  const side = h('aside', { class: 'side' });
  main.append(h('div', { class: 'split' }, chartsEl, side));

  const g = S.group = new TimeGroup();
  g.setFull(0, Math.max(...items.map((it) => it.p.dur), 1));
  const markers = items.flatMap((it) => it.p.alerts.map((e) => ({ x: e.t - it.p.t0, kind: 'alert', msg: `${it.label}: ${e.msg}` })));
  for (const k of available) {
    if (!S.cmp.cols.includes(k)) continue;
    const lines = items.filter((it) => it.data.cols[k]).map((it) => ({
      key: k, label: it.label, color: it.color, xs: relTimes(it.data, it.p),
      ys: it.data.cols[k].subarray(it.p.s0, it.p.s1), scale: COLS[k].scale, item: it,
    }));
    const chart = g.add(new TimeChart(chartsEl, { title: COLS[k].name, unit: COLS[k].unit, lines, markers }));
    if (S.spikes.on && !COLS[k].target && !COLS[k].calm) {
      chart.spikes = lines.flatMap((line) => spikesFor(line.item.data, k, line.xs, line.ys, `part${line.item.p.i}`).map((s) => ({
        x: line.xs[s.i], y: s.value * (line.scale || 1), color: line.color,
        msg: `${line.label}: ${fmtVal(s.value * (line.scale || 1))} ${COLS[k].unit} - usually about ${fmtVal(s.typical * (line.scale || 1))}`,
      })));
    }
  }
  if (!g.charts.length) chartsEl.append(h('div', { class: 'empty-state' }, 'Pick what to chart in the bar above.'));

  // Field with every path, and each robot at the cursor
  const fieldPanel = panel('Paths');
  S.field = new FieldMap(fieldPanel);
  const readoutEl = h('div', { class: 'readout' });
  fieldPanel.append(readoutEl);
  side.append(fieldPanel);
  const steps = compareSteps(items, g);
  if (steps) side.append(steps);
  side.append(compareTable(items));

  S.field.set({
    paths: items.filter((it) => it.data.cols.x).map((it) => ({ xs: it.data.cols.x, ys: it.data.cols.y, i0: it.p.s0, i1: it.p.s1, color: it.color, width: 2 })),
    points: items.flatMap((it, n) => [
      ...it.p.steps.map((s) => ({ x: s.x, y: s.y, kind: 'step', label: n === 0 ? String(s.n) : null, color: it.color })),
      ...it.p.alerts.filter((e) => !e.msg.startsWith('missing at start')).map((e) => ({ x: e.x, y: e.y, kind: 'alert' })),
    ]),
  });
  const robots = (x) => {
    const list = [];
    for (const it of items) {
      const rel = relTimes(it.data, it.p);
      if (!rel.length || !it.data.cols.x) continue;
      const i = it.p.s0 + nearestIndex(rel, x === null ? rel[rel.length - 1] : Math.min(x, rel[rel.length - 1]));
      list.push({ x: it.data.cols.x[i], y: it.data.cols.y[i], theta: it.data.cols.theta ? it.data.cols.theta[i] : 0, color: it.color });
    }
    S.field.set({ robots: list });
    readoutEl.innerHTML = x === null
      ? 'Each box is where that part ended.  Hover a chart to see where every robot was at that moment.'
      : `<b>${fmtTime(x)}</b> into each part`;
  };
  g.on('cursor', robots);
  robots(null);
  if (keepRange) g.setRange(keepRange[0], keepRange[1]); else g.reset();
}

// Steps lined up by name - how far apart the runs were when each step started
// The smallest arc that holds every heading - 358° and 2° are 4° apart, not 356°.
function angleSpread(degs) {
  if (degs.length < 2) return 0;
  const a = degs.map((d) => ((d % 360) + 360) % 360).sort((p, q) => p - q);
  let gap = a[0] + 360 - a[a.length - 1];
  for (let i = 1; i < a.length; i++) gap = Math.max(gap, a[i] - a[i - 1]);
  return 360 - gap;
}

function compareSteps(items, g) {
  const keyed = items.map((it) => {
    const seen = {};
    const m = new Map();
    for (const s of it.p.steps) {
      seen[s.name] = (seen[s.name] || 0) + 1;
      m.set(`${s.name}#${seen[s.name]}`, s);
    }
    return m;
  });
  const order = [];
  for (const m of keyed) for (const k of m.keys()) if (!order.includes(k)) order.push(k);
  if (!order.length) return null;
  const rows = order.map((k) => {
    const hits = keyed.map((m) => m.get(k));
    const got = hits.filter(Boolean);
    let xy = 0;
    for (const a of got) for (const b of got) xy = Math.max(xy, Math.hypot(a.x - b.x, a.y - b.y));
    const th = angleSpread(got.map((s) => s.theta).filter(finite));
    const rel = hits.map((s, n) => (s ? s.t - items[n].p.t0 : NaN));
    const flag = xy > 2 || th > 3;
    const times = rel.filter(finite);
    return h('tr', {
      class: `click${flag ? ' flag' : ''}`, title: 'Zoom to this step',
      onclick: () => { g.setRange(Math.min(...times) - 1, Math.max(...times) + 1.5); g.setCursor(times.reduce((s, v) => s + v, 0) / times.length); },
    },
    h('td', { class: 'pin' }, k.replace(/#1$/, '').replace(/#(\d+)$/, ' ($1)')),
    h('td', { class: flag ? 'flag-text' : '' }, `${xy.toFixed(1)} in · ${th.toFixed(1)}°`),
    hits.map((s, n) => h('td', { title: s ? `(${fmtNum(s.x, 1)}, ${fmtNum(s.y, 1)}) facing ${fmtHeading(s.theta)}` : 'not in this run' }, s ? rel[n].toFixed(2) : '–')));
  });
  return panel('Where each step started',
    h('div', { class: 'muted', style: 'margin-bottom:6px;font-size:12px' }, 'Spread is how far apart the runs were.  Over 2 in or 3° is marked.  Times are seconds into the part.'),
    h('div', { class: 'scroll-x' }, h('table', { class: 'grid' },
      h('tr', {}, h('th', { class: 'pin' }, 'Step'), h('th', {}, 'Spread'), items.map((it) => h('th', { title: it.label }, h('span', { class: 'swatch', style: `display:inline-block;background:${it.color}` })))),
      rows)));
}

function compareTable(items) {
  return panel('Parts',
    h('div', { class: 'scroll-x' }, h('table', { class: 'grid' },
      h('tr', {}, h('th', {}, ''), h('th', {}, 'Part'), h('th', {}, 'Length'), h('th', {}, 'Scores'), h('th', {}, 'Alerts'), h('th', {}, 'Low V')),
      items.map((it) => {
        const st = rangeStats(it.data, it.p.t0, it.p.t1);
        return h('tr', { class: 'click', title: 'Open this run', onclick: () => setView('run', it.run, it.p.i) },
          h('td', {}, h('span', { class: 'swatch', style: `display:inline-block;background:${it.color}` })),
          h('td', {}, it.label), h('td', {}, fmtDur(it.p.dur)), h('td', {}, String(it.p.scores.length)),
          h('td', { class: it.p.alerts.length ? 'flag-text' : '' }, String(it.p.alerts.length)),
          h('td', {}, finite(st.lowV) ? `${st.lowV.toFixed(2)} V` : '–'));
      }))),
    items.some((it) => it.p.alerts.length) ? h('ol', { class: 'list', style: 'margin-top:8px' }, items.flatMap((it) => it.p.alerts.map((e) => h('li', {
      class: 'alert', onclick: () => { S.group.setRange(e.t - it.p.t0 - 3, e.t - it.p.t0 + 3); S.group.setCursor(e.t - it.p.t0); },
    }, h('span', { class: 't' }, `+${(e.t - it.p.t0).toFixed(1)} s`),
    h('span', {}, h('span', { class: 'swatch', style: `display:inline-block;margin-right:6px;background:${it.color}` }), e.msg))))) : null);
}

// ---------------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------------

function applyTheme(theme) {
  if (theme) document.documentElement.dataset.theme = theme;
  else delete document.documentElement.dataset.theme;
  readTheme();
}

applyTheme(store.get('theme', null));
$('#theme').addEventListener('click', () => {
  const dark = THEME.surface.toLowerCase() === '#191919';
  const next = dark ? 'light' : 'dark';
  store.set('theme', next);
  applyTheme(next);
  renderSidebar();
  rerender();
});
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => {
  if (store.get('theme', null)) return;
  readTheme();
  renderSidebar();
  rerender();
});
document.querySelectorAll('.tabs button').forEach((b) => b.addEventListener('click', () => {
  if (b.dataset.view === S.view) return;
  if (b.dataset.view === 'compare') setView('compare');
  else setView('run', S.run || (S.list && S.list.runs[0] && S.list.runs[0].name), S.part);
}));
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && S.group && !/INPUT|TEXTAREA|SELECT/.test(document.activeElement.tagName)) S.group.reset();
});

refreshList();
setInterval(refreshList, 4000);
